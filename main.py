# Gerekli kütüphaneleri içe aktar
from machine import Pin, I2C, UART, SPI
import time
import math
import bmp280
import os
import sdcard

from bno055 import BNO055, MAG, MAGONLY_MODE, NDOF_MODE, IMUPLUS_MODE
import micropy_gps


# --- Sabit Değerler (Güncellenmiş Gereksinimler) ---
# Deployment limitleri
DROGUE_DEPLOYMENT_ALTITUDE = 2500  # Minimum irtifa eşiği (apogee tespiti için)
MAIN_STATUS_ALTITUDE = 550         # Ana paraşüt durum paketi irtifası (KULLANILMIYOR)
MAIN_DEPLOYMENT_ALTITUDE = 550   # Ana paraşüt açma irtifası (yere 500m mesafe kala)
ANGLE_LIMIT_DEGREES = -300           # angle_y 60° üstü (apogee tespiti için)
PRESSURE_DROP_THRESHOLD = 1.0      # Basınç düşüş eşiği (hPa)
LAUNCH_DETECTION_ACCELERATION = 2.0  # Kalkış tespiti için ivme (g)

# --- EKLENEN PIN TANIMLAMALARI (LÜTFEN KENDİ DONANIMINIZA GÖRE DÜZENLEYİN) ---
FIRST_DEPLOYMENT_PIN = 26
SECOND_DEPLOYMENT_PIN = 21
# -----------------------------------------------------------------------------

# --- Sensör Ayarları ---
SEA_LEVEL_PRESSURE_HPA = 1013.25

# E32 LoRa Ayarları
E32_UART_ID = 1
E32_TX_PIN = Pin(8)
E32_RX_PIN = Pin(9)

UPDATE_INTERVAL_MS = 1000

# --- Donanım Başlatma ---
print("Donanım arayüzleri başlatılıyor...")

# GPS için UART (eski test cihazı UART'ını kullan)
gps_uart = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1))
print("GPS UART başlatıldı: UART(0), TX=Pin(0), RX=Pin(1), Baudrate=9600")

# Sensörler için I2C
i2c_bmp = I2C(0, scl=Pin(17), sda=Pin(16))
i2c_bno = I2C(1, scl=Pin(15), sda=Pin(14), freq=100000)

# E32 LoRa için UART
e32_uart = UART(E32_UART_ID, baudrate=9600, tx=E32_TX_PIN, rx=E32_RX_PIN)

# Çıkış Pinleri
first_deployment = Pin(FIRST_DEPLOYMENT_PIN, Pin.OUT)
second_deployment = Pin(SECOND_DEPLOYMENT_PIN, Pin.OUT)
first_deployment.value(0)
second_deployment.value(0)

# --- YENİ EKLENEN BAŞLANGIÇ LED PINI ---
led_pin_21 = Pin(21, Pin.OUT)
led_pin_21.value(0)
# -----------------------------------------


# --- SD Kart Başlatma ve CSV Hazırlama ---
sd_mounted = False
csv_file_path = None
sd_writing = False

try:
    # SPI1: GP10=SCK, GP11=MOSI, GP12=MISO | CS: GP13
    # Daha düşük SPI hızı: 400 kHz (SD erişimi sırasında gürültüyü azaltır)
    spi1 = SPI(1, baudrate=400000, polarity=0, phase=0, sck=Pin(10), mosi=Pin(11), miso=Pin(12))
    cs_sd = Pin(13, Pin.OUT)
    sd = sdcard.SDCard(spi1, cs_sd)
    vfs = os.VfsFat(sd)
    os.mount(vfs, "/sd")
    sd_mounted = True
    # Sabit dosya adı kullan: flight_data.csv
    csv_file_path = "/sd/flight_data.csv"
    print("SD kart mount başarılı")

    # CSV başlığı yoksa oluştur
    try:
        with open(csv_file_path, "r") as _fchk:
            pass
    except Exception:
        with open(csv_file_path, "w") as f:
            f.write("basinc,irtifa,pitch,roll,yaw,speed,HDOP,lat,lon\n")
        print("CSV oluşturuldu ve başlık yazıldı:", csv_file_path)
except Exception as e:
    print("SD kart init/mount hatası:", e)
    sd_mounted = False
    csv_file_path = None


# --- Uçuş Durumu Değişkenleri ---
flight_status_bits = 0  # Dökümantasyondaki durum bitleri (16 bit)
launch_detected = False
motor_burnout_complete = False
minimum_altitude_reached = False
apogee_detected = False        # Apogee (en yüksek nokta) tespit edildi
angle_status_sent = False      # Apogeede açı paketi gönderildi
descending_detected = False    # Apogeeden sonra alçalma tespit edildi
drogue_deployed = False
main_status_sent = False       # 500m'de ana paraşüt durum paketi gönderildi
main_deployed = False
descent_packet_sent = False    # Alçalma paketi gönderildi mi

# Uçuş verileri için geçmiş değerler
initial_pressure = None
initial_altitude = None
previous_altitude = None
max_altitude = 0
launch_time = None
last_valid_accel = {'x': 0.0, 'y': 0.0, 'z': 0.0}
last_valid_angles = {'pitch': 0.0, 'roll': 0.0, 'yaw': 0.0}
bno_data_valid = False

print("Donanım arayüzleri başlatıldı.")

# --- Sensör Nesnelerini Oluşturma ---
try:
    bmp = bmp280.BMP280(i2c_bmp)
    bmp.enable_kalman(enable_temperature=True, enable_pressure=True)
    print("BMP280 sensörü başarıyla bulundu ve Kalman filtresi etkinleştirildi.")
except Exception as e:
    print(f"HATA: BMP280 başlatılamadı! {e}")
    bmp = None

try:
    bno = BNO055(i2c_bno)
    print("BNO055 sensörü başarıyla bulundu.")
    # Önceden kaydedilmiş kalibrasyon offsetlerini yükle (varsa) ve doğrula
    try:
        loaded = False
        # Global flag: offsetler yüklendi mi?
        bno_offsets_loaded = False
        for _path in ("/sd/bno_offsets.bin", "/bno_offsets.bin"):
            try:
                with open(_path, "rb") as _f:
                    _data = _f.read()
                bno.set_offsets(_data)
                # Yükleme sonrası kısa bekleme ve doğrulama
                for _ in range(5):
                    s = bno.cal_status()
                    if s[0] > 0 and s[1] == 3 and s[2] == 3 and s[3] == 3:
                        print(f"BNO055 offsetler yüklendi ve doğrulandı: {_path}")
                        loaded = True
                        bno_offsets_loaded = True
                        break
                    time.sleep(0.2)
                if loaded:
                    break
            except Exception:
                pass
        if not loaded:
            print("BNO055 offset yüklenemedi veya doğrulanamadı, kalibrasyon beklenecek.")
    except Exception as _e:
        print("BNO055 offset yükleme hatası:", _e)
except Exception as e:
    print(f"HATA: BNO055 başlatılamadı! {e}")
    bno = None
    bno_offsets_loaded = False

# GPS için UART
gps = micropy_gps.MicropyGPS()
print("GPS parser başlatıldı: micropy_gps.MicropyGPS()")

# --- BNO055 Arkaplan Kalibrasyon Durum Değişkenleri ---
bno_full_cal_saved = False  # Tam kalibrasyon offsetleri bir kez kaydetmek için
bno_bg_cal = {
    'mag_attempts': 0,
    'last_attempt_ms': 0,
    'attempt_active': False,
    'attempt_end_ms': 0,
    'cooldown_ms': 15000,   # iki deneme arası bekleme
    'attempt_ms': 3000      # MAGONLY modunda kalınacak süre
}

def update_flight_status_bit(bit_number, value):
    """Durum bitlerini günceller (0-15 arası bit numarası)"""
    global flight_status_bits
    if value:
        flight_status_bits |= (1 << bit_number)  # Bit'i 1 yap
    else:
        flight_status_bits &= ~(1 << bit_number)  # Bit'i 0 yap

def flight_algorithm(sensor_data):
    """
    Güncellenmiş Uçuş Kontrol Algoritması - DOĞRU APOGEE TESPİTİ
    
    YENİ APOGEE MANTIĞI:
    - Minimum irtifa: 2400m eşiği aşılmalı
    - angle_y 60° üstünde olmalı
    - Gerçek apogee (en yüksek nokta) tespit edilmeli
    - Apogee'de açı paketi, apogee'den sonra ilk alçalmada sürüklenme paraşütü
    
    Bit 0: Roket kalkışı algılandı (başlangıç)
    Bit 1: Motor yanma süresi doldu (6.5 saniye sonra)
    Bit 2: 2400m irtifa eşiği aşıldı (minimum şart)
    Bit 3: Açı paketi (gerçek apogee'de gönderilir)
    Bit 4: Alçalma paketi (sürüklenme paraşütü açıldıktan sonra)
    Bit 5: Sürüklenme paraşütü (apogee'den sonra ilk alçalmada)
    Bit 6: Ana paraşüt durum paketi (yere 500m mesafe kala)
    Bit 7: Ana paraşüt açılır (yere 500m mesafe kala - aynı anda)
    """
    global launch_detected, motor_burnout_complete, minimum_altitude_reached
    global apogee_detected, angle_status_sent, descending_detected, drogue_deployed
    global main_status_sent, main_deployed, flight_status_bits, descent_packet_sent
    global initial_pressure, initial_altitude, previous_altitude, max_altitude, launch_time
    
    # Sensör verilerini al
    current_altitude = sensor_data['altitude']
    current_pressure = sensor_data['pressure'] 
    current_accel_z = sensor_data['accel_z']
    current_angle_x = sensor_data['angle_x']
    current_angle_y = sensor_data['angle_y']
    
    # İlk değerleri kaydet
    if initial_pressure is None:
        initial_pressure = current_pressure
        initial_altitude = current_altitude
        previous_altitude = current_altitude
        return  # İlk ölçümde algoritma çalıştırma
    
    # 1. KALKIŞ TESPİTİ (Bit 0)
    if not launch_detected:
        # Yüksek ivme tespiti veya belirgin irtifa artışı
        accel_condition = False
        if sensor_data.get('bno_ok', False):
            accel_condition = abs(current_accel_z) > LAUNCH_DETECTION_ACCELERATION
        if accel_condition or current_altitude > (initial_altitude + 10):
            launch_detected = True
            launch_time = time.ticks_ms()
            update_flight_status_bit(0, True)
            print("🚀 KALKIŞ TESPİT EDİLDİ!")
    
    # 2. MOTOR YANMA SÜRESİ (Bit 1) 
    if launch_detected and not motor_burnout_complete:
        # Kalkıştan 3 saniye sonra motor yanması tamamlandı kabul et
        if time.ticks_diff(time.ticks_ms(), launch_time) > 6500:
            motor_burnout_complete = True
            update_flight_status_bit(1, True)
            print("🔥 MOTOR YANMA SÜRESİ TAMAMLANDI!")
    
    # 3. MİNİMUM İRTİFA EŞİĞİ (Bit 2) - 2400m Sürüklenme Paraşütü İrtifası
    if launch_detected and not minimum_altitude_reached:
        if current_altitude >= (initial_altitude + DROGUE_DEPLOYMENT_ALTITUDE):
            minimum_altitude_reached = True
            update_flight_status_bit(2, True)
            print(f"📈 SÜRÜKLENME PARAŞÜTÜ İRTİFASI AŞILDI: {current_altitude:.1f}m")
    
    # Açı kontrol - angle_y kullan (pitch/roll)
    current_angle_y_abs = abs(current_angle_y)
    
    # Açı değerlerini konsola yazdır
    print(f"  📐 Açı Değerleri: Pitch(angle_x)={current_angle_x:.2f}°, Roll(angle_y)={current_angle_y:.2f}°, Roll_abs={current_angle_y_abs:.2f}°")
    
    # Max irtifa takibi
    if current_altitude > max_altitude:
        max_altitude = current_altitude
    
    # 4. AÇI PAKETİ (Bit 3) - İrtifa eşiği ve açı koşulu sağlandığında hemen gönder
    if (launch_detected and minimum_altitude_reached and not angle_status_sent):
        
        # Açı paketi koşulları:
        # 1. Minimum irtifa eşiği (2400m) aşılmış olmalı
        # 2. angle_y 60° üstünde olmalı
        
        # Açı paketi koşulları
        angle_ok = current_angle_y_abs >= ANGLE_LIMIT_DEGREES  # angle_y 60° üstünde
        altitude_threshold_ok = current_altitude >= (initial_altitude + DROGUE_DEPLOYMENT_ALTITUDE)  # 2400m+
        
        # AÇI PAKETİ GÖNDERİMİ: Açı uygun VE irtifa yeterli
        if angle_ok and altitude_threshold_ok:
            angle_status_sent = True  # Açı paketi gönderildi
            
            # Bit 3: Açı paketi (apogeede)
            update_flight_status_bit(3, True)
            
            print(f"📐 AÇI PAKETİ GÖNDERİLDİ: İrtifa={current_altitude:.1f}m, angle_y={current_angle_y:.1f}°")
            print(f"   Max İrtifa: {max_altitude:.1f}m")
            print(f"   Status bits: 0x{flight_status_bits:04X} (Bit 3 set)")
            
        elif minimum_altitude_reached:
            # Debug bilgileri
            if not angle_ok:
                print(f"⚠️ Açı yetersiz: angle_y={current_angle_y:.1f}° ({ANGLE_LIMIT_DEGREES}° üstü bekleniyor)")
            else:
                print(f"✅ Açı paketi koşulları kontrol ediliyor... angle_y={current_angle_y:.1f}°")
    
    # 5. GERÇEK APOGEE TESPİTİ - Alçalma başladığında tespit et
    if (launch_detected and minimum_altitude_reached and not apogee_detected):
        
        # Apogee tespiti sadece irtifa düşüşüne dayalı
        altitude_drop_detected = False
        if previous_altitude is not None:
            # Son ölçümde düşüş var mı?
            altitude_drop_detected = (current_altitude < previous_altitude and 
                                      current_altitude < (max_altitude - 10))  # En az 10m düşüş
        
        # APOGEE TESPİTİ: İrtifa düşmeye başlamış
        if altitude_drop_detected:
            apogee_detected = True
            
            print(f"🏔️ GERÇEK APOGEE TESPİT EDİLDİ! Max İrtifa: {max_altitude:.1f}m")
            print(f"   Şu anki irtifa: {current_altitude:.1f}m")
            print(f"   Düşüş miktarı: {max_altitude - current_altitude:.1f}m")
    
    # 6. SÜRÜKLENME PARAŞÜTÜ (Bit 5) - Apogee'den hemen sonra alçalma başladığında
    if (apogee_detected and not drogue_deployed):
        # Apogee tespit edildi, şimdi alçalma başladı mı kontrol et
        
        # Basit alçalma kontrolü - herhangi bir düşüş varsa hemen aç
        descent_started = False
        if previous_altitude is not None:
            # Önceki ölçümden düşüş var mı? (herhangi bir miktar)
            descent_started = current_altitude < previous_altitude
        
        if descent_started:
            drogue_deployed = True
            descending_detected = True
            
            # Bit 5: Sürüklenme paraşütü (alçalma başladığında)
            update_flight_status_bit(5, True)
            
            # Sürüklenme paraşütü ateşle
            first_deployment.value(1)
            
            print(f"🪂 SÜRÜKLENME PARAŞÜTÜ AÇILDI! (Apogee'den sonra alçalma başladı)")
            print(f"   İrtifa: {current_altitude:.1f}m, Max: {max_altitude:.1f}m")
            print(f"   Düşüş miktarı: {max_altitude - current_altitude:.1f}m")
            print(f"   Status bits: 0x{flight_status_bits:04X} (Bit 5 set)")
            
            time.sleep_ms(500)
            #first_deployment.value(0)  # Pyro sinyalini sonlandır
        else:
            # Apogee tespit edildi ama henüz düşmüyor
            print(f"⏳ Apogee tespit edildi, alçalma bekleniyor... İrtifa: {current_altitude:.1f}m")
    
    # 7. ALÇALMA PAKETİ (Bit 4) - Sürüklenme paraşütü açıldıktan sonra
    if drogue_deployed and descending_detected and not descent_packet_sent:
        # Alçalma paketi bir kere gönderilir (sürüklenme paraşütü açıldığında)
        descent_packet_sent = True
        update_flight_status_bit(4, True)
        print("📉 ALÇALMA PAKETİ GÖNDERİLDİ! (Sürüklenme paraşütü açıldıktan sonra)")
        print(f"   Status bits: 0x{flight_status_bits:04X} (Bit 4 set)")
    
    # 8. ANA PARAŞÜT AÇMA (Bit 6 ve Bit 7) - İnişte yere 500m mesafe kala
    if descending_detected and not main_deployed:
        # Yerden 500m kala = mutlak 500m irtifa (güvenli)
        main_deployment_target_altitude = MAIN_DEPLOYMENT_ALTITUDE
        
        if current_altitude <= main_deployment_target_altitude:
            main_deployed = True
            main_status_sent = True  # Durum paketi de gönderildi sayılır
            
            # Bit 6: Ana paraşüt durum paketi
            update_flight_status_bit(6, True)
            # Bit 7: Ana paraşüt açılma
            update_flight_status_bit(7, True)
            
            # Ana paraşüt ateşle
            second_deployment.value(1)
            
            print(f"📦 ANA PARAŞÜT DURUM PAKETİ GÖNDERİLDİ: {current_altitude:.1f}m")
            print(f"🪂 ANA PARAŞÜT AÇILDI! İrtifa: {current_altitude:.1f}m")
            print(f"   Yerden {MAIN_DEPLOYMENT_ALTITUDE}m eşiği - Hedef: {main_deployment_target_altitude:.1f}m")
            print(f"   Deniz seviyesinden yükseklik: {current_altitude:.1f}m")
            print(f"   Status bits: 0x{flight_status_bits:04X} (Bit 6 ve 7 set)")
            
            time.sleep_ms(500)
            #second_deployment.value(0)  # Pyro sinyalini sonlandır
    
    # Önceki irtifayı güncelle
    previous_altitude = current_altitude

# --- Sensör Okuma Fonksiyonları ---
def calculate_altitude(pressure_hpa):
    """Basınçtan irtifa hesaplar"""
    if pressure_hpa <= 0:
        return 0.0
    
    # Daha hassas irtifa hesaplama
    ratio = pressure_hpa / SEA_LEVEL_PRESSURE_HPA
    if ratio <= 0:
        return 0.0
    
    altitude = 44330.0 * (1.0 - pow(ratio, 0.1902949))
    return round(altitude, 6)  # 6 ondalık hassasiyet

def read_sensor_data():
    """Gerçek sensör verilerini okur"""
    global last_valid_accel, last_valid_angles, bno_data_valid, bno, sd_writing
    print("🔍 Sensör verileri okunuyor...")
    sensor_data = {
        'altitude': 0.0,
        'pressure': 1013.25,
        'accel_x': 0.0,
        'accel_y': 0.0,
        'accel_z': -9.81,
        'angle_x': 0.0,
        'angle_y': 0.0,
        'angle_z': 0.0
    }
    
    # BMP280'den basınç ve irtifa oku (Kalman filtresi ile)
    if bmp:
        try:
            temp_bmp = bmp.temperature_kalman
            press_pa = bmp.pressure_kalman
            press_hpa = press_pa / 100.0
            raw_altitude = calculate_altitude(press_hpa)
            
            # Normal modda deniz seviyesine göre mutlak yükseklik gönder
            altitude = raw_altitude  # Ham irtifa kullan
            
            # İrtifa debug çıktısı
            print(f"  🌡️ BMP280 (Kalman): Sıcaklık={temp_bmp:.2f}°C, Basınç={press_hpa:.3f}hPa, İrtifa={altitude:.2f}m")
            
            sensor_data['pressure'] = press_hpa
            sensor_data['altitude'] = altitude
        except Exception as e:
            print(f"BMP280 okuma hatası: {e}")
    
    # BNO055'den ivme ve açı verilerini oku
    if bno:
        try:
            # SD yazımı sırasında taze I2C erişimini atla, cache değerleri kullan
            if sd_writing:
                sensor_data['accel_x'] = last_valid_accel['x']
                sensor_data['accel_y'] = last_valid_accel['y']
                sensor_data['accel_z'] = last_valid_accel['z']
                sensor_data['angle_x'] = last_valid_angles['pitch']
                sensor_data['angle_y'] = last_valid_angles['roll']
                sensor_data['angle_z'] = last_valid_angles['yaw']
                sensor_data['bno_ok'] = bno_data_valid
                return sensor_data

            # BNO055 API'sine göre veri okuma (retry ile)
            retries = 3
            accel_data = None
            euler_data = None
            last_error = None
            for _ in range(retries):
                try:
                    accel_data = bno.accel()  # m/s² cinsinden
                    euler_data = bno.euler()  # derece cinsinden (heading, roll, pitch)
                    break
                except Exception as e:
                    last_error = e
                    time.sleep_ms(10)
            if accel_data is None or euler_data is None:
                raise last_error if last_error else Exception('BNO055 read failed')
            
            # İvme verileri (m/s² cinsinden)
            sensor_data['accel_x'] = accel_data[0]
            sensor_data['accel_y'] = accel_data[1]
            sensor_data['accel_z'] = accel_data[2]
            print(f"  📊 BNO055 İvme: X={sensor_data['accel_x']:.3f}m/s², Y={sensor_data['accel_y']:.3f}m/s², Z={sensor_data['accel_z']:.3f}m/s²")
            
            # Açı verileri (derece cinsinden) - BNO055 euler açıları
            # euler() fonksiyonu (heading, roll, pitch) döndürür
            sensor_data['angle_x'] = euler_data[2]  # pitch (euler_data[2])
            sensor_data['angle_y'] = euler_data[1]  # roll (euler_data[1])
            sensor_data['angle_z'] = euler_data[0]  # yaw/heading (euler_data[0])
            print(f"  📐 BNO055 Açılar: Pitch={sensor_data['angle_x']:.2f}°, Roll={sensor_data['angle_y']:.2f}°, Yaw={sensor_data['angle_z']:.2f}°")

            # Roket açısı (0-180°): Roketin z ekseni ile yer yüzü normalinin
            # yaptığı küçük açı. Yer yüzü normali yerçekimi vektörünün tersi yönündedir.
            try:
                gx, gy, gz = bno.gravity()  # m/s² cinsinden
                g_mag = math.sqrt(gx*gx + gy*gy + gz*gz)
                if g_mag > 0.001:
                    cos_theta = (-gz) / g_mag  # -gz: yer yüzü normali (+Z ile 0° yapınca cos 1 olur)
                    if cos_theta > 1.0:
                        cos_theta = 1.0
                    elif cos_theta < -1.0:
                        cos_theta = -1.0
                    rocket_angle = math.degrees(math.acos(cos_theta))
                else:
                    rocket_angle = 0.0
            except Exception:
                # Yedek: ivme verisinden tahmin (durağan halde yeterli)
                ax, ay, az = sensor_data['accel_x'], sensor_data['accel_y'], sensor_data['accel_z']
                a_mag = math.sqrt(ax*ax + ay*ay + az*az)
                if a_mag > 0.001:
                    cos_theta = (-az) / a_mag
                    if cos_theta > 1.0:
                        cos_theta = 1.0
                    elif cos_theta < -1.0:
                        cos_theta = -1.0
                    rocket_angle = math.degrees(math.acos(cos_theta))
                else:
                    rocket_angle = 0.0

            sensor_data['rocket_angle'] = rocket_angle

            # Başarılı okuma: son geçerli değerleri güncelle
            last_valid_accel = {'x': sensor_data['accel_x'], 'y': sensor_data['accel_y'], 'z': sensor_data['accel_z']}
            last_valid_angles = {'pitch': sensor_data['angle_x'], 'roll': sensor_data['angle_y'], 'yaw': sensor_data['angle_z']}
            bno_data_valid = True
            sensor_data['bno_ok'] = True
        except Exception as e:
            print(f"BNO055 okuma hatası: {e}")
            # Hata halinde son geçerli değerleri koru ve BNO055'yi yeniden başlatmayı dene
            sensor_data['accel_x'] = last_valid_accel['x']
            sensor_data['accel_y'] = last_valid_accel['y']
            sensor_data['accel_z'] = last_valid_accel['z']
            sensor_data['angle_x'] = last_valid_angles['pitch']
            sensor_data['angle_y'] = last_valid_angles['roll']
            sensor_data['angle_z'] = last_valid_angles['yaw']
            sensor_data['bno_ok'] = False
            bno_data_valid = False
            # Otomatik yeniden başlatma (hafif)
            try:
                time.sleep_ms(20)
                # I2C hız zaten 100kHz; BNO055 nesnesini yeniden oluştur
                bno = BNO055(i2c_bno)
            except Exception:
                pass

    # GPS verilerini oku - get_data() metodu yok, doğrudan özellikleri kullan
    if gps:
        try:
            # get_data() metodu yok, doğrudan özellikleri kullan
            sensor_data['latitude'] = gps.latitude
            sensor_data['longitude'] = gps.longitude
            sensor_data['speed'] = gps.speed_kmh
            sensor_data['altitude_gps'] = gps.altitude
            sensor_data['hdop'] = gps.hdop
            sensor_data['satellites'] = gps.satellites_in_use
            sensor_data['gps_fix'] = gps.fix
    
        except Exception as e:
            print(f"GPS okuma hatası: {e}")
    
    return sensor_data

# --- Kurulum ---
print("\n--- Kurulum Aşaması ---")
initial_altitude = 0
if bmp:
    try:
        initial_pressure_pa = bmp.pressure_kalman
        initial_pressure_hpa = initial_pressure_pa / 100
        initial_altitude = calculate_altitude(initial_pressure_hpa)
        print("BMP280 referans noktası ayarlandı (Kalman filtresi ile).")
    except Exception as e:
        print(f"HATA: BMP280 referans okuması başarısız! {e}")

if bno:
    print("\nBNO055 kalibrasyonu arkaplanda yönetilecek.")
    time.sleep(0.5)
    # Offsetler yüklendiyse yalnızca durum logla
    if globals().get('bno_offsets_loaded', False):
        s = bno.cal_status()
        print(f"Offsetler yüklendi: sys {s[0]} gyro {s[1]} accel {s[2]} mag {s[3]}")
    else:
        # Başlangıçta IMUPLUS'a geçip manyetometreyi sonradan kalibre edeceğiz
        try:
            bno.mode(IMUPLUS_MODE)
            print("BNO055 IMUPLUS moduna alındı (mag olmadan IMU çalışır).")
        except Exception as _e:
            print("IMUPLUS moda geçilemedi:", _e)

print("-" * 50)
print("Sistem hazır:")
print("- Sensör verileri okunuyor...")
print("- LoRa ile veri gönderimi aktif...")
print("- GPS UART aktif ve veri bekleniyor...")
print("-" * 50)


# --- YENİ EKLENEN KOD: BAŞLANGIÇ SİNYALİ (PIN 21) ---
print("\nBaşlangıç sinyali veriliyor (Pin 21)...")

# 3 kere hızlı yanıp sön (0.2 sn aralıkla)
for _ in range(3):
    led_pin_21.value(1)
    time.sleep(0.2)
    led_pin_21.value(0)
    time.sleep(0.2)

# 1.2 saniye yanık, ardından 1 saniye sönük bekle
led_pin_21.value(1)
time.sleep(1.2)
led_pin_21.value(0)
time.sleep(0.5)

# 2 kere çok hızlı yanıp sön (0.1 sn aralıkla)
for _ in range(2):
    led_pin_21.value(1)
    time.sleep(0.1)
    led_pin_21.value(0)
    time.sleep(0.1)

print("Başlangıç sinyali tamamlandı.")
print("-" * 50)
# -------------------------------------------------------------

# --- ANA DÖNGÜ ---
last_lora_time = time.ticks_ms()
last_gps_debug_time = time.ticks_ms()  # GPS debug için yeni zamanlayıcı
last_sd_write_time = time.ticks_ms()
SD_WRITE_INTERVAL_MS = 2000  # SD'ye bağımsız olarak yazma aralığı

while True:
    try:
        # Sensör verilerini oku ve algoritma çalıştır
        current_sensor_data = read_sensor_data()
        flight_algorithm(current_sensor_data)

        # --- BNO055 Arkaplan Manyetometre Kalibrasyonu ---
        if bno and not bno_full_cal_saved:
            try:
                s = bno.cal_status()
                # Tam kalibrasyon olduğunda bir defa offset kaydet
                if s[0] > 0 and s[1] == 3 and s[2] == 3 and s[3] == 3:
                    try:
                        offsets = bno.sensor_offsets()
                        save_path = None
                        for _path in ("/sd/bno_offsets.bin", "/bno_offsets.bin"):
                            try:
                                with open(_path, "wb") as f:
                                    f.write(offsets)
                                save_path = _path
                                break
                            except Exception:
                                continue
                        if save_path:
                            print(f"[AUTO] BNO055 offsetleri kaydedildi: {save_path}")
                        else:
                            print("[AUTO] Uyarı: BNO055 offsetlerini kaydetmek için yol bulunamadı.")
                        bno_full_cal_saved = True
                    except Exception as _se:
                        print("[AUTO] Offset kaydetme hatası:", _se)
                else:
                    # Mag 0 ise aralıklı kısa MAGONLY denemeleri yap
                    now = time.ticks_ms()
                    # Aktif bir deneme varsa süresi dolunca NDOF/IMUPLUS'a dön
                    if bno_bg_cal['attempt_active']:
                        if time.ticks_diff(bno_bg_cal['attempt_end_ms'], now) <= 0:
                            try:
                                bno.mode(NDOF_MODE)
                            except Exception:
                                try:
                                    bno.mode(IMUPLUS_MODE)
                                except Exception:
                                    pass
                            bno_bg_cal['attempt_active'] = False
                            bno_bg_cal['last_attempt_ms'] = now
                            print("[AUTO] MAGONLY denemesi bitti, normal moda dönüldü.")
                    else:
                        # Yeni deneme koşulları
                        if s[3] == 0 and bno_bg_cal['mag_attempts'] < 6:
                            # Cooldown süresi geçti mi?
                            if time.ticks_diff(now, bno_bg_cal['last_attempt_ms']) >= bno_bg_cal['cooldown_ms']:
                                try:
                                    print("[AUTO] MAGONLY kısa deneme başlıyor (2-3s)...")
                                    bno.mode(MAGONLY_MODE)
                                    try:
                                        bno.config(MAG, (30,))
                                    except Exception:
                                        pass
                                    bno_bg_cal['attempt_active'] = True
                                    bno_bg_cal['attempt_end_ms'] = time.ticks_add(now, bno_bg_cal['attempt_ms'])
                                    bno_bg_cal['mag_attempts'] += 1
                                except Exception as _re:
                                    print("[AUTO] MAGONLY denemesi hatası:", _re)
            except Exception as _ce:
                print("[AUTO] Kalibrasyon kontrol hatası:", _ce)
        
        # GPS verilerini sürekli parse et - gps_test.py'deki gibi
        gps_data_received = False
        gps_chars_processed = 0
        
        # GPS UART'tan tüm mevcut verileri oku
        while gps_uart.any():
            char_byte = gps_uart.read(1)
            if char_byte:
                try:
                    char = chr(char_byte[0])
                    gps.update(char)
                    gps_data_received = True
                    gps_chars_processed += 1
                except Exception as e:
                    print(f"GPS char parse hatası: {e}")

        # GPS durumunu periyodik olarak raporla (gps_test.py'deki gibi)
        current_time = time.ticks_ms()
        if time.ticks_diff(current_time, last_gps_debug_time) >= 2000:  # 2 saniyede bir
            print(f"GPS Status: Fixed={gps.is_fixed}, Fix={gps.fix}, Lat={gps.latitude:.6f}, Lon={gps.longitude:.6f}, HDOP={gps.hdop:.1f}")
            print(f"GPS Details: Satellites={gps.satellites_in_use}, Speed={gps.speed_kmh:.1f}km/h, Alt={gps.altitude:.1f}m")
            print(f"GPS Raw: Fix={gps.fix}, is_fixed={gps.is_fixed}")
            print(f"GPS UART: Buffer={gps_uart.any()} bytes, Chars processed={gps_chars_processed}, Data received={gps_data_received}")
            last_gps_debug_time = current_time
        
        # SD karta bağımsız periyodik yazma
        sd_now = time.ticks_ms()
        if sd_mounted and csv_file_path and time.ticks_diff(sd_now, last_sd_write_time) >= SD_WRITE_INTERVAL_MS:
            try:
                sd_writing = True
                basinc = float(current_sensor_data.get('pressure', 0.0))
                irtifa = float(current_sensor_data.get('altitude', 0.0))
                pitch = float(current_sensor_data.get('angle_x', 0.0))
                roll = float(current_sensor_data.get('angle_y', 0.0))
                yaw = float(current_sensor_data.get('angle_z', 0.0))
                speed = float(getattr(gps, 'speed_kmh', 0.0) or 0.0)
                hdop_val = float(getattr(gps, 'hdop', 0.0) or 0.0)
                lat = float(getattr(gps, 'latitude', 0.0) or 0.0)
                lon = float(getattr(gps, 'longitude', 0.0) or 0.0)
                line = f"{basinc:.2f},{irtifa:.2f},{pitch:.2f},{roll:.2f},{yaw:.2f},{speed:.2f},{hdop_val:.1f},{lat:.6f},{lon:.6f}\n"
                with open(csv_file_path, 'a') as fcsv:
                    fcsv.write(line)
            except Exception as e:
                print("CSV yazma hatası:", e)
            finally:
                sd_writing = False
            last_sd_write_time = sd_now

        # LoRa ile periyodik veri gönder (1Hz)
        if time.ticks_diff(current_time, last_lora_time) >= UPDATE_INTERVAL_MS:
            # Gerçek sensör verilerini LoRa ile gönder
            sensor_data = current_sensor_data
            
            # LoRa paketleri oluştur
            packet1_parts = []
            packet1_parts.append(f"P:{sensor_data['pressure']:.2f}")
            packet1_parts.append(f"Alt:{sensor_data['altitude']:.2f}")
            packet1_parts.append(f"Pitch:{sensor_data['angle_x']:.1f}")
            packet1_parts.append(f"Roll:{sensor_data['angle_y']:.1f}")
            packet1_parts.append(f"Yaw:{sensor_data['angle_z']:.1f}")
            # Belgeye göre roket açısı (0-180°)
            angle_to_send = float(current_sensor_data.get('rocket_angle', 0.0) if 'current_sensor_data' in locals() else sensor_data.get('rocket_angle', 0.0))
            packet1_parts.append(f"Angle:{angle_to_send:.2f}")
            # Status alanı: 0=hiç açılmadı, 2=ilk açıldı-ikinci açılmadı,
            # 3=ikinci açıldı-ilk açılmadı, 4=ikisi de açıldı
            status_value = 0
            if drogue_deployed and main_deployed:
                status_value = 4
            elif drogue_deployed and not main_deployed:
                status_value = 2
            elif main_deployed and not drogue_deployed:
                status_value = 3
            packet1_parts.append(f"Status:{status_value}")
            packet1_to_send = "P1," + ",".join(packet1_parts)
            
            # GPS verilerini gönder - fix olmasa bile koordinatları gönder
            packet2_parts = []
            if gps.is_fixed:  # GPS sabit olduğu sürece gerçek verileri gönder
                packet2_parts.append(f"RLat:{gps.latitude:.6f}")
                packet2_parts.append(f"RLon:{gps.longitude:.6f}")
                packet2_parts.append(f"Speed:{gps.speed_kmh:.1f}")
                packet2_parts.append(f"HDOP:{gps.hdop:.1f}")
            else:
                # GPS sabit değilse 0 değerleri gönder
                packet2_parts.append(f"RLat:{gps.latitude:.6f}")
                packet2_parts.append(f"RLon:{gps.longitude:.6f}")
                packet2_parts.append(f"Speed:{gps.speed_kmh:.1f}")
                packet2_parts.append(f"HDOP:{gps.hdop:.1f}")
                packet2_parts.append("NoFix")
            
            packet2_to_send = "R1," + ",".join(packet2_parts)

            packet3_parts = []
            packet3_parts.append(f"Status:0x{flight_status_bits:04X}")
            packet3_to_send = "P2," + ",".join(packet3_parts)
            
            try:
                e32_uart.write(packet1_to_send.encode('utf-8') + b'\n')
                time.sleep_ms(50)
                e32_uart.write(packet2_to_send.encode('utf-8') + b'\n')
                time.sleep_ms(50)
            except Exception as e:
                print(f"LoRa gönderim hatası: {e}")
            
            last_lora_time = current_time
        
        time.sleep_ms(10)  # CPU yükünü azalt
        
    except Exception as e:
        print(f"Ana döngü hatası: {e}")
        time.sleep(1)


