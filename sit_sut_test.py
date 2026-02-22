# Gerekli kütüphaneleri içe aktar
from machine import Pin, I2C, UART
import time
import math
import struct
import bmp280

from bno055 import BNO055, MAG, MAGONLY_MODE, NDOF_MODE, IMUPLUS_MODE


# --- Sabit Değerler (Güncellenmiş Gereksinimler) ---
# Deployment limitleri
DROGUE_DEPLOYMENT_ALTITUDE = 2500  # Minimum irtifa eşiği (apogee tespiti için)
MAIN_STATUS_ALTITUDE = 650         # Ana paraşüt durum paketi irtifası (KULLANILMIYOR)
MAIN_DEPLOYMENT_ALTITUDE = 650   # Ana paraşüt açma irtifası (yere 500m mesafe kala)
ANGLE_LIMIT_DEGREES = 60           # angle_y 60° üstü (apogee tespiti için)
PRESSURE_DROP_THRESHOLD = 1.0      # Basınç düşüş eşiği (hPa)
LAUNCH_DETECTION_ACCELERATION = 19.62  # Kalkış tespiti için ivme (m/s²) - 2.0g = 19.62 m/s²

# --- EKLENEN PIN TANIMLAMALARI (LÜTFEN KENDİ DONANIMINIZA GÖRE DÜZENLEYİN) ---
FIRST_DEPLOYMENT_PIN = 26
SECOND_DEPLOYMENT_PIN = 27
# -----------------------------------------------------------------------------

# --- Test Cihazı Haberleşme Ayarları (test.py'den) ---
TEST_BAUD_RATE = 115200
TEST_PARITY = None
TEST_DATA_BITS = 8
TEST_STOP_BITS = 1
TEST_UART_ID = 0
TEST_RX_PIN = 1
TEST_TX_PIN = 0

# Dökümanda belirtilen paket yapıları
COMMAND_HEADER = 0xAA
COMMAND_FOOTER = b'\x0D\x0A'
COMMAND_PACKET_LENGTH = 5

TELEMETRY_HEADER = 0xAB
TELEMETRY_FOOTER = b'\x0D\x0A'
TELEMETRY_PACKET_LENGTH = 36

# Komut değerleri
SIT_COMMAND = 0x20
SUT_COMMAND = 0x22
STOP_COMMAND = 0x24

# Test modları
current_mode = "NORMAL"

# --- Sensör Ayarları (main.py'den) ---
SEA_LEVEL_PRESSURE_HPA = 1013.25

# E32 LoRa Ayarları
E32_UART_ID = 1
E32_TX_PIN = Pin(8)
E32_RX_PIN = Pin(9)

UPDATE_INTERVAL_MS = 500

# --- Donanım Başlatma ---
print("Donanım arayüzleri başlatılıyor...")

# Test cihazı için RS232-TTL UART
test_uart = UART(TEST_UART_ID, baudrate=TEST_BAUD_RATE, bits=TEST_DATA_BITS, 
                 parity=TEST_PARITY, stop=TEST_STOP_BITS, tx=Pin(TEST_TX_PIN), rx=Pin(TEST_RX_PIN))

# Sensörler için I2C
i2c_bmp = I2C(0, scl=Pin(17), sda=Pin(16))
i2c_bno = I2C(1, scl=Pin(15), sda=Pin(14), freq=400000)

# E32 LoRa için UART
e32_uart = UART(E32_UART_ID, baudrate=9600, tx=E32_TX_PIN, rx=E32_RX_PIN)

# Diğer sensör pinleri (DHT ve MQ135 kaldırıldı)

# Çıkış Pinleri
first_deployment = Pin(FIRST_DEPLOYMENT_PIN, Pin.OUT)
second_deployment = Pin(SECOND_DEPLOYMENT_PIN, Pin.OUT)
first_deployment.value(0)
second_deployment.value(0)

# --- YENİ EKLENEN BAŞLANGIÇ LED PINI ---
led_pin_21 = Pin(21, Pin.OUT)
led_pin_21.value(0)
# -----------------------------------------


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
    # BNO055 eksen yapılandırması: transpose ve sign parametreleri ile eksen düzeltmesi
    # transpose=(0, 1, 2): eksenlerin sırası (x, y, z)
    # sign=(0, 0, 0): eksenlerin işareti (0=normal, 1=ters)
    # Kartı x ekseninde dikey tuttuğunuzda pitch değeri yerine roll değeri geliyorsa
    # eksen haritalamasını düzeltmemiz gerekiyor
    
    # Seçenek 1: X ve Y eksenlerini değiştir (genellikle en yaygın çözüm)
    bno = BNO055(i2c_bno, transpose=(1, 0, 2), sign=(0, 0, 0))
    
    # Seçenek 2: Eğer yukarıdaki çalışmazsa, bu seçenekleri deneyin:
    # bno = BNO055(i2c_bno, transpose=(0, 2, 1), sign=(0, 0, 0))  # Y ve Z eksenlerini değiştir
    # bno = BNO055(i2c_bno, transpose=(2, 1, 0), sign=(0, 0, 0))  # X ve Z eksenlerini değiştir
    # bno = BNO055(i2c_bno, transpose=(0, 1, 2), sign=(1, 0, 0))  # X eksenini ters çevir
    # bno = BNO055(i2c_bno, transpose=(0, 1, 2), sign=(0, 1, 0))  # Y eksenini ters çevir
    
    print("BNO055 sensörü başarıyla bulundu (eksen düzeltmesi uygulandı).")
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

# DHT ve MQ135 sensörleri kaldırıldı

# RS232 test fonksiyonları kaldırıldı - rs232_test.py kullanın

# --- Test Cihazı Protokol Fonksiyonları (test.py'den) ---
def calculate_checksum(data):
    """Paket verisinin 256'ya göre modunu alarak checksum hesaplar."""
    checksum = sum(data) % 256
    return checksum

def parse_command_packet(packet):
    """Komut paketini ayrıştırır (5 byte)"""
    if len(packet) != COMMAND_PACKET_LENGTH:
        print(f"Hata: Geçersiz komut paketi uzunluğu. Beklenen: {COMMAND_PACKET_LENGTH}, Gelen: {len(packet)}")
        return None
    
    if not packet.endswith(COMMAND_FOOTER):
        print("Hata: Geçersiz komut paketi bitiş baytları.")
        return None
    
    if packet[0] != COMMAND_HEADER:
        print("Hata: Geçersiz komut paketi başlık baytı.")
        return None
    
    command = packet[1]
    received_checksum = packet[2]
    calculated_checksum = (COMMAND_HEADER + command) % 256
    
    if received_checksum != calculated_checksum:
        print(f"Hata: Komut checksum uyuşmuyor. Hesaplanan: {calculated_checksum}, Gelen: {received_checksum}")
        return None
    
    return command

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
        if abs(current_accel_z) > LAUNCH_DETECTION_ACCELERATION or current_altitude > (initial_altitude + 10):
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
    
    # Debug bilgisi
    #debug_info = f"Uçuş: Alt={current_altitude:.1f}m, Max={max_altitude:.1f}m, P={current_pressure:.1f}hPa, Tilt={current_tilt:.1f}°, Status=0x{flight_status_bits:04X}"
    #if apogee_detected:
    #    debug_info += f", Düşüş={max_altitude - current_altitude:.1f}m"
    #print(debug_info)

def parse_telemetry_packet(packet):
    """Telemetri paketini ayrıştırır (35 byte) - SUT modunda gelen sentetik veriler"""
    
    # Debug: Gelen paketi hex formatında göster (list comprehension scope sorunu düzeltme)
    hex_values = []
    for byte_val in packet:
        hex_values.append(f'{byte_val:02X}')
    hex_packet = ' '.join(hex_values)
    #print(f"DEBUG: Gelen telemetri paketi ({len(packet)} byte): {hex_packet}")
    
    if len(packet) != TELEMETRY_PACKET_LENGTH:
        print(f"Hata: Geçersiz telemetri paketi uzunluğu. Beklenen: {TELEMETRY_PACKET_LENGTH}, Gelen: {len(packet)}")
        return None
    
    # Debug: Paket yapısı analizi
    #print(f"DEBUG: Header: {packet[0]:02X}")
    # Geçici: List comprehension scope sorunu test
    last_three_bytes = packet[-3:]
    hex_bytes = []
    for byte_val in last_three_bytes:
        hex_bytes.append(f'{byte_val:02X}')
    #print(f"DEBUG: Son 3 byte: {' '.join(hex_bytes)}")
    
    # Test cihazının gerçek footer formatını kontrol et
    # Paket sonunda 0D varsa, eksik 0A olabilir ya da farklı format kullanılıyor
    if packet[-1] == 0x0D:
        print("DEBUG: Paket 0x0D ile bitiyor - Footer eksik 0x0A olabilir")
        # Geçici çözüm: Sadece 0x0D kontrolü yap
        expected_footer = b'\x0D'
        if packet.endswith(expected_footer):
            print("DEBUG: Paket geçerli (sadece 0x0D footer)")
            # Checksum pozisyonu: son 2. byte
            checksum_pos = -2
        else:
            print("Hata: Geçersiz telemetri paketi bitiş baytları.")
            return None
    else:
        # Normal footer kontrolü
        expected_footer = TELEMETRY_FOOTER
        actual_footer = packet[-2:]
        # Geçici: List comprehension scope sorunu düzeltme
        expected_hex = []
        for byte_val in expected_footer:
            expected_hex.append(f'{byte_val:02X}')
        actual_hex = []
        for byte_val in actual_footer:
            actual_hex.append(f'{byte_val:02X}')
        #print(f"DEBUG: Beklenen footer: {' '.join(expected_hex)}")
        #print(f"DEBUG: Gerçek footer: {' '.join(actual_hex)}")
        
        if not packet.endswith(TELEMETRY_FOOTER):
            print("Hata: Geçersiz telemetri paketi bitiş baytları.")
            return None
        checksum_pos = -3
    
    if packet[0] != TELEMETRY_HEADER:
        print("Hata: Geçersiz telemetri paketi başlık baytı.")
        return None
    
    # Checksum hesaplama - pozisyon footer formatına göre değişiyor
    if checksum_pos == -2:
        # Sadece 0x0D footer durumu: checksum son 2. byte
        data_to_check = packet[0:-2]  # Header + data (checksum ve footer hariç)
        received_checksum = packet[-2]
    else:
        # Normal 0x0D 0x0A footer durumu: checksum son 3. byte  
        data_to_check = packet[0:-3]  # Header + data (checksum ve footer hariç)
        received_checksum = packet[-3]
    
    calculated_checksum = calculate_checksum(data_to_check)
    #print(f"DEBUG: Checksum hesaplama - Data uzunluğu: {len(data_to_check)}, Hesaplanan: {calculated_checksum:02X}, Gelen: {received_checksum:02X}")
    
    if received_checksum != calculated_checksum:
        print(f"Hata: Telemetri checksum uyuşmuyor. Hesaplanan: {calculated_checksum}, Gelen: {received_checksum}")
        return None
    
    try:
        # Data kısmını checksum pozisyonuna göre çıkart
        if checksum_pos == -2:
            # Sadece 0x0D footer: data 1'den checksum'a kadar
            data_only = packet[1:-2]
        else:
            # Normal footer: data 1'den checksum'a kadar
            data_only = packet[1:-3]
            
        #print(f"DEBUG: Data kısmı uzunluğu: {len(data_only)} byte")
        # Geçici: List comprehension scope sorunu düzeltme
        data_hex = []
        for byte_val in data_only:
            data_hex.append(f'{byte_val:02X}')
        #print(f"DEBUG: Data kısmı hex: {' '.join(data_hex)}")
        
        # 32 byte data = 8 FLOAT32
        if len(data_only) < 32:
            print(f"Hata: Data kısmı çok kısa. Beklenen: 32, Mevcut: {len(data_only)}")
            return None
            
        altitude = struct.unpack('>f', data_only[0:4])[0]
        pressure = struct.unpack('>f', data_only[4:8])[0]
        accel_x = struct.unpack('>f', data_only[8:12])[0]
        accel_y = struct.unpack('>f', data_only[12:16])[0]
        accel_z = struct.unpack('>f', data_only[16:20])[0]
        angle_x = struct.unpack('>f', data_only[20:24])[0]
        angle_y = struct.unpack('>f', data_only[24:28])[0]
        angle_z = struct.unpack('>f', data_only[28:32])[0]
        
        return {
            'altitude': altitude,
            'pressure': pressure,
            'accel_x': accel_x,
            'accel_y': accel_y,
            'accel_z': accel_z,
            'angle_x': angle_x,
            'angle_y': angle_y,
            'angle_z': angle_z
        }
    except Exception as e:
        print(f"Hata: Telemetri veri dönüşümünde sorun oluştu: {e}")
        return None

def create_telemetry_packet(altitude, pressure, accel_x, accel_y, accel_z, angle_x, angle_y, angle_z):
    """SİT modunda gönderilecek telemetri paketini oluşturur"""
    packet = bytearray([TELEMETRY_HEADER])
    
    # Dokümantasyona göre virgülden sonra 2 basamak precision
    altitude_rounded = round(altitude, 2)
    pressure_rounded = round(pressure, 2)
    accel_x_rounded = round(accel_x, 2)
    accel_y_rounded = round(accel_y, 2)
    accel_z_rounded = round(accel_z, 2)
    angle_x_rounded = round(angle_x, 2)
    angle_y_rounded = round(angle_y, 2)
    angle_z_rounded = round(angle_z, 2)
    
    # Dokümantasyona göre Big Endian format kullan
    packet.extend(struct.pack('>f', altitude_rounded))
    packet.extend(struct.pack('>f', pressure_rounded))
    packet.extend(struct.pack('>f', accel_x_rounded))
    packet.extend(struct.pack('>f', accel_y_rounded))
    packet.extend(struct.pack('>f', accel_z_rounded))
    packet.extend(struct.pack('>f', angle_x_rounded))
    packet.extend(struct.pack('>f', angle_y_rounded))
    packet.extend(struct.pack('>f', angle_z_rounded))
    
    # Checksum hesaplama - sadece header + data (checksum hariç)
    data_for_checksum = packet[:]
    checksum = calculate_checksum(data_for_checksum)
    packet.append(checksum)
    packet.extend(TELEMETRY_FOOTER)
    
    # Debug çıktısı - deniz seviyesine göre irtifa gönderimi
    print(f"TELEMETRI GÖNDER - Deniz_seviyesi_irtifa: {altitude:.6f}m -> {altitude_rounded:.2f}m, Paket: {len(packet)}byte")
    
    # İrtifa değeri encode/decode kontrolü
    try:
        alt_bytes = struct.pack('>f', altitude_rounded)
        decoded_alt = struct.unpack('>f', alt_bytes)[0]
        print(f"  İrtifa encode test: {altitude_rounded:.2f} -> decode: {decoded_alt:.6f}")
        
        if abs(altitude_rounded - decoded_alt) > 0.001:
            print(f"  UYARI: İrtifa encode/decode farkı çok büyük!")
    except Exception as debug_error:
        print(f"  İrtifa encode debug hatası: {debug_error}")
    
    return packet

def create_status_packet(status_bits):
    """SUT modunda gönderilecek durum paketi oluşturur"""
    packet = bytearray([COMMAND_HEADER])
    data1 = status_bits & 0xFF
    packet.append(data1)
    data2 = (status_bits >> 8) & 0xFF
    packet.append(data2)
    checksum = (COMMAND_HEADER + data1 + data2) % 256
    packet.append(checksum)
    packet.extend(COMMAND_FOOTER)
    return packet

# --- Sensör Okuma Fonksiyonları (main.py'den) ---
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
    global last_valid_accel, last_valid_angles, bno_data_valid, bno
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
            
            # SIT testinde deniz seviyesine göre mutlak yükseklik gönder (referans çıkarma!)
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
            
            # İvme verileri (m/s² cinsinden) - main.py ile aynı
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
                # I2C hız zaten 400kHz; BNO055 nesnesini yeniden oluştur
                bno = BNO055(i2c_bno, transpose=(1, 0, 2), sign=(0, 0, 0))
            except Exception:
                pass
    
    return sensor_data

# --- Test Modu Fonksiyonları ---
def reset_flight_variables():
    """Tüm uçuş durumu değişkenlerini sıfırlar"""
    global flight_status_bits
    global launch_detected, motor_burnout_complete, minimum_altitude_reached
    global apogee_detected, angle_status_sent, descending_detected, drogue_deployed
    global main_status_sent, main_deployed, descent_packet_sent
    global initial_pressure, initial_altitude, previous_altitude, max_altitude, launch_time
    
    # Uçuş durumu bitlerini sıfırla
    flight_status_bits = 0
    
    # Uçuş durumu değişkenlerini sıfırla
    launch_detected = False
    motor_burnout_complete = False
    minimum_altitude_reached = False
    apogee_detected = False
    angle_status_sent = False
    descending_detected = False
    drogue_deployed = False
    main_status_sent = False
    main_deployed = False
    descent_packet_sent = False
    
    # Uçuş verilerini sıfırla
    initial_pressure = None
    initial_altitude = None
    previous_altitude = None
    max_altitude = 0
    launch_time = None
    
    # Pyro çıkışlarını kapatma güvenliği
    try:
        first_deployment.value(0)
        second_deployment.value(0)
    except:
        pass

def perform_sit_action():
    global current_mode
    print("SİT komutu alındı. SİT işlemi başlatılıyor...")
    
    # Uçuş durumunu sıfırla
    reset_flight_variables()
    
    current_mode = "SIT"
    print("✅ SİT modu - Uçuş durumu sıfırlandı!")
    print(f"   Status bits: 0x{flight_status_bits:04X}")
    time.sleep(1)

def perform_sut_action():
    global current_mode
    print("SUT komutu alındı. SUT işlemi başlatılıyor...")
    
    # Uçuş durumunu sıfırla
    reset_flight_variables()
    
    current_mode = "SUT"
    print("✅ SUT modu - Uçuş durumu sıfırlandı!")
    print(f"   Status bits: 0x{flight_status_bits:04X}")
    time.sleep(1)

def perform_stop_action():
    global current_mode
    print("Durdurma komutu alındı. Tüm işlemler durduruluyor...")
    
    # Uçuş durumunu sıfırla
    reset_flight_variables()
    
    # Test modunu sıfırla
    current_mode = "NORMAL"
    
    print("✅ STOP komutu - Tüm uçuş durumu sıfırlandı!")
    print(f"   Status bits: 0x{flight_status_bits:04X}")
    print(f"   Mod: {current_mode}")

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
print("- Test cihazından komut bekleniyor...")
print("- Sensör verileri okunuyor...")
print("- LoRa ile veri gönderimi aktif...")
print("- RS232 iletişimi hazır")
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
time.sleep(0.5)  # Hatalı girinti burada düzeltildi.

# 2 kere çok hızlı yanıp sön (0.1 sn aralıkla)
for _ in range(2):
    led_pin_21.value(1)
    time.sleep(0.1)
    led_pin_21.value(0)
    time.sleep(0.1)

print("Başlangıç sinyali tamamlandı.")
print("-" * 50)
# -------------------------------------------------------------
# -------------------------------------------------------------

# --- ANA DÖNGÜ ---
packet_buffer = bytearray()
last_telemetry_time = time.ticks_ms()
last_lora_time = time.ticks_ms()
synthetic_data = None  # SUT modunda gelen sentetik veriler

while True:
    try:
        # Sensör verilerini oku ve algoritma çalıştır (NORMAL ve SUT modlarında)
        current_sensor_data = None
        if current_mode == "NORMAL":
            current_sensor_data = read_sensor_data()
            # Normal modda da uçuş algoritmasını çalıştır (paket gönderim yok, sadece LED sistemi)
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
        
        # 1. Test cihazından komut/veri al
        if test_uart.any():
            bytes_read = test_uart.read()
            #print(bytes_read)
            if bytes_read:
                packet_buffer.extend(bytes_read)
        
        # 2. Paket işleme
        while True:
            command_header_index = packet_buffer.find(bytes([COMMAND_HEADER]))
            telemetry_header_index = packet_buffer.find(bytes([TELEMETRY_HEADER]))
            
            header_indices = []
            if command_header_index != -1:
                header_indices.append((command_header_index, 'COMMAND'))
            if telemetry_header_index != -1:
                header_indices.append((telemetry_header_index, 'TELEMETRY'))
            
            if not header_indices:
                packet_buffer = bytearray()
                break
            
            header_indices.sort()
            header_index, packet_type = header_indices[0]
            
            if packet_type == 'COMMAND':
                if len(packet_buffer) >= header_index + COMMAND_PACKET_LENGTH:
                    packet_data = packet_buffer[header_index:header_index + COMMAND_PACKET_LENGTH]
                    command = parse_command_packet(packet_data)
                    
                    if command is not None:
                        print(f"Komut paketi alındı: 0x{command:02X}")
                        
                        if command == SIT_COMMAND:
                            perform_sit_action()
                        elif command == SUT_COMMAND:
                            perform_sut_action()
                        elif command == STOP_COMMAND:
                            perform_stop_action()
                        else:
                            print(f"Bilinmeyen komut: 0x{command:02X}")
                    
                    packet_buffer = packet_buffer[header_index + COMMAND_PACKET_LENGTH:]
                else:
                    break
                    
            elif packet_type == 'TELEMETRY':
                if len(packet_buffer) >= header_index + TELEMETRY_PACKET_LENGTH:
                    packet_data = packet_buffer[header_index:header_index + TELEMETRY_PACKET_LENGTH]
                    telemetry_data = parse_telemetry_packet(packet_data)
                    
                    if telemetry_data and current_mode == "SUT":
                        print(f"Sentetik telemetri verisi alındı: {telemetry_data}")
                        synthetic_data = telemetry_data
                        # Sentetik verilerle uçuş algoritmasını çalıştır
                        flight_algorithm(telemetry_data)
                        
                    packet_buffer = packet_buffer[header_index + TELEMETRY_PACKET_LENGTH:]
                else:
                    break
        
        # 3. Test moduna göre veri gönder (10Hz)
        current_time = time.ticks_ms()
        sit_sensor_data = None  # SİT modunda kullanılacak sensör verisi
        
        if time.ticks_diff(current_time, last_telemetry_time) >= 100:
            
            if current_mode == "SIT":
                # SİT modunda gerçek sensör verilerini test cihazına gönder
                sit_sensor_data = read_sensor_data()
                telemetry_packet = create_telemetry_packet(
                    sit_sensor_data['altitude'],
                    sit_sensor_data['pressure'],
                    sit_sensor_data['accel_x'],
                    sit_sensor_data['accel_y'],
                    sit_sensor_data['accel_z'],
                    sit_sensor_data['angle_x'],
                    sit_sensor_data['angle_y'],
                    sit_sensor_data['angle_z']
                )
                test_uart.write(telemetry_packet)
                print(f"SİT telemetri gönderildi - İrtifa: {sit_sensor_data['altitude']:.2f}m")
                
            elif current_mode == "SUT":
                # SUT modunda durum paketini test cihazına gönder
                status_packet = create_status_packet(flight_status_bits)
                test_uart.write(status_packet)
                print(f"SUT durum paketi gönderildi: 0x{flight_status_bits:04X}")
                
            last_telemetry_time = current_time
        
        # 4. LoRa ile periyodik veri gönder (1Hz)
        if time.ticks_diff(current_time, last_lora_time) >= UPDATE_INTERVAL_MS:
            if current_mode == "NORMAL":
                # Normal modda gerçek sensör verilerini LoRa ile gönder
                sensor_data = read_sensor_data()
            elif current_mode == "SIT":
                # SİT modunda aynı sensör verisini kullan (tekrar okuma!)
                sensor_data = sit_sensor_data if sit_sensor_data else read_sensor_data()
            
            if current_mode == "NORMAL" or current_mode == "SIT":
                
                # DHT ve MQ135 sensörleri kaldırıldı
                
                # LoRa paketleri oluştur
                packet1_parts = []
                packet1_parts.append(f"P:{sensor_data['pressure']:.2f}")
                packet1_parts.append(f"Alt:{sensor_data['altitude']:.2f}")
                packet1_parts.append(f"Pitch:{sensor_data['angle_x']:.1f}")
                packet1_parts.append(f"Roll:{sensor_data['angle_y']:.1f}")
                packet1_parts.append(f"Yaw:{sensor_data['angle_z']:.1f}")
                packet1_to_send = "P1," + ",".join(packet1_parts)
                
                packet2_parts = []
                packet2_parts.append(f"Mode:{current_mode}")
                packet2_to_send = "P2," + ",".join(packet2_parts)
                
                try:
                    e32_uart.write(packet1_to_send.encode('utf-8') + b'\n')
                    time.sleep_ms(20)
                    e32_uart.write(packet2_to_send.encode('utf-8') + b'\n')
                    #print(f"LoRa verisi gönderildi - Mod: {current_mode}")
                except Exception as e:
                    print(f"LoRa gönderim hatası: {e}")
                    
            elif current_mode == "SUT":
                # SUT modunda sentetik verilerle test edildiğini belirten paket gönder
                try:
                    # SUT modunda sentetik veri veya geçerli sensör verisi kullan
                    data_to_use = synthetic_data if synthetic_data else current_sensor_data
                    
                    # SUT LoRa paketleri oluştur
                    sut_packet1_parts = []
                    sut_packet1_parts.append(f"P:{data_to_use['pressure']:.2f}")
                    sut_packet1_parts.append(f"Alt:{data_to_use['altitude']:.2f}")
                    sut_packet1_parts.append(f"Pitch:{data_to_use['angle_x']:.1f}")
                    sut_packet1_parts.append(f"Roll:{data_to_use['angle_y']:.1f}")
                    sut_packet1_parts.append(f"Yaw:{data_to_use['angle_z']:.1f}")
                    sut_packet1_to_send = "P1," + ",".join(sut_packet1_parts)
                    
                    sut_packet2_parts = []
                    sut_packet2_parts.append(f"Status:0x{flight_status_bits:04X}")
                    sut_packet2_parts.append(f"Mode:{current_mode}")
                    sut_packet2_to_send = "P2," + ",".join(sut_packet2_parts)
                    
                    e32_uart.write(sut_packet1_to_send.encode('utf-8') + b'\n')
                    time.sleep_ms(20)
                    e32_uart.write(sut_packet2_to_send.encode('utf-8') + b'\n')
                    print(f"LoRa verisi gönderildi - Mod: {current_mode}")
                except Exception as e:
                    print(f"SUT LoRa gönderim hatası: {e}")
            
            last_lora_time = current_time
        
        time.sleep_ms(10)  # CPU yükünü azalt
        
    except Exception as e:
        print(f"Ana döngü hatası: {e}")
        time.sleep(1)

