from machine import UART, Pin
import time
from micropy_gps import MicropyGPS

# -------------------------------------------------------------------------
# AYARLAR (Kullandığın karta göre pinleri değiştir)
# -------------------------------------------------------------------------

# Raspberry Pi Pico için örnek:
# UART ID: 0, TX Pin: GP0, RX Pin: GP1
uart = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1))

# ESP32 kullanıyorsan üstteki satırı silip alttakini açabilirsin:
# uart = UART(2, baudrate=9600, tx=Pin(17), rx=Pin(16))

# GPS Nesnesini oluştur
gps = MicropyGPS()

# Son yazdırma zamanını tutmak için (saniyede bir yazdırmak için)
last_print = time.ticks_ms()

print("GPS verisi bekleniyor... (Lutfen acik havaya cikin)")

while True:
    try:
        # UART tamponunda veri var mı kontrol et
        if uart.any():
            # Veriyi oku
            data = uart.read()
            
            # Gelen veriyi byte byte işle
            for byte in data:
                # Byte'ı karaktere çevir ve GPS kütüphanesine gönder
                # update() fonksiyonu geçerli bir cümle tamamlandığında True döner
                stat = gps.update(chr(byte))
                
                # Eğer yeni bir veri paketi başarıyla işlendiyse
                if stat:
                    # Konsolu saniyede bir güncelle (çok hızlı akmasını önlemek için)
                    current_time = time.ticks_ms()
                    if time.ticks_diff(current_time, last_print) > 1000:
                        
                        print("-" * 30)
                        if gps.is_fixed: # Fix (uydu bağlantısı) var mı?
                            print(f"Durum: BAĞLI ({gps.satellites_in_use} Uydu)")
                            print(f"Enlem : {gps.latitude:.6f}")
                            print(f"Boylam: {gps.longitude:.6f}")
                            print(f"Rakım : {gps.altitude} m")
                            print(f"Hız   : {gps.speed_kmh:.2f} km/h")
                            
                            # Google Maps linki oluşturma (telefondan kolay kontrol için)
                            print(f"Maps  : https://maps.google.com/?q={gps.latitude},{gps.longitude}")
                        else:
                            print(f"Durum: ARANIYOR... ({gps.satellites_in_use} Uydu Görüldü)")
                            print("Uydu bağlantısı bekleniyor. Modülün gökyüzünü gördüğünden emin olun.")
                        
                        last_print = current_time
                        
    except Exception as e:
        print("Hata:", e)     