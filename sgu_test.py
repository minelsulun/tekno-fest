from machine import Pin
import time

# GPIO26 çıkış pini olarak ayarlanıyor
p = Pin(27, Pin.OUT)
# HIGH sinyali ver
time.sleep(1)
p.value(1)
time.sleep(1.5)

# LOW sinyali ver
p.value(0)
