from machine import Pin
import time

led_pin_21 = Pin(21, Pin.OUT)
led_pin_21.value(0)

while True:
    time.sleep(0.1)
    led_pin_21.value(1)
    
    time.sleep(0.1)