"""
BNO055 Test Kodu - MicroPython
I2C: SDA=GPIO14, SCL=GPIO15  (I2C bus 1)
Baslangic konumu otomatik olarak 0 alinir.
"""

from machine import I2C, Pin
from bno055_kutup import BNO055, MODE_NDOF
import time


# ──────────────────────────────────────────────
#  MOD SECİMİ
#  "plotter"  → Arduino Serial Plotter / 3D görsel icin
#  "terminal" → Okunabilir terminal cikti
# ──────────────────────────────────────────────

MOD = "plotter"   # <-- buradan degistir

# Plotter kanalları (True=goster, False=gizle)
KANALLAR = {
    "ax": True,  "ay": True,  "az": True,
    "h" : True,  "r" : True,  "p" : True,
    "mx": True,  "my": True,  "mz": True,
}


# ──────────────────────────────────────────────
#  I2C ve Sensor Baslat
# ──────────────────────────────────────────────

def init_sensor():
    if MOD != "plotter":
        print("=" * 50)
        print("  BNO055 Baslatiliyor  |  Mod: " + MOD)
        print("  SDA: GPIO14  SCL: GPIO15  Bus: I2C1")
        print("=" * 50)

    i2c = I2C(1, scl=Pin(15), sda=Pin(14), freq=400_000)

    devices = i2c.scan()
    if not devices:
        print("[HATA] I2C hattinda cihaz bulunamadi!")
        return None

    try:
        imu = BNO055(i2c, mode=MODE_NDOF)
    except RuntimeError as e:
        print("[HATA] " + str(e))
        return None

    if MOD != "plotter":
        chip_id = imu.chip_id()
        status, error = imu.system_status()
        print("[OK]  Chip ID  : 0x{:02X}".format(chip_id))
        print("[OK]  Sys Durum: {}  Hata: {}".format(status, error))

    return imu


# ──────────────────────────────────────────────
#  Baslangic Ofseti Al
#  İlk N okumayı ortalar, o noktayı sıfır kabul eder
# ──────────────────────────────────────────────

def ofset_al(imu, n=10):
    if MOD != "plotter":
        print("\n[>>] Baslangic konumu aliniyor, hareket ettirme...")

    h_top = r_top = p_top = 0.0
    for _ in range(n):
        h, r, p = imu.euler()
        h_top += h
        r_top += r
        p_top += p
        time.sleep_ms(50)

    ofset = (h_top / n, r_top / n, p_top / n)

    if MOD != "plotter":
        print("[OK]  Ofset -> H:{:+.3f}  R:{:+.3f}  P:{:+.3f}\n".format(*ofset))

    return ofset


# ──────────────────────────────────────────────
#  Açı farkı hesapla (-180 ile +180 arası tut)
# ──────────────────────────────────────────────

def aci_farki(deger, ofset):
    fark = deger - ofset
    # Heading 0-360 döngüsel, farkı -180/+180 arasına al
    while fark >  180: fark -= 360
    while fark < -180: fark += 360
    return fark


# ──────────────────────────────────────────────
#  MOD 1: Plotter
# ──────────────────────────────────────────────

def mod_plotter(imu, ofset):
    data = imu.all_data()
    ax, ay, az = data["accel"]
    ham_h, ham_r, ham_p = data["euler"]
    mx, my, mz = data["magnetic"]

    h = aci_farki(ham_h, ofset[0])
    r = aci_farki(ham_r, ofset[1])
    p = aci_farki(ham_p, ofset[2])

    values = [
        ("ax", ax), ("ay", ay), ("az", az),
        ("h",  h),  ("r",  r),  ("p",  p),
        ("mx", mx), ("my", my), ("mz", mz),
    ]
    parts = []
    for key, val in values:
        if KANALLAR.get(key, True):
            parts.append("{}:{:.3f}".format(key, val))
    print(",".join(parts))


# ──────────────────────────────────────────────
#  MOD 2: Terminal
# ──────────────────────────────────────────────

def mod_terminal(imu, ofset, sample):
    data = imu.all_data()
    ax, ay, az = data["accel"]
    ham_h, ham_r, ham_p = data["euler"]
    mx, my, mz = data["magnetic"]

    h = aci_farki(ham_h, ofset[0])
    r = aci_farki(ham_r, ofset[1])
    p = aci_farki(ham_p, ofset[2])

    print("ORNEK #{}".format(sample))
    print("  IVME    (m/s2)   X:{:+8.3f}  Y:{:+8.3f}  Z:{:+8.3f}".format(ax, ay, az))
    print("  EULER   (derece) H:{:+8.2f}  R:{:+8.2f}  P:{:+8.2f}".format(h, r, p))
    print("  MANYETIK(uT)     X:{:+8.3f}  Y:{:+8.3f}  Z:{:+8.3f}".format(mx, my, mz))
    print("-" * 55)


# ──────────────────────────────────────────────
#  Ana Dongu
# ──────────────────────────────────────────────

def main():
    imu = init_sensor()
    if imu is None:
        return

    ofset = ofset_al(imu, n=10)

    if MOD == "terminal":
        print("[>>] Olcum basliyor (Ctrl+C ile durdur)...\n")

    sample = 0
    try:
        while True:
            sample += 1
            if MOD == "plotter":
                mod_plotter(imu, ofset)
                time.sleep_ms(100)
            else:
                mod_terminal(imu, ofset, sample)
                time.sleep_ms(500)

    except KeyboardInterrupt:
        if MOD != "plotter":
            print("\n[OK]  Durduruldu.")


main()