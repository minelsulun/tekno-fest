"""
BNO055 IMU Kütüphanesi - MicroPython
Açıklama: 9 eksen IMU (3 ivme, 3 açı, 3 manyetik) için MicroPython kütüphanesi.
"""

import struct
from machine import I2C, Pin
import time


# ──────────────────────────────────────────────
#  I2C Adresi
# ──────────────────────────────────────────────
BNO055_ADDR_PRIMARY   = 0x28   # COM3 = GND
BNO055_ADDR_SECONDARY = 0x29   # COM3 = VCC


# ──────────────────────────────────────────────
#  Register Haritası
# ──────────────────────────────────────────────

# Chip kimlik
REG_CHIP_ID       = 0x00   # Beklenen değer: 0xA0

# Sayfa 0 register'ları
REG_PAGE_ID       = 0x07

# Kalibrasyon durumu
REG_CALIB_STAT    = 0x35

# Sistem durum / hata
REG_SYS_STATUS    = 0x39
REG_SYS_ERR       = 0x3A

# Birim seçimi
REG_UNIT_SEL      = 0x3B

# Çalışma modu
REG_OPR_MODE      = 0x3D

# Güç modu
REG_PWR_MODE      = 0x3E

# Sistem trigger (sıfırlama vb.)
REG_SYS_TRIGGER   = 0x3F

# ── İvmemetre (m/s²) ──────────────────────────
REG_ACC_X_LSB     = 0x08   # 6 byte: X_L, X_H, Y_L, Y_H, Z_L, Z_H

# ── Euler açıları (derece) ────────────────────
REG_EUL_HEADING_LSB = 0x1A  # 6 byte: Heading_L/H, Roll_L/H, Pitch_L/H

# ── Manyetometre (mikro Tesla) ────────────────
REG_MAG_X_LSB     = 0x0E   # 6 byte: X_L, X_H, Y_L, Y_H, Z_L, Z_H


# ──────────────────────────────────────────────
#  Çalışma Modları
# ──────────────────────────────────────────────
MODE_CONFIG    = 0x00
MODE_ACCONLY   = 0x01
MODE_MAGONLY   = 0x02
MODE_GYRONLY   = 0x03
MODE_ACCMAG    = 0x04
MODE_ACCGYRO   = 0x05
MODE_MAGGYRO   = 0x06
MODE_AMG       = 0x07   # Acc + Mag + Gyro (fusion yok)
MODE_IMU       = 0x08
MODE_COMPASS   = 0x09
MODE_M4G       = 0x0A
MODE_NDOF_FMC  = 0x0B
MODE_NDOF      = 0x0C   # Tam 9-eksen füzyon (önerilen)

# ──────────────────────────────────────────────
#  Güç Modları
# ──────────────────────────────────────────────
PWR_NORMAL  = 0x00
PWR_LOW     = 0x01
PWR_SUSPEND = 0x02

# ──────────────────────────────────────────────
#  Ölçek Faktörleri
# ──────────────────────────────────────────────
# İvme: REG_UNIT_SEL ile m/s² seçildiğinde  → LSB = 1/100 m/s²
ACC_SCALE   = 100.0

# Euler açı: derece seçildiğinde → LSB = 1/16 derece
EUL_SCALE   = 16.0

# Manyetometre → LSB = 1/16 µT
MAG_SCALE   = 16.0


class BNO055:
    """
    BNO055 9-eksen IMU sürücüsü (MicroPython / I2C).

    Kullanım:
        from machine import I2C, Pin
        from bno055 import BNO055

        i2c = I2C(0, scl=Pin(17), sda=Pin(16), freq=400_000)
        imu = BNO055(i2c)
        ax, ay, az = imu.acceleration()   # m/s²
        h, r, p   = imu.euler()           # derece
        mx, my, mz = imu.magnetic()       # µT
    """

    def __init__(self, i2c: I2C, address: int = BNO055_ADDR_PRIMARY,
                 mode: int = MODE_NDOF):
        self._i2c  = i2c
        self._addr = address
        self._mode = mode
        self._init_sensor()

    # ── İç Yardımcılar ────────────────────────

    def _write(self, reg: int, data: int) -> None:
        self._i2c.writeto_mem(self._addr, reg, bytes([data]))

    def _read(self, reg: int, length: int) -> bytes:
        return self._i2c.readfrom_mem(self._addr, reg, length)

    def _read_signed16(self, reg: int) -> int:
        raw = self._read(reg, 2)
        val = struct.unpack('<h', raw)[0]  # little-endian signed 16-bit
        return val

    def _read_vector(self, reg: int, scale: float) -> tuple:
        """Verilen register'dan 3 eksen (X, Y, Z) oku ve ölçekle."""
        raw = self._read(reg, 6)
        x, y, z = struct.unpack('<hhh', raw)
        return (x / scale, y / scale, z / scale)

    # ── Başlatma ──────────────────────────────

    def _init_sensor(self) -> None:
        # Chip ID kontrolü
        chip_id = self._read(REG_CHIP_ID, 1)[0]
        if chip_id != 0xA0:
            raise RuntimeError(
                f"BNO055 bulunamadı! Chip ID: 0x{chip_id:02X} (Beklenen: 0xA0). "
                "I2C bağlantısını ve adresi kontrol edin."
            )

        # Yazılımsal sıfırlama
        self._write(REG_SYS_TRIGGER, 0x20)
        time.sleep_ms(700)   # Sıfırlama sonrası bekleme

        # Normal güç modu
        self._write(REG_PWR_MODE, PWR_NORMAL)
        time.sleep_ms(10)

        # Sayfa 0 seç
        self._write(REG_PAGE_ID, 0x00)

        # Birim: ivme = m/s², açı = derece, sıcaklık = Celsius
        # UNIT_SEL: bit2=0 (m/s²), bit1=0 (derece), bit4=0 (Celsius), bit7=0 (Android)
        self._write(REG_UNIT_SEL, 0x00)
        time.sleep_ms(10)

        # Çalışma modunu ayarla (CONFIG → hedef mod)
        self._write(REG_OPR_MODE, MODE_CONFIG)
        time.sleep_ms(25)
        self._write(REG_OPR_MODE, self._mode)
        time.sleep_ms(25)

    # ── Mod Değiştirme ────────────────────────

    def set_mode(self, mode: int) -> None:
        """Çalışma modunu değiştir (önce CONFIG moduna geçer)."""
        self._write(REG_OPR_MODE, MODE_CONFIG)
        time.sleep_ms(25)
        self._mode = mode
        self._write(REG_OPR_MODE, mode)
        time.sleep_ms(25)

    def reset(self) -> None:
        """Sensörü sıfırla ve yeniden başlat."""
        self._init_sensor()

    # ── Durum ─────────────────────────────────

    def chip_id(self) -> int:
        """Chip ID'yi döndür (0xA0 olmalı)."""
        return self._read(REG_CHIP_ID, 1)[0]

    def system_status(self) -> tuple:
        """(sys_status, sys_error) tuple döndür."""
        status = self._read(REG_SYS_STATUS, 1)[0]
        error  = self._read(REG_SYS_ERR, 1)[0]
        return (status, error)

    def calibration_status(self) -> dict:
        """
        Kalibrasyon durumunu döndür.
        Her değer 0–3 arasındadır (3 = tam kalibre).
        """
        cal = self._read(REG_CALIB_STAT, 1)[0]
        return {
            "sys":   (cal >> 6) & 0x03,
            "gyro":  (cal >> 4) & 0x03,
            "accel": (cal >> 2) & 0x03,
            "mag":   (cal >> 0) & 0x03,
        }

    def is_calibrated(self) -> bool:
        """Tüm alt sistemler tam kalibreyse True döndür."""
        cal = self.calibration_status()
        return all(v == 3 for v in cal.values())

    # ── Ölçüm Fonksiyonları ───────────────────

    def acceleration(self) -> tuple:
        """
        İvmemetre verisi (m/s²).
        Dönüş: (ax, ay, az)
        """
        return self._read_vector(REG_ACC_X_LSB, ACC_SCALE)

    def euler(self) -> tuple:
        """
        Euler açıları (derece) — füzyon modu gerektirir.
        Dönüş: (heading, roll, pitch)
          - heading : 0–360° (pusula başlığı)
          - roll    : -90 – +90°
          - pitch   : -180 – +180°
        """
        return self._read_vector(REG_EUL_HEADING_LSB, EUL_SCALE)

    def magnetic(self) -> tuple:
        """
        Manyetometre verisi (µT).
        Dönüş: (mx, my, mz)
        """
        return self._read_vector(REG_MAG_X_LSB, MAG_SCALE)

    def all_data(self) -> dict:
        """
        Tüm 9 ekseni tek sözlükte döndür.
        {
            'accel':   (ax, ay, az),   # m/s²
            'euler':   (h, r, p),      # derece
            'magnetic':(mx, my, mz),   # µT
        }
        """
        return {
            "accel":    self.acceleration(),
            "euler":    self.euler(),
            "magnetic": self.magnetic(),
        }