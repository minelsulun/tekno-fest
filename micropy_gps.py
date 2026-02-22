# micropy_gps.py - GÜNCELLENMİŞ VE DÜZELTİLMİŞ VERSİYON
# Ondalık dereceye çevirme ve veri işleme hataları giderildi.

class MicropyGPS:
    def __init__(self):
        # DEĞİŞTİRİLDİ: Enlem/boylam artık doğrudan ondalık derece olarak saklanacak
        self.latitude = 0.0
        self.longitude = 0.0
        self.altitude = 0.0
        self.timestamp = (0, 0, 0)
        self.fix = 0 # 0=no fix, 1=GPS fix, 2=DGPS fix
        self.satellites_in_use = 0
        self.hdop = 0.0
        self.speed_knots = 0.0 # Hız knot cinsinden
        
        # Dahili değişkenler
        self._sentence = ''
        self._is_checksum_term = False
        self._terms = []

    def update(self, char):
        if char == '$':
            self._sentence = ''
            self._is_checksum_term = False
            self._terms = []
            return False
        elif char == ',':
            self._terms.append(self._sentence)
            self._sentence = ''
            return False
        elif char == '*':
            self._terms.append(self._sentence)
            self._sentence = ''
            self._is_checksum_term = True
            return False
        elif char == '\r' or char == '\n':
            if self._is_checksum_term:
                try:
                    self._parse_sentence()
                except Exception:
                    pass # Hatalı cümleleri yoksay
            return True
        else:
            self._sentence += char
            return False

    def _parse_sentence(self):
        if not self._terms or len(self._terms) < 1:
            return
        sentence_type = self._terms[0]
        if sentence_type.endswith('GGA'):
            self._parse_gpgga()
        elif sentence_type.endswith('RMC'):
            self._parse_gprmc()

    def _parse_degs(self, term, direction_term):
        # DDMM.MMMM formatını ondalık dereceye çevirir
        if not term:
            return 0.0
        
        raw_val = float(term)
        degrees = int(raw_val / 100)
        minutes = raw_val % 100
        decimal = degrees + (minutes / 60.0)
        
        # Yön kontrolü - S ve W için negatif, N ve E için pozitif
        if direction_term in ['S', 'W']:
            decimal *= -1
            
        return decimal

    def _parse_gpgga(self):
        if len(self._terms) < 10: return
        
        self.fix = int(self._terms[6]) if self._terms[6] else 0
        if self.fix > 0:
            self.latitude = self._parse_degs(self._terms[2], self._terms[3])
            self.longitude = self._parse_degs(self._terms[4], self._terms[5])
            self.satellites_in_use = int(self._terms[7]) if self._terms[7] else 0
            self.hdop = float(self._terms[8]) if self._terms[8] else 0.0
            self.altitude = float(self._terms[9]) if self._terms[9] else 0.0

    def _parse_gprmc(self):
        if len(self._terms) < 8 or self._terms[2] != 'A':
            self.fix = 0
            return
            
        self.fix = 1
        self.latitude = self._parse_degs(self._terms[3], self._terms[4])
        self.longitude = self._parse_degs(self._terms[5], self._terms[6])
        self.speed_knots = float(self._terms[7]) if self._terms[7] else 0.0

    # YENİ: Kolay erişim için "property"ler
    @property
    def is_fixed(self):
        return self.fix > 0

    @property
    def speed_kmh(self):
        return self.speed_knots * 1.852

