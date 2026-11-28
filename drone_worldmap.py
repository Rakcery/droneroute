"""drone_worldmap.py: hafızalı harita (E-5). ROS'suz, saf Python. Tasarım: docs/E-5_hafizali_harita.md"""
import numpy as np                            # sayı tabloları

from drone_dstar_lite import COLS, ROWS       # ızgara boyu: 40 sütun, 28 satır

IZ_OMRU = 2.5                                 # görünmeyen hareketli engelin izi kaç saniye sonra silinir (s) — ekip kararı
KARE_HIZI = 20                                # saniyede kaç kare gelir (Hz); 2,5 s x 20 Hz = 50 kare


class WorldMap:
    """Her hücre için: dolu mu, boyu, hareketli mi, en son ne zaman görüldü."""

    def __init__(self):
        self.dolu = np.zeros((ROWS, COLS), bool)        # en son görüldüğünde engel var mıydı
        self.boy = np.zeros((ROWS, COLS))               # en son görülen engel boyu (m)
        self.hareketli = np.zeros((ROWS, COLS), bool)   # o engel hareketli miydi (kamyon, vinç kolu)
        self.son = np.full((ROWS, COLS), -1)            # en son görüldüğü kare; -1 = hiç görülmedi
        self.kare = 0                                   # şu anki kare numarası

    def update(self, raw, height, gorunen, hareketli=None):
        """Her kare: algı (S-1 raw, height) + kameranın gördüğü hücreler + hareketli engeller -> hafızayı güncelle."""
        self.kare += 1                                  # yeni kare
        if hareketli is None:                           # hareketli bilgisi verilmediyse
            hareketli = np.zeros((ROWS, COLS), bool)    # hiçbiri hareketli değil say
        g = gorunen                                     # kısaltma: kameranın bu karede gördüğü hücreler
        self.dolu[g] = raw[g]                           # kural 1: görülen hücre algıyla güncellenir
        self.boy[g] = np.where(raw, height, 0.0)[g]     # boş hücrenin boyu 0
        self.hareketli[g] = (raw & hareketli)[g]        # sadece dolu hücre hareketli olabilir
        self.son[g] = self.kare                         # en son şimdi görüldü
        # kural 2: görülmeyen duran engel -> hiçbir şey yapma, tablo hatırlıyor
        eski = ~g & self.hareketli & ((self.kare - self.son) / KARE_HIZI >= IZ_OMRU)   # kural 3: görünmeyen, hareketli, 2,5 s'dir
        self.dolu[eski] = False                         # izi sil
        self.boy[eski] = 0.0                            # boyu sil
        self.hareketli[eski] = False                    # artık hareketli bir şey yok
        self.son[eski] = -1                             # "bilinmiyor": kamyon gitmiş olabilir ama emin değiliz    

    def harita(self):
        """Planlayıcıya: (raw, height, bilinmeyen). raw/height S-1 biçiminde; bilinmeyen = hiç görülmemiş hücreler."""
        return self.dolu.copy(), self.boy.copy(), self.son == -1   # kopya ver: dışarıda değişirse hafıza bozulmasın