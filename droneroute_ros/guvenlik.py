"""
K-4 güvenlik bekçisi (S-4), ROS'suz. Kamera ya da rota gelmezse drone'u güvenli duruma alır.

  NORMAL  : kamera ve rota taze, rota boş değil
  BEKLE   : biri 1 s'dir gelmiyor ya da rota boş -> havada dur
  EVE_DON : BEKLE 10 s sürdü -> kalkış yerine dön. Bir kez olunca kendiliğinden geri dönmez (tasarım kararı).
Zamanı bekçi kendisi okumaz, her çağrıda t (saniye) verilir: testte zaman elle ilerletilir, node Gazebo saatini verir.
"""
import math                                   # inf: "hiç gelmedi"

KAMERA_SINIR_S = 1.0                          # kamera bu kadar süre gelmezse BEKLE (s)
ROTA_SINIR_S = 1.0                            # rota bu kadar süre gelmezse BEKLE (s)
EVE_DON_S = 10.0                              # BEKLE bu kadar sürerse EVE_DON (s)


class Bekci:
    def __init__(self):
        self.son_kamera = -math.inf           # kamera en son ne zaman geldi: hiç = sonsuz eski
        self.son_rota = -math.inf             # rota en son ne zaman geldi
        self.rota_bos = True                  # son gelen rota boş muydu (hiç gelmediyse boş say)
        self.bekle_basi = None                # BEKLE'ye girdiğimiz an; NORMAL'de None
        self.eve_don = False                  # bir kez EVE_DON olunca hep öyle kalır

    def kamera_geldi(self, t):
        self.son_kamera = t                   # kameradan bir kare geldi

    def rota_geldi(self, t, bos):
        self.son_rota = t                     # planlayıcıdan bir rota geldi
        self.rota_bos = bos                   # boş mu (gidilecek yol yok)

    def durum(self, t):
        if self.eve_don:                      # eve dönüş başladıysa
            return "EVE_DON"                  # geri alınmaz
        kamera_taze = t - self.son_kamera < KAMERA_SINIR_S                    # kamera 1 s'den kısa süre önce mi geldi?
        rota_taze = t - self.son_rota < ROTA_SINIR_S          # rota 1 s'den kısa süre önce mi geldi?
        if kamera_taze and rota_taze and not self.rota_bos:   # her şey yolunda
            self.bekle_basi = None            # bekleme sayacını sıfırla
            return "NORMAL"
        if self.bekle_basi is None:           # BEKLE'ye yeni girdik
            self.bekle_basi = t               # başlangıç anını hatırla
        if t - self.bekle_basi >= EVE_DON_S:                              # 10 s'dir mi bekliyoruz?
            self.eve_don = True               # eve dön, bundan sonra hep EVE_DON
            return "EVE_DON"
        return "BEKLE"