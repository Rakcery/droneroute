"""Y-4 testi: Gazebo kutusu -> YOLO satırı, kamera yeri, meta.json. Çalıştır: python tests/test_y4_etiket.py (sonda TAMAM)"""
import math                                   # yakınlık
import os                                     # dosya yolu
import sys                                    # içe aktarma yolu

KOK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")   # proje kökü
sys.path.insert(0, os.path.join(KOK, "sim"))                           # sim/y4_etiket.py
sys.path.insert(0, KOK)                                                 # drone_yolo.py
import y4_etiket as Y                         # test edilen hesaplar

# 1) S-5 sınıf sırası drone_yolo ile aynı mı
try:
    from drone_yolo import CLASSES            # ultralytics yoksa bu import yine de çalışmalı
    assert list(CLASSES) == Y.SINIFLAR, (CLASSES, Y.SINIFLAR)
    print("sinif sirasi drone_yolo.CLASSES ile ayni")
except ImportError:
    print("drone_yolo yuklenemedi, sinif sirasi atlandi")

# 2) Etiket -> sınıf (sınıf = etiket - 1), 880 x 616 görüntü
G, H = 880, 616
assert Y.yolo_satiri(5, 568, 269, 590, 309, G, H).startswith("4 ")    # insan: Gazebo 5 -> sınıf 4
assert Y.yolo_satiri(1, 657, 0, 719, 82, G, H).startswith("0 ")       # vinç: 1 -> 0
assert Y.yolo_satiri(0, 10, 10, 50, 50, G, H) is None                 # 0 = arka plan
assert Y.yolo_satiri(7, 10, 10, 50, 50, G, H) is None                 # bilinmeyen etiket
print("etiket -> sinif: insan 5->4, vinc 1->0, arka plan ve bilinmeyen atlaniyor")

# 3) Sayılar: merkez ve boyut 0-1
s, xc, yc, w, h = Y.yolo_satiri(3, 0, 0, 440, 308, G, H).split()     # görüntünün sol üst çeyreği
assert s == "2" and math.isclose(float(xc), 0.25) and math.isclose(float(yc), 0.25)   # etiket 3 = ağaç = sınıf 2
assert math.isclose(float(w), 0.5) and math.isclose(float(h), 0.5)
print("sol ust ceyrek: merkez (0.25, 0.25), boyut (0.5, 0.5)")

# 4) Kenar durumları
_, xc, yc, w, h = Y.yolo_satiri(2, -50, -20, 100, 77, G, H).split()   # görüntü dışına taşan kutu
assert float(xc) - float(w) / 2 >= 0 and float(yc) - float(h) / 2 >= 0   # kırpıldı
assert Y.yolo_satiri(2, 100, 77, 50, 10, G, H) == Y.yolo_satiri(2, 50, 10, 100, 77, G, H)   # köşe sırası ters
assert Y.yolo_satiri(5, 100, 100, 101, 140, G, H) is None             # 1 piksel genişlik: kırıntı
for satir in (Y.yolo_satiri(e, 0, 0, G, H, G, H) for e in range(1, 7)):   # tüm görüntü
    assert all(0 <= float(v) <= 1 for v in satir.split()[1:])        # hepsi 0-1
print("kenarlar: tasma kirpiliyor, ters kose, kirinti, 0-1 araligi")

# 5) Kamera yeri: 15 m, 45° -> 15 m güneyde; 40 m, 45° -> 40 m güneyde; 30° daha uzak
x, y, z, *q = Y.kamera_pozu(12, -20, 15, 45)
assert (x, z) == (12, 15) and math.isclose(y, -35)                    # santiye.sdf'teki y4_kamera ile aynı
assert math.isclose(Y.kamera_pozu(12, -20, 40, 45)[1], -60)          # 40 m, 45°: 40 m güney
assert math.isclose(Y.kamera_pozu(12, -20, 15, 30)[1], -20 - 15 * math.sqrt(3))   # 30°: tan30 = 1/kök3
assert math.isclose(sum(c * c for c in q), 1.0)                       # birim kuaterniyon
w_, qx, qy, qz = Y.kamera_pozu(0, 0, 10, 90)[3:]                      # tam aşağı + kuzey
assert math.isclose(w_, 0.5) and math.isclose(qx, -0.5) and math.isclose(qy, 0.5) and math.isclose(qz, 0.5)
print("kamera yeri: 15 m/45 -> 15 m guney, 40 m/45 -> 40 m guney, 30 derece, birim kuaterniyon")

# 6) meta.json ve sahne adı
m = Y.meta(25, 30)
assert set(m) == {"kaynak", "irtifa_m", "egim_derece", "hfov_derece", "lisans"}   # S-5'teki beş alan
assert m["irtifa_m"] == 25.0 and m["hfov_derece"] == 82.0 and "CC BY 4.0" in m["lisans"]
assert Y.sahne_adi(15, 45) == "santiye_15m_45d"
print("meta.json: S-5 bes alan, sahne adi")
print("TAMAM")
