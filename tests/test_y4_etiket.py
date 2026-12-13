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
assert Y.yolo_satiri(5, 100, 100, 100, 140, G, H) is None             # sıfır genişlik: kutu yok
assert Y.yolo_satiri(5, 100, 100, 102, 140, G, H) is not None         # 2 piksel ince insan: etiketlenir (yandan görünen)
for satir in (Y.yolo_satiri(e, 0, 0, G, H, G, H) for e in range(1, 7)):   # tüm görüntü
    assert all(0 <= float(v) <= 1 for v in satir.split()[1:])        # hepsi 0-1
print("kenarlar: tasma kirpiliyor, ters kose, sifir boyut atiliyor, ince insan etiketleniyor, 0-1 araligi")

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
assert m["kaynak"] == "gazebo"                                        # veri/gazebo/ klasörüyle aynı (veri/README.md)
assert Y.sahne_adi(15, 45) == "santiye_15m_45d"
print("meta.json: S-5 bes alan, sahne adi")

# 7) Rastgele yerleşim: alanın içinde, engellere ve birbirine değmeden
import random                                 # tekrar üretilebilir rastgelelik
rng = random.Random(0)
for irtifa, egim in ((15, 30), (25, 45), (40, 60)):
    alan = Y.gorus_alani(12, -20, irtifa, egim)
    assert alan[0] < 12 < alan[1] and alan[2] < -20 < alan[3]          # bakılan nokta alanın içinde
    for _ in range(300):
        dolu = list(Y.ENGELLER) + [Y.INSAN_YOLU]
        for yaricap in (4.0, 1.0):                                       # kamyon, bisiklet
            yer = Y.rastgele_yer(rng, alan, yaricap, dolu)
            if yer is None:
                continue
            x, y, yon = yer
            assert alan[0] <= x <= alan[1] and alan[2] <= y <= alan[3]
            assert not Y.ortusur(x, y, yaricap, dolu, 1.0)              # binaya / öbür nesneye değmiyor
            assert not Y.ortusur(x, y, yaricap, [Y.INSAN_YOLU], 0.0)    # insanın yürüdüğü şeride konmuyor
            dolu.append((x, y, 2 * yaricap, 2 * yaricap))               # sonraki nesne buna da değmesin
assert Y.rastgele_yer(rng, (15, 15.1, 8, 8.1), 1.0, Y.ENGELLER) is None   # binanın içinde yer yok
x, y, z, yon = Y.vinc_kolu(0.0)
assert (x, y, z, yon) == (40.0, 5.0, 24.5, 0.0)                         # santiye.sdf'teki ilk durum
assert math.isclose(math.dist((x, y), Y.VINC_MERKEZ), 10.0)
print("rastgele yerlesim: alan icinde, engele ve birbirine degmiyor; vinc kolu kule cevresinde")

# 8) Maske -> çokgen (segmentasyon, yolo11n-seg). 1280 x 896, piksel = Gazebo etiketi
import numpy as np                            # sahte maske
import cv2                                    # sahte maskeye şekil çizmek
M = np.zeros((896, 1280), np.uint8)                                    # 0 = arka plan
cv2.rectangle(M, (100, 100), (400, 300), 2, -1)                        # bina (etiket 2)
cv2.rectangle(M, (200, 160), (260, 220), 3, -1)                        # binanın içinde avlu ağacı (etiket 3): bina delikli
cv2.circle(M, (800, 500), 60, 3, -1)                                   # ağaç (etiket 3)
M[600:640, 1000] = 4                                                   # 1 piksel genişliğinde araç (etiket 4): ince leke
M[700:703, 300:302] = 5                                                # 2 x 3 piksel insan (etiket 5)
M[50:80, 50:80] = 255                                                  # tanımsız değer: atılır
S = Y.maske_satirlari(M)
siniflar = sorted(int(s.split()[0]) for s in S)
assert siniflar == [1, 2, 2, 3, 4], siniflar                           # bina, avlu ağacı, ağaç, araç, insan (255 yok)
for s in S:
    p = s.split()[1:]
    assert len(p) % 2 == 0 and len(p) >= 6 and all(0 <= float(v) <= 1 for v in p)   # çokgen, 0-1
iou = Y.maske_iou(M, S)
assert iou[1] > 0.97 and iou[2] > 0.95, iou                            # bina (delikli) ve ağaç maskeye oturuyor
cizim = np.zeros(M.shape, np.uint8)                                    # delik gerçekten boş mu?
bina = next(s for s in S if s.startswith("1 "))
cv2.fillPoly(cizim, [(np.array(bina.split()[1:], float).reshape(-1, 2) * [1280, 896]).round().astype(np.int32)], 1)
assert cizim[190, 230] == 0 and cizim[120, 120] == 1                   # avlu boş, binanın kendisi dolu
assert all(s.split()[0] in "01234" for s in S)                         # hiçbiri kutu değil, hepsi çokgen satırı
print(f"maske -> cokgen: delikli bina, agac, 1 px arac, 2x3 px insan; IoU bina {iou[1]:.3f} agac {iou[2]:.3f}")

# 9) Panoptic: aynı nesnenin kopuk parçaları TEK çokgen, farklı nesneler ayrı
E = np.zeros((896, 1280), np.uint8)                                    # sınıf + 1
O = np.zeros((896, 1280), np.int32)                                    # nesne numarası
for merkez in ((300, 400), (400, 400)):                                # bisiklet: iki tekerlek (birbirine değmiyor)...
    cv2.circle(E, merkez, 25, 4, 3)
    cv2.circle(O, merkez, 25, 1, 3)
cv2.line(E, (335, 370), (365, 370), 4, 3)                              # ...ve ikisine de değmeyen kadro: 3 kopuk parça
cv2.line(O, (335, 370), (365, 370), 1, 3)
cv2.rectangle(E, (700, 300), (800, 340), 4, -1)                        # kamyon: aynı sınıf, başka nesne
cv2.rectangle(O, (700, 300), (800, 340), 2, -1)
cv2.rectangle(E, (100, 100), (200, 160), 2, -1)                        # bina 1
cv2.rectangle(O, (100, 100), (200, 160), 1, -1)
cv2.rectangle(E, (900, 100), (1000, 160), 2, -1)                       # bina 2 (depo)
cv2.rectangle(O, (900, 100), (1000, 160), 2, -1)
assert len(Y._parcalar(((E == 4) & (O == 1)).astype(np.uint8) * 255)) > 1   # bisiklet gerçekten parçalı
S = Y.maske_satirlari(E, O)
assert sorted(int(s.split()[0]) for s in S) == [1, 1, 3, 3], S        # 2 bina, 2 araç (bisiklet tek parça)
iou = Y.maske_iou(E, S)
assert iou[3] > 0.9 and iou[1] > 0.99, iou                             # parçalar köprüyle birleşince de maskeye oturuyor
assert len(Y.maske_satirlari(E)) > len(S)                              # semantic (nesnesiz) hâli parçalı kalırdı
print(f"panoptic: parcali bisiklet tek cokgen, kamyon ayri, iki bina ayri; IoU arac {iou[3]:.3f}")
print("TAMAM")
