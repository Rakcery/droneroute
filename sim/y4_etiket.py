"""
Y-4 (Kerem -> Yağmur, S-5): Gazebo maskesini / kutusunu YOLO etiketine çeviren hesaplar. ROS'suz, Gazebo'suz.

Kullanan: sim/scripts/y4_kaydet.py. Test: python tests/test_y4_etiket.py
S-5: sınıf 0 vinc, 1 bina, 2 agac, 3 arac, 4 insan, 5 kus. Gazebo etiketi = sınıf + 1 (0 = arka plan).
Segmentasyon modeli (yolo11n-seg) için etiketler ÇOKGEN olmalı: kutu ile çokgen aynı sette olursa Ultralytics bütün
maskeleri atar. Çokgen çevirisi tools/maske_cevir.py ile aynı yöntem (kontur, sadeleştirme, delik köprüsü).
"""
import math                                   # tan, sin, cos
import os                                     # depo kökü
import sys                                    # içe aktarma yolu

import cv2                                    # kontur bulma, sadeleştirme (OpenCV ilkeleri, proje kuralına uygun)
import numpy as np                            # maske dizisi

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # depo kökü: tools/
from tools.maske_cevir import EPS_MAX_PX, SADELESTIR, geri_ciz_iou, koprule   # Yağmur'un çevirisiyle aynı ayarlar

SINIFLAR = ["vinc", "bina", "agac", "arac", "insan", "kus"]   # S-5 sırası (drone_yolo.CLASSES ile aynı)
MIN_PX = 1                                    # sadece sıfır boyutlu kutu atılır. Küçük nesne de etiketlenir: görünen ama
                                              # etiketsiz nesne modele "bu arka plan" öğretir. Küçükleri ayıklamak eğitimin işi.
HFOV_DERECE = 82.0                            # y4_kamera yatay görüş açısı (santiye.sdf ile aynı)
LISANS = ("CC BY 4.0: insan Gazebo Fuel Mingfei/actor, bisiklet Gazebo Fuel athackst/bicycle; "
          "sahne DroneRoute (proje içi)")


def kamera_pozu(bak_x, bak_y, irtifa_m, egim_derece):
    """
    Kamerayı (bak_x, bak_y) yer noktasına bakacak şekilde, güneyinden kuzeye bakarak yerleştir.
    Dönüş: (x, y, z, qw, qx, qy, qz). Gazebo kamerası kendi x ekseni boyunca bakar.
    """
    egim = math.radians(egim_derece)                     # aşağı bakış açısı (rad)
    uzak = irtifa_m / math.tan(egim)                     # bakılan noktaya yatay uzaklık (m)
    yon = math.pi / 2                                    # kuzeye bak (ENU'da 90°)
    cp, sp = math.cos(egim / 2), math.sin(egim / 2)      # eğim (pitch) yarım açısı
    cy, sy = math.cos(yon / 2), math.sin(yon / 2)        # yön (yaw) yarım açısı
    q = (cp * cy, -sp * sy, sp * cy, cp * sy)            # roll = 0 için kuaterniyon (w, x, y, z)
    return (bak_x, bak_y - uzak, irtifa_m, *q)


def yolo_satiri(etiket, x0, y0, x1, y1, gen, yuk):
    """
    Gazebo kutusu (piksel, sol üst - sağ alt) -> S-5 YOLO satırı "sinif xc yc w h" (0-1). Uygun değilse None.
    """
    sinif = etiket - 1                                   # S-5: etiket = sınıf + 1
    if not 0 <= sinif < len(SINIFLAR):                   # arka plan (0) ya da bilinmeyen etiket
        return None
    x0, x1 = max(0, min(x0, x1)), min(gen, max(x0, x1))  # görüntünün içine kırp, sırayı düzelt
    y0, y1 = max(0, min(y0, y1)), min(yuk, max(y0, y1))
    if x1 - x0 < MIN_PX or y1 - y0 < MIN_PX:            # çok küçük: etiketleme
        return None
    xc, yc = (x0 + x1) / 2 / gen, (y0 + y1) / 2 / yuk    # merkez, 0-1
    w, h = (x1 - x0) / gen, (y1 - y0) / yuk              # boyut, 0-1
    return f"{sinif} {xc:.6f} {yc:.6f} {w:.6f} {h:.6f}"


def _sadelestir(k):
    """Konturu çokgene sadeleştir: maske_cevir ile aynı ayar (çevrenin %0.2'si, en fazla 3 piksel)."""
    eps = min(SADELESTIR * cv2.arcLength(k, True), EPS_MAX_PX)
    return cv2.approxPolyDP(k, eps, True).reshape(-1, 2)


def _parcalar(m):
    """Bir maskenin kopuk parçaları: her biri (dış çizgi + köprülenmiş delikler) çokgeni ve alanı."""
    konturlar, hiy = cv2.findContours(m, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)   # dış çizgiler + delikler
    if hiy is None:
        return []
    hiy, out = hiy[0], []
    for i, k in enumerate(konturlar):
        if hiy[i][3] != -1:                                         # delik: ebeveyniyle birlikte işlenir
            continue
        dis = _sadelestir(k)
        if len(dis) < 3 or cv2.contourArea(dis.astype(np.int32)) < 1:   # ince leke: çokgen olmaz
            x, y, w, h = cv2.boundingRect(k)
            dis = np.array([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], float)   # çevreleyen dikdörtgen
        delikler, c = [], hiy[i][2]                                 # ilk delik, sonra kardeşleri
        while c != -1:
            d = _sadelestir(konturlar[c])
            if len(d) >= 3 and cv2.contourArea(konturlar[c]) >= 1:
                delikler.append(d)
            c = hiy[c][0]
        poli = koprule(dis, delikler) if delikler else dis.astype(float)   # deliği köprüyle bağla (maske_cevir)
        out.append((poli, cv2.contourArea(k)))
    return out


def maske_satirlari(etiket, ornek=None):
    """
    Gazebo maskesi -> YOLO segmentasyon satırları "sinif x1 y1 x2 y2 ...". etiket: H x W, piksel = sınıf + 1.
    ornek (panoptic): H x W nesne numarası. Verilirse her (sınıf, nesne) TEK çokgen olur: bisiklet gibi ince
    nesnenin kopuk parçaları (tekerlek, kadro) köprüyle birleştirilir; yoksa her parça ayrı "nesne" sanılırdı.
    ornek yoksa (semantic) her kopuk parça ayrı çokgendir.
    maske_cevir'den fark: küçük leke eşiği yok (Gazebo'da gürültü yok, görünen her nesne etiketlenir).
    """
    H, W = etiket.shape[:2]
    if ornek is None:
        ornek = np.zeros_like(etiket, np.int32)
    satirlar = []
    for no in range(1, len(SINIFLAR) + 1):                         # Gazebo etiketi 1..6 = sınıf 0..5
        sinifta = etiket == no
        if not sinifta.any():
            continue
        for nesne in np.unique(ornek[sinifta]):                     # bu sınıftaki her nesne
            m = (sinifta & (ornek == nesne)).astype(np.uint8) * 255
            parcalar = sorted(_parcalar(m), key=lambda p: -p[1])    # büyükten küçüğe
            if not parcalar:
                continue
            if nesne == 0 and ornek.max() == 0:                     # semantic: her parça ayrı
                gruplar = [[p] for p in parcalar]
            else:                                                   # panoptic: bir nesne = bir çokgen
                gruplar = [parcalar]
            for grup in gruplar:
                poli = koprule(grup[0][0], [p[0] for p in grup[1:]]) if len(grup) > 1 else grup[0][0]
                noktalar = np.clip(np.asarray(poli, float) / [W, H], 0, 1)   # piksel -> 0-1
                satirlar.append(f"{no - 1} " + " ".join(f"{x:.5f} {y:.5f}" for x, y in noktalar))
    return satirlar


def maske_iou(etiket, satirlar):
    """Çeviriyi ölç: çokgenleri geri çiz, maskeyle karşılaştır. Sınıf başına IoU (maske_cevir.geri_ciz_iou)."""
    renk_sinif = {(no, no, no): no - 1 for no in range(1, len(SINIFLAR) + 1)}   # tek kanal -> "renk"
    return geri_ciz_iou(np.dstack([etiket] * 3), satirlar, renk_sinif)


def meta(irtifa_m, egim_derece):
    """S-5 meta.json içeriği (beş alan)."""
    return dict(kaynak="gazebo",                                     # kaynak = veri/ altındaki klasör adı (veri/README.md)
                irtifa_m=float(irtifa_m), egim_derece=float(egim_derece),
                hfov_derece=HFOV_DERECE, lisans=LISANS)


# Sabit engellerin taban dikdörtgenleri (x, y merkez; doğu-batı ve kuzey-güney boyu, m). sim/README.md tablosuyla aynı.
ENGELLER = [(15, 8, 8, 6), (45, -15, 12, 8), (28, -10, 4, 4), (30, 5, 2, 2)]   # bina, depo, ağaç, vinç kulesi
INSAN_YOLU = (12.5, -20, 16, 2)               # insan_1 x 5..20 arasında y = -20'de yürür: araç buraya konmaz (içinden geçerdi)
VINC_MERKEZ, VINC_KOL_YARI, VINC_KOL_Z = (30.0, 5.0), 10.0, 24.5                 # kol kuleden 10 m ileride, 24.5 m'de


def gorus_alani(bak_x, bak_y, irtifa_m, egim_derece, oran=0.7):
    """Bakılan noktanın çevresinde, görüntüde rahatça görünen yer dikdörtgeni: (xmin, xmax, ymin, ymax)."""
    egik = irtifa_m / math.sin(math.radians(egim_derece))         # kameradan bakılan noktaya uzaklık (m)
    yari_gen = egik * math.tan(math.radians(HFOV_DERECE / 2)) * oran   # yatayda kenarlara pay bırak
    yari_der = egik * 0.35 * oran                                  # ileri-geri: eğik bakışta daha dar
    return bak_x - yari_gen, bak_x + yari_gen, bak_y - yari_der, bak_y + yari_der


def ortusur(x, y, yaricap, engeller, pay):
    """(x, y) merkezli, yarıçapı kadar kare, engellerden birine (pay kadar şişmiş) değiyor mu?"""
    return any(abs(x - ex) < ew / 2 + yaricap + pay and abs(y - ey) < ed / 2 + yaricap + pay
               for ex, ey, ew, ed in engeller)


def rastgele_yer(rng, alan, yaricap, engeller, pay=1.0, deneme=100):
    """Alan içinde engellere değmeyen rastgele (x, y, yön). Bulamazsa None (o kare o nesnesiz)."""
    xmin, xmax, ymin, ymax = alan
    for _ in range(deneme):
        x, y = rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)
        if not ortusur(x, y, yaricap, engeller, pay):
            return x, y, rng.uniform(-math.pi, math.pi)
    return None


def vinc_kolu(aci):
    """Vinç kolunun merkezi ve yönü: kulenin etrafında aci (rad) kadar dönmüş. (x, y, z, yön)."""
    cx, cy = VINC_MERKEZ
    return cx + VINC_KOL_YARI * math.cos(aci), cy + VINC_KOL_YARI * math.sin(aci), VINC_KOL_Z, aci


def sahne_adi(irtifa_m, egim_derece, onek="santiye"):
    """Bir (bakış yeri, irtifa, eğim) = bir sahne klasörü: santiye_15m_45d, yol_25m_30d."""
    return f"{onek}_{round(irtifa_m)}m_{round(egim_derece)}d"
