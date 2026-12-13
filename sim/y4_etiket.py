"""
Y-4 (Kerem -> Yağmur, S-5): Gazebo kutularını YOLO etiketine çeviren hesaplar. ROS'suz, Gazebo'suz, saf Python.

Kullanan: sim/scripts/y4_kaydet.py. Test: python tests/test_y4_etiket.py
S-5: sınıf 0 vinc, 1 bina, 2 agac, 3 arac, 4 insan, 5 kus. Gazebo etiketi = sınıf + 1 (0 = arka plan).
"""
import math                                   # tan, sin, cos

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
