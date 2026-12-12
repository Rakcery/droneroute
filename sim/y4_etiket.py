"""
Y-4 (Kerem -> Yağmur, S-5): Gazebo kutularını YOLO etiketine çeviren hesaplar. ROS'suz, Gazebo'suz, saf Python.

Kullanan: sim/scripts/y4_kaydet.py. Test: python tests/test_y4_etiket.py
S-5: sınıf 0 vinc, 1 bina, 2 agac, 3 arac, 4 insan, 5 kus. Gazebo etiketi = sınıf + 1 (0 = arka plan).
"""
import math                                   # tan, sin, cos

SINIFLAR = ["vinc", "bina", "agac", "arac", "insan", "kus"]   # S-5 sırası (drone_yolo.CLASSES ile aynı)
MIN_PX = 3                                    # bundan küçük kutu (piksel) etiket sayılmaz: tek pikselli kırıntı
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
    return dict(kaynak="gazebo_santiye", irtifa_m=float(irtifa_m), egim_derece=float(egim_derece),
                hfov_derece=HFOV_DERECE, lisans=LISANS)


def sahne_adi(irtifa_m, egim_derece, onek="santiye"):
    """Bir (bakış yeri, irtifa, eğim) = bir sahne klasörü: santiye_15m_45d, yol_25m_30d."""
    return f"{onek}_{round(irtifa_m)}m_{round(egim_derece)}d"
