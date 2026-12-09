"""
K-4 testi: harita (ENU) <-> PX4 (NED) dönüşümü, ROS gerekmeden. Çalıştır: python tests/test_px4_bridge.py (sonda TAMAM)

Projenin en klasik hatası x ile y'yi ya da z'nin işaretini karıştırmak. Bu test geçmeden PX4'e tek bir hedef gönderilmez.
"""
import math                                   # pi, yakınlık karşılaştırması
import os                                     # dosya yolu
import random                                 # rastgele noktalar
import sys                                    # içe aktarma yolu

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # proje kökü
from droneroute_ros import codec              # test edilen dönüşümler

GZ_RES = 2.0                                  # Gazebo hücre boyu (m)


def yakin(a, b, tol=1e-9):
    """İki demet (ya da sayı) neredeyse eşit mi?"""
    a, b = (a, b) if isinstance(a, tuple) else ((a,), (b,))
    return all(abs(p - q) < tol for p, q in zip(a, b))


# 1) Kalkış noktaları: hücre boyuna göre farklı (S-4)
assert codec.kalkis_xy() == (0.75, 6.75)                       # Python simülasyonu, 0.5 m
assert codec.kalkis_xy(GZ_RES) == (3.0, 27.0)                  # Gazebo, 2 m
print("kalkis noktasi: 0.5 m -> (0.75, 6.75), 2 m -> (3, 27)")

# 2) Elle hesaplanan noktalar
K = codec.kalkis_xy()                                          # Python simülasyonu kalkışı
assert codec.enu_to_ned(*K, 0.0, K) == (0.0, 0.0, -0.0)        # kalkış noktası PX4'te orijin
assert codec.enu_to_ned(5.75, 9.75, 10.0, K) == (3.0, 5.0, -10.0)   # 3 m kuzey, 5 m doğu, 10 m yukarı
KG = codec.kalkis_xy(GZ_RES)                                   # Gazebo kalkışı
assert codec.enu_to_ned(40.0, 28.0, 46.0, KG) == (1.0, 37.0, -46.0)  # S-4 kamerası: kalkışa göre doğu 37, kuzey 1, 46 m
assert codec.enu_to_ned(13.0, 27.0, 5.0, KG) == (0.0, 10.0, -5.0)    # tam doğuya 10 m: NED'de sadece "doğu" değişir
assert codec.enu_to_ned(3.0, 37.0, 5.0, KG) == (10.0, 0.0, -5.0)     # tam kuzeye 10 m: NED'de sadece "kuzey" değişir
print("elle kontroller: kalkis, ornek nokta, kamera, saf dogu, saf kuzey")

# 3) Gidip gelince aynı nokta (her iki ölçekte, rastgele 1000 nokta)
rng = random.Random(0)                                         # tekrar üretilebilir
for res in (codec.RESOLUTION, GZ_RES):
    k = codec.kalkis_xy(res)
    for _ in range(1000):
        p = (rng.uniform(0, 80), rng.uniform(0, 56), rng.uniform(0, 30))   # haritada bir nokta (ENU)
        assert yakin(codec.ned_to_enu(*codec.enu_to_ned(*p, k), k), p)     # ENU -> NED -> ENU
        q = (rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(-30, 0))   # PX4'te bir nokta (NED)
        assert yakin(codec.enu_to_ned(*codec.ned_to_enu(*q, k), k), q)     # NED -> ENU -> NED
print("gidip gelme: 2 olcek x 2000 nokta")

# 4) Yön açısı: ENU 0 = doğu, NED 0 = kuzey
assert yakin(codec.yaw_enu_to_ned(0.0), math.pi / 2)           # doğuya bakan: NED'de 90°
assert yakin(codec.yaw_enu_to_ned(math.pi / 2), 0.0)           # kuzeye bakan: NED'de 0°
assert yakin(codec.yaw_enu_to_ned(math.pi), -math.pi / 2)      # batıya bakan: NED'de -90°
for _ in range(1000):
    a = rng.uniform(-math.pi, math.pi)                         # rastgele açı
    b = codec.yaw_ned_to_enu(codec.yaw_enu_to_ned(a))          # gidip gel
    assert yakin(math.sin(a), math.sin(b)) and yakin(math.cos(a), math.cos(b))   # aynı yön (360° farkı sayılmaz)
print("yon acisi: dogu, kuzey, bati + 1000 gidip gelme")

# 5) Kalkış noktası zorunlu: unutulursa sessizce yanlış ölçek kullanılmasın
try:
    codec.enu_to_ned(1.0, 2.0, 3.0)                            # kalkis verilmedi
    raise AssertionError("kalkis verilmeden calisti")
except TypeError:
    pass                                                       # beklenen: hemen hata
print("kalkis verilmezse hata veriyor")
print("TAMAM")
