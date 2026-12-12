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

# 5b) İleri besleme hızı (K-4, S-3 v1.3): target()'ın v'si PX4'e hız olarak gider
assert yakin(codec.hiz_enu((0, 0, 5), (3, 4, 5), 2.0), (1.2, 1.6, 0.0))   # 3-4-5 üçgeni: yön (0.6, 0.8), boy 2
assert codec.hiz_enu((1, 1, 5), (1, 1, 5), 2.0) == (0.0, 0.0, 0.0)       # hedefin üstünde: dur
assert codec.hiz_enu((0, 0, 5), (3, 4, 5), 0.0) == (0.0, 0.0, 0.0)       # hız 0: dur
v = codec.hiz_enu((0, 0, 5), (10, 0, 5), 2.5)                           # tam doğuya 2.5 m/s
assert yakin(codec.enu_to_ned(*v, (0.0, 0.0)), (0.0, 2.5, -0.0))        # NED'de sadece "doğu" (hız bir yön, kalkış çıkmaz)
for _ in range(1000):
    a = tuple(rng.uniform(-50, 50) for _ in range(3))
    b = tuple(rng.uniform(-50, 50) for _ in range(3))
    h = rng.uniform(0.1, 3.0)
    assert abs(math.sqrt(sum(c * c for c in codec.hiz_enu(a, b, h))) - h) < 1e-9   # boyu hep verilen hız
print("ileri besleme hizi: yon, boy, dur, NED donusumu + 1000 rastgele")

# 6) Güvenlik bekçisi (S-4). Zaman elle ilerletilir; node 20 Hz'de sorar gibi her 0.05 s'de bir durum() çağrılır.
from droneroute_ros.guvenlik import Bekci     # test edilen sınıf

HZ = 20                                       # px4_bridge döngüsü (S-3)


def kos(b, bas, son, kamera=True, rota=True, bos=False):
    """[bas, son] aralığında 20 Hz'de ilerle; istenen haberleri ver. Son durum ve her adımın (t, durum) listesi."""
    izler = []                                # (t, durum)
    for i in range(round(bas * HZ), round(son * HZ) + 1):
        t = i / HZ                            # kayan nokta birikmesin diye tam sayıdan
        if kamera:
            b.kamera_geldi(t)                 # kamera karesi geldi
        if rota:
            b.rota_geldi(t, bos)              # rota geldi
        izler.append((t, b.durum(t)))         # bekçiye sor
    return izler


def ilk(izler, durum):
    """Bu duruma ilk geçilen an."""
    return next(t for t, d in izler if d == durum)


b = Bekci()                                   # senaryo 1
assert b.durum(0.0) == "BEKLE"                # hiçbir şey gelmedi: bilinmiyor = güvenli taraf

b = Bekci()                                   # senaryo 2
kos(b, 0.0, 0.0)                              # t = 0'da kamera ve rota geldi
assert b.durum(0.5) == "NORMAL"               # 0.5 s sonra hâlâ taze

b = Bekci()                                   # senaryo 3-4-6: kamera t = 0'dan sonra kesiliyor, rota hep geliyor
kos(b, 0.0, 0.0)                              # t = 0: ikisi de geldi
iz = kos(b, 0.05, 11.5, kamera=False)         # kamera yok, rota var
assert ilk(iz, "BEKLE") == 1.0                # tam 1.0 s'de BEKLE (sınır güvenli tarafta)
assert all(d == "NORMAL" for t, d in iz if t < 1.0)   # ondan önce NORMAL
assert ilk(iz, "EVE_DON") == 11.0             # BEKLE 1.0'da başladı, tam 10 s sonra EVE_DON
assert iz[-1] == (11.5, "EVE_DON")            # senaryo 4
kos(b, 11.55, 12.0)                           # senaryo 6: ikisi de geri geldi
assert b.durum(12.0) == "EVE_DON"             # eve dönüş geri alınmaz

b = Bekci()                                   # senaryo 5
kos(b, 0.0, 0.1, bos=True)                    # kamera ve rota geliyor ama rota boş
assert b.durum(0.1) == "BEKLE"                # gidilecek yol yok: havada dur

b = Bekci()                                   # BEKLE'den çıkınca sayaç sıfırlanmalı
kos(b, 0.0, 0.0)
kos(b, 0.05, 3.0, kamera=False)               # 1.0'da BEKLE
assert b.durum(3.0) == "BEKLE"
iz = kos(b, 3.05, 3.05)                       # kamera geri geldi
assert iz[-1][1] == "NORMAL"                  # NORMAL'e dönüldü
iz = kos(b, 3.10, 20.0, kamera=False)         # kamera tekrar kesildi (son kare 3.05)
assert ilk(iz, "BEKLE") == 4.05               # 1 s sonra BEKLE
assert ilk(iz, "EVE_DON") == 14.05            # sayaç sıfırlandığı için 4.05 + 10, eski 1.0'dan değil
print("guvenlik: hic veri yok, normal, kamera kesik, 10 s, bos rota, geri donus yok, sayac sifirlama")
print("TAMAM")
