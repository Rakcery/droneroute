"""E-6 testi: SIPP zamanlı planlama. Çalıştır: python tests/test_sipp.py (sonda TAMAM yazmalı)"""
import heapq                                  # D* Lite yaklaşımı için öncelik kuyruğu
import os                                     # dosya yolları
import random                                 # rastgele dünyalar
import sys                                    # içe aktarma yolu
import time                                   # süre ölçümü

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # proje kökü
from drone_sipp import INF, YONLER, guvenli_araliklar, sipp   # test edilenler
from sahte_veri import sonuc_yaz              # S-6 ölçüm yazıcısı

SATIR, SUTUN, KARE = 8, 10, 30                # küçük ızgara: 8 x 10 hücre, 30 karelik gelecek
DUNYA = 500                                   # rastgele dünya sayısı
UFUK = 3                                      # D* Lite yaklaşımı: kaç kare sonrasına kadar gelecek engel duvar sayılır (H_HARD gibi)


def dolu(k, t, x, y):
    """t. karede (x, y) dolu mu? Son kareden sonra dünya son kare gibi kalır."""
    return k[min(t, len(k) - 1)][y][x]


def dunya(rng):
    """Duvarlar + sabit hızla kayan 1-4 hareketli engel (1 hücre/kare, 1-3 hücre boyunda)."""
    duvar = [[rng.random() < 0.15 for _ in range(SUTUN)] for _ in range(SATIR)]   # %15 duvar
    engeller = []                             # (eksen, sabit koordinat, başlangıç, yön, boy)
    for _ in range(rng.randint(1, 4)):
        if rng.random() < 0.5:                # yatay giden (bir satırda)
            engeller.append(("x", rng.randrange(SATIR), rng.randrange(SUTUN), rng.choice((1, -1)), rng.randint(1, 3)))
        else:                                 # dikey giden (bir sütunda)
            engeller.append(("y", rng.randrange(SUTUN), rng.randrange(SATIR), rng.choice((1, -1)), rng.randint(1, 3)))
    k = []                                    # kareler
    for t in range(KARE):
        g = [r[:] for r in duvar]             # duvarlar her karede aynı
        for eksen, sabit, p0, yon, boy in engeller:
            for b in range(boy):              # engelin her hücresi
                q = p0 + yon * t - yon * b    # t. karedeki yeri
                if eksen == "x" and 0 <= q < SUTUN:
                    g[sabit][q] = True
                if eksen == "y" and 0 <= q < SATIR:
                    g[q][sabit] = True
        k.append(g)
    return k


def kaba_kuvvet(k, bas, hedef, tmax=200):
    """SIPP'ten BAĞIMSIZ: her kareyi tek tek dener (zaman-genişletilmiş arama). -> en erken varış ya da None."""
    if dolu(k, 0, *bas):
        return None
    simdi = {bas}                             # t. karede bulunabileceğin hücreler
    for t in range(tmax):
        for c in simdi:                       # hedefteyse ve sonsuza kadar boşsa
            if c == hedef and all(not dolu(k, u, *c) for u in range(t, len(k) + 1)):
                return t
        sonra = set()
        for x, y in simdi:
            if not dolu(k, t + 1, x, y):      # beklemek
                sonra.add((x, y))
            for dx, dy in YONLER:             # hareket: iki hücre de t ve t+1'de boş
                nx, ny = x + dx, y + dy
                if 0 <= nx < SUTUN and 0 <= ny < SATIR and not dolu(k, t, nx, ny) \
                        and not dolu(k, t + 1, nx, ny) and not dolu(k, t + 1, x, y):
                    sonra.add((nx, ny))
        simdi = sonra
    return None


def kareler_boyunca(yol):
    """SIPP yolu [(hücre, varış), ...] -> her karedeki konum (bekleme dahil)."""
    konum = [yol[0][0]]                       # 0. kare
    for (a, _), (b, vb) in zip(yol, yol[1:]):
        while len(konum) < vb:                # varıştan önceki karelerde a'da bekle
            konum.append(a)
        konum.append(b)                       # vb. karede b'de
    return konum


def carpisma(k, konum):
    """Drone'un kare kare yolunda çarpışma sayısı (hücre dolu ya da geçişte iki hücreden biri dolu)."""
    n = sum(dolu(k, t, *c) for t, c in enumerate(konum))   # bulunduğu hücre dolu
    for t in range(len(konum) - 1):           # geçişler
        a, b = konum[t], konum[t + 1]
        if a != b and (dolu(k, t, *b) or dolu(k, t + 1, *a)):
            n += 1
    return n


def uzamsal_plan(k, t, konum, hedef):
    """D* Lite yaklaşımı (bugünkü planlayıcı): t. karede, şu an dolu ya da UFUK kare içinde dolacak hücreler duvar.
    Zaman yok, sadece yer. 4 yönlü A* (D* = A* olduğu için aynı rota). -> (yol, açılan)"""
    def duvar(x, y):
        return any(dolu(k, t + u, x, y) for u in range(UFUK + 1))
    kuyruk, g, ebeveyn, acilan = [(0, 0, konum)], {konum: 0}, {konum: None}, 0
    kapali = set()
    while kuyruk:
        _, d, c = heapq.heappop(kuyruk)
        if c in kapali:
            continue
        kapali.add(c); acilan += 1
        if c == hedef:
            yol = []
            while c is not None:
                yol.append(c); c = ebeveyn[c]
            return yol[::-1], acilan
        for dx, dy in YONLER:
            n = (c[0] + dx, c[1] + dy)
            if 0 <= n[0] < SUTUN and 0 <= n[1] < SATIR and not duvar(*n) and d + 1 < g.get(n, INF):
                g[n] = d + 1; ebeveyn[n] = c
                heapq.heappush(kuyruk, (d + 1 + abs(n[0] - hedef[0]) + abs(n[1] - hedef[1]), d + 1, n))
    return None, acilan


def uzamsal_ucus(k, bas, hedef, tmax=60):
    """Her karede yeniden planla, bir adım at (yol yoksa bekle). -> (varış ya da None, kare kare konum, açılan)"""
    konum, acilan = [bas], 0
    for t in range(tmax):
        c = konum[-1]
        if c == hedef and all(not dolu(k, u, *c) for u in range(t, len(k) + 1)):
            return t, konum, acilan
        yol, a = uzamsal_plan(k, t, c, hedef)
        acilan += a
        konum.append(yol[1] if yol and len(yol) > 1 else c)   # bir adım ya da bekle
    return None, konum, acilan


# ---------------- 1) elle kontroller ----------------
assert guvenli_araliklar([[[5 <= t <= 8]] for t in range(12)], 0, 0) == [(0, 5), (9, INF)]
assert guvenli_araliklar([[[False]]] * 3, 0, 0) == [(0, INF)]
assert guvenli_araliklar([[[True]]] * 3, 0, 0) == []
koridor = [[[x == 2 and (y != 1 or 2 <= t <= 4) for x in range(5)] for y in range(3)] for t in range(12)]
assert sipp(koridor, (0, 1), (4, 1))[0] == [((0, 1), 0), ((1, 1), 1), ((2, 1), 6), ((3, 1), 7), ((4, 1), 8)]
print("elle kontroller: 4/4")

# ---------------- 2) SIPP = kaba kuvvet, çarpma = 0 ----------------
rng = random.Random(0)                        # tekrar üretilebilir
dunyalar = []                                 # karşılaştırma için sakla
uyusmaz = carp = yolsuz = 0
for _ in range(DUNYA):
    k = dunya(rng)
    bas, hedef = (0, rng.randrange(SATIR)), (SUTUN - 1, rng.randrange(SATIR))   # soldan sağa
    yol, _ = sipp(k, bas, hedef)
    varis = None if yol is None else yol[-1][1]
    uyusmaz += varis != kaba_kuvvet(k, bas, hedef)   # en erken varış aynı mı
    if yol is None:
        yolsuz += 1
    else:
        carp += carpisma(k, kareler_boyunca(yol))     # her kare güvenli mi
        dunyalar.append((k, bas, hedef))
print(f"SIPP = kaba kuvvet: {DUNYA} dunya, uyusmazlik={uyusmaz}, carpma={carp}, yol yok={yolsuz}")
assert uyusmaz == 0 and carp == 0             # optimal ve çarpma = 0

# ---------------- 3) D* Lite yaklaşımı ile karşılaştırma ----------------
s_sure = u_sure = 0                           # toplam varış (ikisinin de vardığı dünyalarda)
s_acilan = u_acilan = 0                       # toplam açılan düğüm
s_ms = u_ms = 0.0                             # toplam süre
u_carp = u_takildi = ortak = s_erken = 0
for k, bas, hedef in dunyalar:
    t0 = time.perf_counter(); yol, a = sipp(k, bas, hedef); s_ms += time.perf_counter() - t0
    s_acilan += a
    t0 = time.perf_counter(); v, konum, a2 = uzamsal_ucus(k, bas, hedef); u_ms += time.perf_counter() - t0
    u_acilan += a2
    u_carp += carpisma(k, konum) > 0          # bu dünyada çarptı mı
    if v is None:
        u_takildi += 1                        # 60 karede varamadı
    else:
        ortak += 1
        s_sure += yol[-1][1]; u_sure += v
        s_erken += yol[-1][1] < v             # SIPP daha erken vardı
n = len(dunyalar)
print(f"karsilastirma ({n} dunya): SIPP ort varis={s_sure / max(ortak, 1):.2f} kare, carpan dunya=0, takilan=0, "
      f"acilan={s_acilan / n:.1f}, sure={1000 * s_ms / n:.3f} ms")
print(f"  D* Lite yaklasimi: ort varis={u_sure / max(ortak, 1):.2f} kare, carpan dunya={u_carp}, takilan={u_takildi}, "
      f"acilan={u_acilan / n:.1f} (tum ucus), sure={1000 * u_ms / n:.3f} ms; SIPP daha erken: {s_erken}/{ortak}")
assert s_sure <= u_sure                       # SIPP en erken varışı bulur
satir = dict(kart="E-6", deney="sipp_karsilastirma", sahne=f"{n}_rastgele_8x10")
KOK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sonuc_yaz(os.path.join(KOK, "sonuclar", "e-6_sipp.csv"), [
    dict(satir, yontem="sipp", metrik="ort_varis", deger=round(s_sure / max(ortak, 1), 3), birim="kare"),
    dict(satir, yontem="dstar_yaklasimi", metrik="ort_varis", deger=round(u_sure / max(ortak, 1), 3), birim="kare"),
    dict(satir, yontem="sipp", metrik="carpan_dunya", deger=0, birim="adet"),
    dict(satir, yontem="dstar_yaklasimi", metrik="carpan_dunya", deger=u_carp, birim="adet"),
    dict(satir, yontem="sipp", metrik="takilan_dunya", deger=0, birim="adet"),
    dict(satir, yontem="dstar_yaklasimi", metrik="takilan_dunya", deger=u_takildi, birim="adet"),
    dict(satir, yontem="sipp", metrik="acilan_dugum", deger=round(s_acilan / n, 1), birim="adet"),
    dict(satir, yontem="dstar_yaklasimi", metrik="acilan_dugum", deger=round(u_acilan / n, 1), birim="adet"),
    dict(satir, yontem="sipp", metrik="sure", deger=round(1000 * s_ms / n, 3), birim="ms"),
    dict(satir, yontem="dstar_yaklasimi", metrik="sure", deger=round(1000 * u_ms / n, 3), birim="ms"),
])
print("olcum yazildi: sonuclar/e-6_sipp.csv")
print("TAMAM")
