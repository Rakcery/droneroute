"""E-6 ek testi: karma planlayıcı (D* Lite ana, SIPP yardımcı), büyük harita + takipçi tahmini.
Çalıştır: python tests/test_karma.py (sonda TAMAM yazmalı)"""
import math                                   # açı, karekök
import os                                     # dosya yolları
import random                                 # rastgele dünyalar
import sys                                    # içe aktarma yolu
import time                                   # süre ölçümü

import numpy as np                            # ızgara işlemleri

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # proje kökü
import drone_dstar_lite as D                  # ana planlayıcı (D* Lite)
from drone_sipp import kareler_tahminden, karma_plan   # test edilenler
from sahte_veri import sonuc_yaz              # S-6 ölçüm yazıcısı

SATIR, SUTUN = 84, 120                        # büyük harita (hücre): normalin 3 katı
EPIZOT = 40                                   # rastgele uçuş sayısı
MAX_ADIM = 400                                # bu kadar adımda varamazsa "takıldı"
ENGEL = 10                                    # hareketli engel sayısı (2x2 hücre)
DONUS = 0.05                                  # her adımda engelin yön değiştirme olasılığı (tahmini bozar)
GURULTU = 0.1                                 # takipçinin hız tahmini hatası (hücre/adım, standart sapma)
H_HARD = 3                                    # sadece D* Lite: kaç adım sonrasına kadar tahmin duvar sayılır


class BuyukDStar(D.DStarLite):
    """Aynı D* Lite, sadece ızgara sınırı büyük harita (ana dosyada 40x28 sabit)."""
    max_len = SATIR * SUTUN                   # yol en fazla bu kadar uzun olabilir

    def nbrs(self, u):
        x, y = u                              # hücre
        for dx, dy, _ in D.DIRS:              # 8 komşu
            nx, ny = x + dx, y + dy
            if 0 <= nx < SUTUN and 0 <= ny < SATIR:   # büyük harita içinde
                yield (nx, ny)


class Engel:
    """Gerçek hareketli engel: 2x2 hücre, sabit hızla gider, bazen yön değiştirir, kenardan seker."""
    def __init__(self, rng):
        self.p = np.array([rng.uniform(20, SUTUN - 22), rng.uniform(2, SATIR - 4)])   # sol üst köşe (hücre)
        a, h = rng.uniform(0, 2 * math.pi), rng.uniform(0.3, 0.9)   # yön ve hız (hücre/adım)
        self.v = h * np.array([math.cos(a), math.sin(a)])

    def adim(self, rng):
        if rng.random() < DONUS:              # beklenmedik dönüş: takipçi bunu bilemez
            a, h = rng.uniform(0, 2 * math.pi), float(np.hypot(*self.v))
            self.v = h * np.array([math.cos(a), math.sin(a)])
        self.p = self.p + self.v              # ilerle
        for i, sinir in ((0, SUTUN - 2), (1, SATIR - 2)):   # kenardan sek
            if self.p[i] < 0 or self.p[i] > sinir:
                self.v[i] = -self.v[i]
                self.p[i] = min(max(self.p[i], 0), sinir)

    def hucreler(self):
        """Şu an kapladığı hücreler (gerçek doluluk)."""
        x0, y0 = int(math.floor(self.p[0])), int(math.floor(self.p[1]))
        x1, y1 = int(math.floor(self.p[0] + 2 - 1e-9)), int(math.floor(self.p[1] + 2 - 1e-9))
        return {(x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1) if 0 <= x < SUTUN and 0 <= y < SATIR}


KOSELER = np.array([(a, b) for a in (0, 1, 2 - 1e-6) for b in (0, 1, 2 - 1e-6)])   # 2x2 engelin örnek noktaları


class TahminIz:
    """Takipçinin izi gibi davranır (drone_tracker.Track.points_at): son konum + tahmini hız, düz çizgi."""
    def __init__(self, p, v):
        self.p, self.v = p, v                 # konum ve tahmini hız

    def points_at(self, h):
        return self.p + self.v * h + KOSELER  # h adım sonra engelin noktaları (hücre biriminde)


def dunya(rng):
    """Rastgele dikdörtgen duvarlar, soldan sağa uçuş."""
    g = np.zeros((SATIR, SUTUN), bool)        # boş harita
    for _ in range(60):                       # 60 duvar bloğu
        w, h = rng.randint(2, 8), rng.randint(2, 8)
        x, y = rng.randint(10, SUTUN - 10 - w), rng.randint(0, SATIR - h)
        g[y:y + h, x:x + w] = True
    bas, hedef = (2, rng.randrange(SATIR)), (SUTUN - 3, rng.randrange(SATIR))
    g[bas[1]][bas[0]] = g[hedef[1]][hedef[0]] = False   # baş ve hedef boş
    return g, bas, hedef


def ucus(yontem, tohum):
    """Bir uçuş: -> (çarptı mı, vardı mı, adım, adım başına ms, SIPP oranı) ya da None (yol yok)."""
    rng = random.Random(tohum)                # dünya ve engeller
    nrng = random.Random(tohum + 999)         # tahmin gürültüsü (iki yöntemde aynı)
    duvar, bas, hedef = dunya(rng)
    grid = duvar.tolist()                     # D* Lite'ın gördüğü harita (yerinde güncellenir)
    ds = BuyukDStar(grid, bas, hedef)         # ana planlayıcı
    if ds.path() is None:                     # duvarlar yüzünden yol yok
        return None
    engeller = [Engel(rng) for _ in range(ENGEL)]
    onceki = [e.p.copy() for e in engeller]   # takipçi hızı iki karenin farkından bulur
    drone, carpti, sure, sipp_adim, tahmin_duvar = bas, False, 0.0, 0, set()
    for t in range(MAX_ADIM):
        if drone == hedef:
            break
        izler = [TahminIz(e.p.copy(), (e.p - o) + np.array([nrng.gauss(0, GURULTU), nrng.gauss(0, GURULTU)]))
                 for e, o in zip(engeller, onceki)]   # kesin değil: gürültülü hız, dönüşü bilmez
        t0 = time.perf_counter()
        kareler = kareler_tahminden(duvar, izler, 1.0, adim=1)   # hücre = 1 birim, 1 adım = 1 kare
        ds.move_to(drone)                     # drone yer değiştirdi
        if yontem == "dstar":                 # sadece D* Lite: yakın tahmin duvar olur
            yeni = set()
            for s in range(H_HARD + 1):
                yeni |= {(int(x), int(y)) for y, x in np.argwhere(kareler[s] & ~duvar)}
            yeni.discard(drone)               # drone'un kendi hücresi boş kalsın
            degisen = yeni ^ tahmin_duvar     # sadece değişen hücreler
            for x, y in degisen:
                grid[y][x] = (x, y) in yeni
            tahmin_duvar = yeni
            ds.cells_changed(degisen)         # artımlı güncelleme
            plan = ds.path()
        else:                                 # karma: D* Lite sadece sabit harita, SIPP gerekirse
            ds.cells_changed([])              # yeni konuma göre tutarlı tut
            plan, mod = karma_plan(ds.path(), kareler)
            sipp_adim += mod == "sipp"
        sure += time.perf_counter() - t0
        sonraki = plan[1] if plan and len(plan) > 1 else drone   # bir adım ya da bekle
        onceki = [e.p.copy() for e in engeller]
        for e in engeller:                    # gerçek dünya ilerler
            e.adim(rng)
        gercek = set().union(*[e.hucreler() for e in engeller])
        carpti |= sonraki in gercek or drone in gercek   # geçerken ya da varınca dolu mu
        drone = sonraki
    return carpti, drone == hedef, t + 1, 1000 * sure / (t + 1), sipp_adim / (t + 1)


# ---------------- 1) elle kontroller ----------------
class Sabit:                                  # duran tek noktalı engel
    def __init__(self, x, y): self.x, self.y = x, y
    def points_at(self, h): return np.array([[self.x + 0.5, self.y + 0.5]])

bos = np.zeros((9, 9), bool)
k = kareler_tahminden(bos, [Sabit(4, 4)], 1.0, ufuk=8, adim=1)
assert k[0].sum() == 9 and k[8].sum() == 49   # 0. adımda 1 pay (3x3), 8. adımda 1 + 0.25*8 = 3 pay (7x7)
assert karma_plan([(0, 0), (1, 0), (2, 0)], kareler_tahminden(bos, [], 1.0))[1] == "dstar"   # engel yoksa D* rotası
yol = [(x, 4) for x in range(9)]              # engelin tam içinden geçen rota
plan, mod = karma_plan(yol, k)
assert mod in ("sipp", "kacis") and all(not k[min(t, 8)][c[1]][c[0]] for t, c in enumerate(plan[1:], 1))
print("elle kontroller: 4/4")

# ---------------- 2) büyük harita, takipçi tahmini ----------------
sonuc = {}
for yontem in ("dstar", "karma"):
    r = [x for x in (ucus(yontem, s) for s in range(EPIZOT)) if x]
    vardi = [a for a in r if a[1]]
    sonuc[yontem] = dict(n=len(r), carpma=sum(a[0] for a in r), takildi=len(r) - len(vardi),
                         varis=float(np.mean([a[2] for a in vardi])), ms=float(np.mean([a[3] for a in r])),
                         sipp=float(np.mean([a[4] for a in r])))
    s = sonuc[yontem]
    print(f"{yontem}: {s['n']} ucus, carpma={s['carpma']}, takildi={s['takildi']}, ort varis={s['varis']:.1f} adim, "
          f"sure={s['ms']:.2f} ms/adim, SIPP orani={s['sipp']:.2f}")
assert sonuc["karma"]["carpma"] == 0          # çarpma = 0 (gevşetilmez)
assert sonuc["karma"]["carpma"] <= sonuc["dstar"]["carpma"]   # en az D* Lite kadar güvenli

satir = dict(kart="E-6", deney="karma_buyuk_harita", sahne=f"{EPIZOT}_rastgele_{SUTUN}x{SATIR}")
KOK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
satirlar = []
for yontem, ad in (("dstar", "sadece_dstar"), ("karma", "karma_dstar_sipp")):
    s = sonuc[yontem]
    satirlar += [dict(satir, yontem=ad, metrik="carpan_ucus", deger=s["carpma"], birim="adet"),
                 dict(satir, yontem=ad, metrik="takilan_ucus", deger=s["takildi"], birim="adet"),
                 dict(satir, yontem=ad, metrik="ort_varis", deger=round(s["varis"], 1), birim="adim"),
                 dict(satir, yontem=ad, metrik="sure", deger=round(s["ms"], 2), birim="ms"),
                 dict(satir, yontem=ad, metrik="sipp_orani", deger=round(s["sipp"], 3), birim="oran")]
sonuc_yaz(os.path.join(KOK, "sonuclar", "e-6_karma.csv"), satirlar)
print("olcum yazildi: sonuclar/e-6_karma.csv")
print("TAMAM")
