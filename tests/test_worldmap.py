"""E-5 testi: hafızalı harita. Çalıştır: python tests/test_worldmap.py (sonda TAMAM yazmalı)"""
import os                                     # dosya yolları
import sys                                    # içe aktarma yolu

os.environ["SDL_VIDEODRIVER"] = "dummy"; os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"   # ekran açma
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))       # proje kökü
import numpy as np                            # tablolar
import drone_dstar_lite as M                  # A* (D* = A* kontrolü için)
import drone_vision as V                      # GridPlanner
from drone_dstar_lite import COLS, ROWS       # ızgara boyu
from drone_worldmap import IZ_OMRU, KARE_HIZI, WorldMap   # test edilen sınıf, iz ömrü (s), kare hızı (Hz)
IZ_KARE = round(IZ_OMRU * KARE_HIZI)          # iz ömrü kare cinsinden (2,5 s x 20 Hz = 50)
from sahte_veri import sahte_algi, sonuc_yaz  # sahte algı (bina + kamyon), S-6 yazıcı

GORUS = 6                                     # kamera drone'un sağına ve soluna kaç sütun görür (hücre)


def pencere(x0, x1):
    """Kameranın gördüğü hücreler: x0..x1 sütunları (dahil)."""
    g = np.zeros((ROWS, COLS), bool)          # hiçbir şey görülmüyor
    g[:, max(x0, 0):min(x1, COLS - 1) + 1] = True   # bu sütunlar görülüyor
    return g


def hareketli_tablo(kare):
    """sahte_algi'deki kamyon (sütun 30-31) hareketli; bina ve duvar duruyor."""
    raw = sahte_algi(kare)[0]                 # o karenin engelleri
    h = np.zeros((ROWS, COLS), bool)          # hiçbiri hareketli değil
    h[:, 30:32] = raw[:, 30:32]               # kamyonun hücreleri hareketli
    return h


# ---------------- 1) bina 200 kare hatırlanıyor ----------------
wm = WorldMap()                               # boş hafıza
for k in range(10):                           # 10 kare boyunca bina görüş alanında (sütun 0-19)
    raw, boy, _, _ = sahte_algi(k)
    wm.update(raw, boy, pencere(0, 19), hareketli_tablo(k))
bina = np.zeros((ROWS, COLS), bool); bina[5:12, 10:16] = True   # binanın gerçek hücreleri (sahte_veri ile aynı)
for k in range(10, 210):                      # 200 kare boyunca kamera sağda (sütun 20-39): bina görünmüyor
    raw, boy, _, _ = sahte_algi(k)
    wm.update(raw, boy, pencere(20, 39), hareketli_tablo(k))
r, h, bil = wm.harita()                       # planlayıcının göreceği harita
assert r[bina].all() and (h[bina] == 25.0).all(), "bina unutuldu"   # 200 kare sonra hâlâ orada, 25 m
print("bina: 200 kare gorulmedi, hala hatirlaniyor (25 m)")

# ---------------- 2) kamyon izi 50 karede siliniyor ----------------
wm = WorldMap()                               # boş hafıza
for k in range(20):                           # kamyon görüş alanında (sütun 20-39)
    raw, boy, _, _ = sahte_algi(k)
    wm.update(raw, boy, pencere(20, 39), hareketli_tablo(k))
iz = wm.dolu[:, 30:32].copy()                 # kamyonun son görüldüğü hücreler
assert iz.any()                               # iz var
cikis = wm.kare                               # kamera bu kareden sonra sola dönüyor
silindi = None                                # iz hangi karede tamamen silindi
for k in range(20, 120):                      # kamera solda (sütun 0-19): kamyon görünmüyor
    raw, boy, _, _ = sahte_algi(k)
    wm.update(raw, boy, pencere(0, 19), hareketli_tablo(k))
    if silindi is None and not wm.dolu[:, 30:32].any():   # iz tamamen gitti mi
        silindi = wm.kare - cikis             # kaç kare sürdü
    if wm.kare - cikis < IZ_KARE:             # 50 kare dolmadan
        assert wm.dolu[:, 30:32][iz].all(), "iz erken silindi"   # iz durmalı (kamyon hâlâ orada olabilir)
assert silindi == IZ_KARE, silindi            # tam 50 karede silindi
assert wm.harita()[2][:, 30:32][iz].all()     # silinen iz "bilinmiyor" oldu (güvenli taraf)
assert wm.dolu[5:12, 10:16].all()             # bu arada bina (solda, görünür) duruyor
print(f"kamyon: izi {silindi} karede silindi, hucreler 'bilinmiyor'")

# ---------------- 3) kamera boş görürse hafıza hemen silinir ----------------
wm = WorldMap()                               # boş hafıza
raw = np.zeros((ROWS, COLS), bool); raw[3, 3] = True   # tek engel
wm.update(raw, raw * 5.0, pencere(0, 39))     # görüldü
wm.update(np.zeros((ROWS, COLS), bool), np.zeros((ROWS, COLS)), pencere(0, 39))   # artık boş görülüyor
assert not wm.dolu[3, 3] and wm.son[3, 3] == 2  # hemen silindi, biliniyor
print("algi hafizayi ezer: bos gorulen hucre hemen silindi")

# ---------------- 4) planlayıcıyla: hafızalı / hafızasız ----------------
def gidis_donus(hafizali):
    """Drone sol kenardan sağa gider, sonra geri döner. Kamera sadece drone'un etrafını görür.
    -> (kontrol, D*/A* uyuşmazlık, rotanın bina içinden geçtiği kare, ezilme)"""
    gp = V.GridPlanner(start=(1, 8), goal=(38, 8))   # binanın hizasında (satır 8) uçuş
    wm = WorldMap()                           # hafıza
    kontrol = uyusmaz = bina_ici = ezilme = 0  # sayaçlar
    donus = False                             # geri dönüş başladı mı
    for k in range(400):                      # 400 kare
        raw, boy, _, _ = sahte_algi(0)        # kamyon dursun: sadece bina ve duvar (hafıza testi)
        x = gp.drone[0]                       # drone'un sütunu
        g = pencere(x - GORUS, x + GORUS)     # kameranın gördüğü
        if hafizali:                          # hafızalı: algı hafızaya, hafıza planlayıcıya
            wm.update(raw, boy, g)
            r, _, bil = wm.harita()
        else:                                 # hafızasız (bugünkü): sadece o an görülen
            r, bil = raw & g, ~g
        gp.unseen = bil                       # görülmeyen / bilinmeyen: cezalı
        gp.update(r)                          # planla
        ap, _ = M.astar(gp.grid, gp.drone, gp.goal, gp.penalty)   # sıfırdan A*
        kontrol += 1
        if (gp.path is None) != (ap is None) or (ap and abs(M.path_cost(gp.path, gp.penalty) - M.path_cost(ap, gp.penalty)) > 1e-9):
            uyusmaz += 1                      # D* != A*
        if gp.path and any(bina[y, x] for x, y in gp.path):
            bina_ici += 1                     # rota (gerçek) binanın içinden geçiyor
        if gp.step_drone():                   # hedefe vardıysa
            if donus:                         # dönüş de bittiyse
                break
            donus = True                      # geri dön
            gp.set_goal((1, 8))
        ezilme += bool(raw[gp.drone[1], gp.drone[0]])   # drone gerçek engelin içinde mi
    return kontrol, uyusmaz, bina_ici, ezilme


sonuc = {}                                    # iki sürümün sonuçları
for ad, hafizali in (("hafizasiz", False), ("hafizali", True)):
    sonuc[ad] = gidis_donus(hafizali)
    k, u, b, e = sonuc[ad]
    print(f"{ad}: kontrol={k} D*/A* uyusmazlik={u} rota_bina_icinden={b} kare ezilme={e}")
assert sonuc["hafizali"][1] == 0 and sonuc["hafizali"][3] == 0   # D* = A*, çarpma = 0
assert sonuc["hafizali"][2] < sonuc["hafizasiz"][2]              # hafıza işe yarıyor
KOK = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")   # proje kökü
sonuc_yaz(os.path.join(KOK, "sonuclar", "e-5_hafiza.csv"), [
    dict(kart="E-5", deney="gidis_donus", yontem=ad, sahne="sahte_algi", metrik="rota_bina_icinden",
         deger=sonuc[ad][2], birim="kare") for ad in sonuc])
print("olcum yazildi: sonuclar/e-5_hafiza.csv")
print("TAMAM")
