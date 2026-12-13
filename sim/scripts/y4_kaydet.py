"""
Y-4 (Kerem -> Yağmur, S-5): Gazebo şantiyesinden otomatik etiketli görüntü kaydet. YALNIZCA SİMÜLASYON.

Dünya: santiye_y4 (python sim/scripts/y4_dunya.py ile santiye.sdf'ten üretilir; kamyon, vinç kolu, bisiklet etiketli
sabit model). Her (irtifa, eğim) için y4_kamera bakış noktasının güneyine konur. Her kareden önce kamyon, bisiklet ve
vinç kolu rastgele yerlere taşınır (binalara değmeden), birkaç kare beklenir, sonra renkli görüntü ile segmentasyon
maskesi aynı zaman damgasından eşleştirilip S-5 biçiminde (ÇOKGEN, yolo11n-seg için) yazılır:
  veri/gazebo/<sahne>/images/<sahne>_00000.png + labels/<sahne>_00000.txt + meta.json
  veri/gazebo/<sahne>/maske/    Gazebo panoptic maskesi: <ad>.png piksel = sınıf + 1, <ad>_nesne.png nesne numarası
                                (16 bit). Bir nesne = bir çokgen: bisikletin kopuk parçaları köprüyle birleştirilir.
  veri/gazebo/<sahne>/kontrol/  çokgenler geri çizilmiş kopyalar (göz kontrolü; Yağmur'a gitmez)
veri/*/ .gitignore'da: görüntüler depoya girmez (S-5).

Çalıştır (Gazebo "px4sim santiye_y4" ile açıkken, ROS kütüphaneleri olmadan):
  env -u LD_LIBRARY_PATH python3 sim/scripts/y4_kaydet.py --irtifa 15 --egim 45 --adet 5 --onek deneme
  env -u LD_LIBRARY_PATH python3 sim/scripts/y4_kaydet.py --irtifa 15 25 40 --egim 30 45 60 --adet 30
"""
import argparse                               # komut satırı
import json                                   # meta.json
import math                                   # yön açısı
import os                                     # klasörler
import random                                 # rastgele yerleşim
import sys                                    # içe aktarma yolu
import threading                              # Gazebo geri çağrıları ayrı iş parçacığında gelir
import time                                   # bekleme

import cv2                                    # PNG yazmak, kontrol kutuları çizmek
import numpy as np                            # görüntü baytları -> dizi
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(BURASI, ".."))                       # sim/y4_etiket.py
import y4_etiket as Y                         # ROS'suz hesaplar (testli)

KAMERA = "y4_kamera"                          # taşınacak kamera modeli
T_GORUNTU, T_MASKE = "/y4/goruntu", "/y4/maske/labels_map"   # santiye.sdf'teki topic'ler (maske: semantic)
ATLA = 2                                      # nesneler taşındıktan sonra atılacak eşleşme (eski yerden kalan kareler)
DENEME, BEKLE_MS = 3, 10000                   # Gazebo'ya taşıma isteği: deneme sayısı, cevap bekleme (ms)
KARE_BEKLE_S = 30.0                           # bir kare en fazla bu kadar beklenir (s)
NESNELER = [("y4_kamyon", 4.0, 2.0), ("y4_bisiklet", 1.0, 0.0)]     # (model, kaplama yarıçapı m, z m)
CIKIS = os.path.join(BURASI, "..", "..", "veri", "gazebo")           # varsayılan çıkış klasörü
RENK = [(40, 40, 230), (60, 120, 200), (60, 170, 60), (0, 200, 255), (255, 80, 200), (200, 200, 0)]   # sınıf başına (BGR)


def damga(baslik):
    return (baslik.stamp.sec, baslik.stamp.nsec)          # zaman damgası: iki sensörü eşleştirmek için


def q_yon(yon):
    """Sadece yön (yaw) dönüşü için kuaterniyon (w, x, y, z)."""
    return math.cos(yon / 2), 0.0, 0.0, math.sin(yon / 2)


class Kaydedici:
    def __init__(self, kontrol):
        self.kontrol = kontrol                            # kontrol resmi çizilsin mi
        self.kilit = threading.Lock()
        self.klasor, self.kayit = None, 0
        self.goruntu, self.maske = {}, {}                 # damga -> mesaj (eşi gelene kadar bekler)
        self.istendi, self.atla = False, 0
        self.degerler = set()                             # maskede görülen piksel değerleri (tanı için)
        self.en_kotu_iou = {}                             # sınıf -> sahnedeki en düşük çeviri IoU'su

    def sahne(self, klasor):
        with self.kilit:
            self.klasor, self.kayit, self.istendi = klasor, 0, False
            self.degerler, self.en_kotu_iou = set(), {}

    def iste(self):
        """Nesneler taşındı: ATLA eşleşme sonra bir kare kaydet."""
        with self.kilit:
            self.istendi, self.atla = True, ATLA

    def on_goruntu(self, msg):
        with self.kilit:
            self.goruntu[damga(msg.header)] = msg
            self.eslestir()

    def on_maske(self, msg):
        with self.kilit:
            self.maske[damga(msg.header)] = msg
            self.eslestir()

    def eslestir(self):
        for d in sorted(set(self.goruntu) & set(self.maske)):         # ikisi de gelen kareler
            g, k = self.goruntu.pop(d), self.maske.pop(d)
            if not self.istendi:
                continue
            if self.atla > 0:                                          # taşımadan önceki kare olabilir
                self.atla -= 1
                continue
            self.kaydet(g, k)
            self.istendi = False
        for sozluk in (self.goruntu, self.maske):                     # eşi hiç gelmeyenler birikmesin
            for d in sorted(sozluk)[:-10]:
                del sozluk[d]

    def kaydet(self, g, k):
        gen, yuk = g.width, g.height
        rgb = np.frombuffer(g.data, np.uint8).reshape(yuk, gen, 3)     # R8G8B8
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)                     # OpenCV BGR yazar
        p = np.frombuffer(k.data, np.uint8).reshape(k.height, k.width, 3)   # panoptic (--tani ile ölçüldü)
        etiket = p[:, :, 2].copy()                                     # kanal 2: sınıf + 1 (0 = arka plan)
        ornek = p[:, :, 0].astype(np.int32) + 256 * p[:, :, 1]         # kanal 0 + 1: nesne numarası (16 bit)
        self.degerler |= set(np.unique(etiket).tolist())
        satirlar = Y.maske_satirlari(etiket, ornek)                    # bir nesne = bir çokgen (parçalar köprülü)
        for sinif, iou in Y.maske_iou(etiket, satirlar).items():       # çeviri ne kadar sadık
            self.en_kotu_iou[sinif] = min(iou, self.en_kotu_iou.get(sinif, 1.0))
        ad = f"{os.path.basename(self.klasor)}_{self.kayit:05d}"
        cv2.imwrite(os.path.join(self.klasor, "images", ad + ".png"), bgr)
        cv2.imwrite(os.path.join(self.klasor, "maske", ad + ".png"), etiket)   # tek kanal, piksel = sınıf + 1
        cv2.imwrite(os.path.join(self.klasor, "maske", ad + "_nesne.png"), ornek.astype(np.uint16))   # nesne numarası
        with open(os.path.join(self.klasor, "labels", ad + ".txt"), "w") as f:   # boş dosya = arka plan örneği
            f.write("".join(s + "\n" for s in satirlar))
        if self.kontrol:
            boya = bgr.copy()
            for s in satirlar:                                         # çokgeni satırdan geri çiz: çeviri de denetlenir
                p = s.split()
                c = int(p[0])
                pts = (np.array(p[1:], float).reshape(-1, 2) * [gen, yuk]).round().astype(np.int32)
                cv2.fillPoly(boya, [pts], RENK[c])                     # yarı saydam dolgu
                cv2.polylines(bgr, [pts], True, RENK[c], 1)
                x0, y0 = pts.min(axis=0)
                cv2.putText(bgr, Y.SINIFLAR[c], (int(x0), max(12, int(y0) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RENK[c], 1)
            bgr = cv2.addWeighted(boya, 0.35, bgr, 0.65, 0)
            cv2.imwrite(os.path.join(self.klasor, "kontrol", ad + ".png"), bgr)
        self.kayit += 1


def tasi(node, dunya, ad, x, y, z, qw, qx, qy, qz):
    """Bir modeli Gazebo'da taşı. Simülasyon yoğunken cevap gecikebilir: birkaç kez dene. Başarılıysa True."""
    istek = Pose()
    istek.name = ad
    istek.position.x, istek.position.y, istek.position.z = x, y, z
    istek.orientation.w, istek.orientation.x, istek.orientation.y, istek.orientation.z = qw, qx, qy, qz
    for i in range(DENEME):
        ok, cevap = node.request(f"/world/{dunya}/set_pose", istek, Pose, Boolean, BEKLE_MS)
        if ok and cevap.data:
            return True
        print(f"  {ad} tasinamadi, tekrar deneniyor ({i + 1}/{DENEME})")
        time.sleep(1.0)
    return False


def nesneleri_dagit(node, dunya, rng, alan):
    """Kamyon ve bisikleti alanda rastgele yerlere, vinç kolunu rastgele açıya koy. Yer bulunamayan alan dışına gider."""
    dolu = list(Y.ENGELLER) + [Y.INSAN_YOLU]                            # binalar + insanın yürüdüğü şerit
    for ad, yaricap, z in NESNELER:
        yer = Y.rastgele_yer(rng, alan, yaricap, dolu)
        if yer is None:
            x, y, yon = 500.0, 500.0, 0.0                              # bu karede görünmesin
        else:
            x, y, yon = yer
            dolu.append((x, y, 2 * yaricap, 2 * yaricap))             # sonraki nesne buna değmesin
        if not tasi(node, dunya, ad, x, y, z, *q_yon(yon)):
            return False
    x, y, z, yon = Y.vinc_kolu(rng.uniform(-math.pi, math.pi))
    return tasi(node, dunya, "y4_vinc_kol", x, y, z, *q_yon(yon))


def main():
    ap = argparse.ArgumentParser(description="Y-4: Gazebo'dan S-5 etiketli görüntü")
    ap.add_argument("--irtifa", type=float, nargs="+", default=[15.0], help="kamera yüksekliği (m), birden çok olabilir")
    ap.add_argument("--egim", type=float, nargs="+", default=[45.0], help="aşağı bakış açısı (derece)")
    ap.add_argument("--bak", type=float, nargs=2, default=[12.0, -20.0], help="bakılan yer noktası x y (m)")
    ap.add_argument("--onek", default="santiye", help="sahne adının başı")
    ap.add_argument("--adet", type=int, default=30, help="sahne başına görüntü sayısı")
    ap.add_argument("--dunya", default="santiye_y4", help="Gazebo dünya adı")
    ap.add_argument("--tohum", type=int, default=0, help="rastgele yerleşim tohumu (aynı tohum = aynı veri)")
    ap.add_argument("--cikis", default=CIKIS, help="veri/gazebo klasörü")
    ap.add_argument("--kontrolsuz", action="store_true", help="kutular çizilmiş kontrol resimlerini yazma")
    ap.add_argument("--tani", action="store_true", help="tek maske karesinin kanallarını yaz ve dur (biçimi öğrenmek için)")
    a = ap.parse_args()

    node = Node()
    if a.tani:                                                         # maske biçimi: hangi kanal ne?
        gelen = []
        node.subscribe(Image, T_MASKE, lambda m: gelen.append(m) if not gelen else None)
        bas = time.time()
        while not gelen and time.time() - bas < 20:
            time.sleep(0.1)
        if not gelen:
            print("HATA: maske gelmedi")
            return 1
        m = gelen[0]
        kanal = len(m.data) // (m.width * m.height)
        d = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, kanal)
        print(f"maske {m.width}x{m.height}, {kanal} kanal, pixel_format_type={m.pixel_format_type}")
        for c in range(kanal):
            print(f"  kanal {c}: degerler {np.unique(d[:, :, c]).tolist()[:30]}")
        ucluler, adet = np.unique(d.reshape(-1, kanal), axis=0, return_counts=True)
        print("  piksel (k0, k1, k2) -> piksel sayisi:")
        for u, n in sorted(zip(ucluler.tolist(), adet.tolist()), key=lambda x: -x[1])[:20]:
            print(f"    {tuple(u)}: {n}")
        return 0
    rng = random.Random(a.tohum)
    k = Kaydedici(not a.kontrolsuz)
    assert node.subscribe(Image, T_GORUNTU, k.on_goruntu), T_GORUNTU
    assert node.subscribe(Image, T_MASKE, k.on_maske), T_MASKE

    for irtifa in a.irtifa:
        for egim in a.egim:
            sahne = Y.sahne_adi(irtifa, egim, a.onek)
            klasor = os.path.abspath(os.path.join(a.cikis, sahne))
            for alt in ("images", "labels", "maske", "kontrol"):
                os.makedirs(os.path.join(klasor, alt), exist_ok=True)
            with open(os.path.join(klasor, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(Y.meta(irtifa, egim), f, ensure_ascii=False, indent=1)
            if not tasi(node, a.dunya, KAMERA, *Y.kamera_pozu(*a.bak, irtifa, egim)):
                print(f"HATA: {sahne}: {KAMERA} tasinamadi (Gazebo acik mi, dunya adi {a.dunya} mi? "
                      f"bak: gz service -l | grep set_pose)")
                return 1
            alan = Y.gorus_alani(*a.bak, irtifa, egim)
            k.sahne(klasor)
            for i in range(a.adet):
                if not nesneleri_dagit(node, a.dunya, rng, alan):
                    print(f"HATA: {sahne}: nesneler tasinamadi")
                    return 1
                k.iste()
                bas = time.time()
                while k.kayit <= i and time.time() - bas < KARE_BEKLE_S:
                    time.sleep(0.05)
                if k.kayit <= i:
                    print(f"  {sahne}: kare {i} gelmedi (kamera yayin yapiyor mu?)")
            iou = " ".join(f"{Y.SINIFLAR[s]}={v:.3f}" for s, v in sorted(k.en_kotu_iou.items()))
            print(f"{sahne}: {k.kayit}/{a.adet} goruntu -> {klasor}")
            print(f"  maske degerleri: {sorted(k.degerler)} | en dusuk cevirme IoU: {iou}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
