"""
Y-4 (Kerem -> Yağmur, S-5): Gazebo şantiyesinden otomatik etiketli görüntü kaydet. YALNIZCA SİMÜLASYON.

y4_kamera'yı her (irtifa, eğim) için bakış noktasının güneyine koyar, renkli görüntüyü ve kutu kamerasının
kutularını aynı zaman damgasından eşleştirir, S-5 biçiminde yazar:
  veri/gazebo/<sahne>/images/<sahne>_00000.png + labels/<sahne>_00000.txt + meta.json
  veri/gazebo/<sahne>/kontrol/  kutular çizilmiş kopyalar (göz kontrolü için; Yağmur'a gitmez)
veri/*/ .gitignore'da: görüntüler depoya girmez (S-5).

Çalıştır (PX4 + Gazebo px4sim ile açıkken, ROS kütüphaneleri olmadan):
  env -u LD_LIBRARY_PATH python3 sim/scripts/y4_kaydet.py --irtifa 15 --egim 45 --adet 10
  env -u LD_LIBRARY_PATH python3 sim/scripts/y4_kaydet.py --irtifa 15 25 40 --egim 30 45 60 --adet 30
  env -u LD_LIBRARY_PATH python3 sim/scripts/y4_kaydet.py --bak 65 0 --onek yol ...   # kamyon + bisiklet yolu
"""
import argparse                               # komut satırı
import json                                   # meta.json
import os                                     # klasörler
import sys                                    # içe aktarma yolu
import threading                              # Gazebo geri çağrıları ayrı iş parçacığında gelir
import time                                   # bekleme

import cv2                                    # PNG yazmak, kontrol kutuları çizmek
import numpy as np                            # görüntü baytları -> dizi
from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(BURASI, ".."))                       # sim/y4_etiket.py
import y4_etiket as Y                         # ROS'suz hesaplar (testli)

DUNYA = "santiye"                             # santiye.sdf'teki dünya adı
MODEL = "y4_kamera"                           # taşınacak kamera modeli
T_GORUNTU, T_KUTU = "/y4/goruntu", "/y4/kutu" # santiye.sdf'teki topic'ler
ATLA = 3                                      # kamera taşındıktan sonra atılacak eşleşme sayısı (eski yerden kalanlar)
CIKIS = os.path.join(BURASI, "..", "..", "veri", "gazebo")           # varsayılan çıkış klasörü
RENK = [(40, 40, 230), (60, 120, 200), (60, 170, 60), (0, 200, 255), (255, 80, 200), (200, 200, 0)]   # sınıf başına (BGR)


def damga(baslik):
    return (baslik.stamp.sec, baslik.stamp.nsec)          # zaman damgası: iki sensörü eşleştirmek için


class Kaydedici:
    def __init__(self, her, kontrol):
        self.her, self.kontrol = her, kontrol             # kaç eşleşmede bir kaydet, kontrol resmi çizilsin mi
        self.kilit = threading.Lock()
        self.sifirla(None, 0)

    def sifirla(self, klasor, adet):
        """Yeni sahneye başla."""
        with self.kilit:
            self.klasor, self.adet = klasor, adet
            self.goruntu, self.kutu = {}, {}              # damga -> mesaj (eşi gelene kadar bekler)
            self.eslesme = self.kayit = 0

    def on_goruntu(self, msg):
        with self.kilit:
            self.goruntu[damga(msg.header)] = msg
            self.eslestir()

    def on_kutu(self, msg):
        with self.kilit:
            self.kutu[damga(msg.header)] = msg
            self.eslestir()

    def eslestir(self):
        for d in sorted(set(self.goruntu) & set(self.kutu)):          # ikisi de gelen kareler
            g, k = self.goruntu.pop(d), self.kutu.pop(d)
            self.eslesme += 1
            if (self.klasor and self.eslesme > ATLA and self.eslesme % self.her == 0
                    and self.kayit < self.adet):
                self.kaydet(g, k)
        for sozluk in (self.goruntu, self.kutu):                      # eşi hiç gelmeyenler birikmesin
            for d in sorted(sozluk)[:-10]:
                del sozluk[d]

    def kaydet(self, g, k):
        gen, yuk = g.width, g.height
        rgb = np.frombuffer(g.data, np.uint8).reshape(yuk, gen, 3)     # R8G8B8
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)                     # OpenCV BGR yazar
        satirlar = []
        for a in k.annotated_box:                                      # 0 olan alanlar mesajda yok sayılır: varsayılan 0
            b = a.box
            s = Y.yolo_satiri(a.label, b.min_corner.x, b.min_corner.y, b.max_corner.x, b.max_corner.y, gen, yuk)
            if s:
                satirlar.append(s)
        ad = f"{os.path.basename(self.klasor)}_{self.kayit:05d}"
        cv2.imwrite(os.path.join(self.klasor, "images", ad + ".png"), bgr)
        with open(os.path.join(self.klasor, "labels", ad + ".txt"), "w") as f:   # boş dosya = arka plan örneği
            f.write("".join(s + "\n" for s in satirlar))
        if self.kontrol:
            for s in satirlar:                                         # kutuyu YOLO satırından geri çiz: çeviri de denetlenir
                c, xc, yc, w, h = s.split()
                c, xc, yc, w, h = int(c), float(xc) * gen, float(yc) * yuk, float(w) * gen, float(h) * yuk
                p0, p1 = (int(xc - w / 2), int(yc - h / 2)), (int(xc + w / 2), int(yc + h / 2))
                cv2.rectangle(bgr, p0, p1, RENK[c], 2)
                cv2.putText(bgr, Y.SINIFLAR[c], (p0[0], max(12, p0[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, RENK[c], 1)
            cv2.imwrite(os.path.join(self.klasor, "kontrol", ad + ".png"), bgr)
        self.kayit += 1


def kamerayi_koy(node, x, y, z, qw, qx, qy, qz):
    """y4_kamera'yı Gazebo'da taşı. Başarılıysa True."""
    istek = Pose()
    istek.name = MODEL
    istek.position.x, istek.position.y, istek.position.z = x, y, z
    istek.orientation.w, istek.orientation.x, istek.orientation.y, istek.orientation.z = qw, qx, qy, qz
    ok, cevap = node.request(f"/world/{DUNYA}/set_pose", istek, Pose, Boolean, 3000)   # kontrol et: imza
    return bool(ok and cevap.data)


def main():
    ap = argparse.ArgumentParser(description="Y-4: Gazebo'dan S-5 etiketli görüntü")
    ap.add_argument("--irtifa", type=float, nargs="+", default=[15.0], help="kamera yüksekliği (m), birden çok olabilir")
    ap.add_argument("--egim", type=float, nargs="+", default=[45.0], help="aşağı bakış açısı (derece)")
    ap.add_argument("--bak", type=float, nargs=2, default=[12.0, -20.0], help="bakılan yer noktası x y (m)")
    ap.add_argument("--onek", default="santiye", help="sahne adının başı")
    ap.add_argument("--adet", type=int, default=30, help="sahne başına görüntü sayısı")
    ap.add_argument("--her", type=int, default=5, help="kaç eşleşmede bir kaydet (5 Hz'de 5 = saniyede 1)")
    ap.add_argument("--cikis", default=CIKIS, help="veri/gazebo klasörü")
    ap.add_argument("--kontrolsuz", action="store_true", help="kutular çizilmiş kontrol resimlerini yazma")
    ap.add_argument("--zaman_asimi", type=float, default=300.0, help="bir sahne en fazla kaç saniye sürsün (s)")
    a = ap.parse_args()

    node = Node()
    k = Kaydedici(a.her, not a.kontrolsuz)
    assert node.subscribe(Image, T_GORUNTU, k.on_goruntu), T_GORUNTU
    assert node.subscribe(AnnotatedAxisAligned2DBox_V, T_KUTU, k.on_kutu), T_KUTU

    for irtifa in a.irtifa:
        for egim in a.egim:
            sahne = Y.sahne_adi(irtifa, egim, a.onek)
            klasor = os.path.abspath(os.path.join(a.cikis, sahne))
            for alt in ("images", "labels", "kontrol"):
                os.makedirs(os.path.join(klasor, alt), exist_ok=True)
            with open(os.path.join(klasor, "meta.json"), "w", encoding="utf-8") as f:
                json.dump(Y.meta(irtifa, egim), f, ensure_ascii=False, indent=1)
            if not kamerayi_koy(node, *Y.kamera_pozu(*a.bak, irtifa, egim)):
                print(f"HATA: {MODEL} tasinamadi (Gazebo acik mi, dunya adi {DUNYA} mi?)")
                return 1
            k.sifirla(klasor, a.adet)
            bas = time.time()
            while k.kayit < a.adet and time.time() - bas < a.zaman_asimi:
                time.sleep(0.5)
            print(f"{sahne}: {k.kayit}/{a.adet} goruntu -> {klasor}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
