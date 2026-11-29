"""
Y-5 · VisDrone'dan gerçek görüntü test seti: seçilen sahneleri S-5 biçimine çevirir.

Neden: Y-3'te modeli sadece UAVid'de (50 m, eğik, Avrupa) ölçtük. Y-5 "gerçek görüntüde nasıl?" diye soruyor.
VisDrone-DET val bilgisayarda zaten var (veri/_ham/visdrone) ve eğitimde HİÇ kullanılmadı, yani modelin
görmediği, farklı bir yer ve farklı irtifalar. Burada 3 farklı sahne seçiyoruz:
  0000359: alçak irtifa, eğik, yakın plan kavşak (kampüs terası çekimine en çok benzeyen)
  0000291: orta irtifa, çok kalabalık kavşak (çok sayıda yaya ve motosiklet)
  0000333: yüksek irtifa, neredeyse tepeden (UAVid'e benzeyen)
Her sahneden en fazla 10 resim, sahne içinde eşit aralıklı. Etiketler maske_cevir.py'deki VisDrone
çevirisiyle aynı (yaya/insan -> insan, araba/van/kamyon/otobüs/bisiklet/motosiklet/üç teker -> arac).

Çıktı veri/_visdrone_test/ altına (alt çizgi: depoya girmez, veri_kontrol atlar):
  veri/_visdrone_test/visdrone/s0000359/images|labels  +  veri/_visdrone_test/bolme.json (test = 3 sahne)

Sonra hata analizi aynı araçla:
  python tools/hata_analizi.py --veri veri/_visdrone_test --kart Y-5 --csv sonuclar/y-5_visdrone.csv
  python tools/hata_analizi.py --veri veri/_visdrone_test --kart Y-5 --csv sonuclar/y-5_visdrone.csv --ekle ^
         --model models/droneroute_yoloe.pt --tahmin veri/_visdrone_test/_tahminler_yoloe
Çalıştır:  python tools/visdrone_sahne.py            (--deneme: sahte veriyle kendi kendini dene)
"""
import argparse                                          # komut satırı seçenekleri
import json                                              # bolme.json yazmak için
import os                                                # dosya yolları
import shutil                                            # resim kopyalamak için
import sys                                               # depo kökünü import yoluna eklemek için
import tempfile                                          # --deneme için geçici klasör

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # depo kökü
sys.path.insert(0, KOK)                                  # sahte_veri, drone_yolo bulunsun
sys.path.insert(0, os.path.join(KOK, "tools"))           # maske_cevir bulunsun

import cv2                                               # resim boyunu okumak için

import maske_cevir                                       # VisDrone etiket çevirisi (Y-1'deki ile aynı kural)

SAHNELER = ("0000359", "0000291", "0000333")             # alçak-yakın, kalabalık, yüksek-tepeden
EN_FAZLA = 10                                            # sahne başına en fazla kaç resim
HAM = os.path.join(KOK, "veri", "_ham", "visdrone", "VisDrone2019-DET-val")   # indirilen VisDrone
CIKIS = os.path.join(KOK, "veri", "_visdrone_test")      # test kökü (bolme.json burada)


def sahne_resimleri(ham, sahne, en_fazla=EN_FAZLA):
    """Bir sahnenin resim adlarından eşit aralıklı en fazla 'en_fazla' tanesi (uzantısız, sıralı)."""
    adlar = sorted(d[:-4] for d in os.listdir(os.path.join(ham, "images"))
                   if d.startswith(sahne + "_") and d.endswith(".jpg"))   # bu sahnenin resimleri
    adim = max(1, len(adlar) // en_fazla)                # kaçta bir alınacak
    return adlar[::adim][:en_fazla]                      # eşit aralıklı seçim


def cevir(ham=HAM, cikis=CIKIS, sahneler=SAHNELER, en_fazla=EN_FAZLA):
    """Seçilen sahneleri S-5 klasörlerine yazar, bolme.json'u (test = bu sahneler) oluşturur."""
    if not os.path.isdir(ham):                           # VisDrone indirilmemiş
        raise SystemExit(f"[!] {ham} yok: VisDrone2019-DET-val'i veri/_ham/visdrone altına aç (veri/README.md)")
    test = []                                            # bolme.json'daki test listesi
    for sahne in sahneler:
        ad_klasor = f"visdrone/s{sahne}"                 # ör. visdrone/s0000359
        hedef = os.path.join(cikis, ad_klasor)           # sahnenin klasörü
        os.makedirs(os.path.join(hedef, "images"), exist_ok=True)   # resimler
        os.makedirs(os.path.join(hedef, "labels"), exist_ok=True)   # etiketler
        adlar = sahne_resimleri(ham, sahne, en_fazla)    # seçilen resimler
        nesne = 0                                        # kaç etiket yazıldı
        for ad in adlar:
            kaynak = os.path.join(ham, "images", ad + ".jpg")   # VisDrone resmi
            H, W = cv2.imread(kaynak).shape[:2]          # resim boyu (etiketi 0-1'e ölçeklemek için)
            satirlar = maske_cevir.visdrone_satirlari(os.path.join(ham, "annotations", ad + ".txt"), W, H)
            shutil.copy(kaynak, os.path.join(hedef, "images", ad + ".jpg"))   # resmi kopyala
            with open(os.path.join(hedef, "labels", ad + ".txt"), "w", encoding="utf-8") as f:
                f.write("\n".join(satirlar) + "\n")      # S-5 kutu satırları
            nesne += len(satirlar)
        with open(os.path.join(hedef, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(maske_cevir.VISDRONE_META, f, ensure_ascii=False, indent=1)   # kaynak + lisans
        test.append(ad_klasor)
        print(f"{ad_klasor}: {len(adlar)} resim, {nesne} nesne")
    with open(os.path.join(cikis, "bolme.json"), "w", encoding="utf-8") as f:
        json.dump({"egitim": [], "dogrulama": [], "test": test}, f, ensure_ascii=False, indent=1)   # sadece test
    return test


def deneme():
    """Sahte VisDrone: 2 sahne, birinde 3 resim; en_fazla=2 ile seçim, etiket ve bolme.json doğru mu?"""
    with tempfile.TemporaryDirectory() as tmp:
        ham = os.path.join(tmp, "ham")                   # sahte VisDrone kökü
        os.makedirs(os.path.join(ham, "images")); os.makedirs(os.path.join(ham, "annotations"))
        import numpy as np
        for ad in ("0000001_00001_d_0000001", "0000001_00002_d_0000002", "0000001_00003_d_0000003",
                   "0000002_00001_d_0000001"):
            cv2.imwrite(os.path.join(ham, "images", ad + ".jpg"), np.zeros((100, 200, 3), np.uint8))   # boş resim
            with open(os.path.join(ham, "annotations", ad + ".txt"), "w") as f:
                f.write("10,10,20,10,1,4,0,0\n")         # bir araba (kategori 4)
                f.write("50,50,5,10,1,1,0,0\n")          # bir yaya (kategori 1)
                f.write("0,0,30,30,0,0,0,0\n")           # yok sayılan bölge: atılmalı
        cikis = os.path.join(tmp, "cikis")
        test = cevir(ham, cikis, ("0000001", "0000002"), en_fazla=2)
        assert test == ["visdrone/s0000001", "visdrone/s0000002"], test
        assert len(os.listdir(os.path.join(cikis, "visdrone/s0000001", "images"))) == 2   # 3'ten 2'si seçildi
        with open(os.path.join(cikis, "visdrone/s0000001", "labels", "0000001_00001_d_0000001.txt")) as f:
            sinif = sorted(int(s.split()[0]) for s in f if s.strip())
        assert sinif == [3, 4], sinif                    # araba -> 3 arac, yaya -> 4 insan, yok sayılan atıldı
        with open(os.path.join(cikis, "bolme.json")) as f:
            assert json.load(f)["test"] == test
    print("deneme: sahne seçimi, etiket çevirisi ve bolme.json doğru")


def main():
    ap = argparse.ArgumentParser(description="Y-5: VisDrone sahnelerinden gerçek görüntü test seti")
    ap.add_argument("--sahne", nargs="+", default=list(SAHNELER), help="VisDrone sahne numaraları")
    ap.add_argument("--en-fazla", type=int, default=EN_FAZLA, help="sahne başına en fazla resim")
    ap.add_argument("--deneme", action="store_true", help="sahte veriyle kendi kendini dene")
    args = ap.parse_args()
    if args.deneme:
        deneme(); print("TAMAM"); return
    cevir(sahneler=args.sahne, en_fazla=args.en_fazla)
    print(f"Hazır: {CIKIS}  ->  python tools/hata_analizi.py --veri veri/_visdrone_test --kart Y-5 "
          f"--csv sonuclar/y-5_visdrone.csv")
    print("TAMAM")


if __name__ == "__main__":
    main()
