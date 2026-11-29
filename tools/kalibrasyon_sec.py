"""
Y-5 · Kampüs videosu için 4 noktalı zemin kalibrasyonu: kalibrasyon/<ad>.json yazar.

Fikir (belge tarayıcı gibi): eğik çekilmiş zeminde 4 (ya da daha fazla) nokta seç, her birinin yerde
kameranın ayağına göre kaç metre sağda (X) ve kaç metre ileride (Y) olduğunu yaz. Program bundan
"görüntü pikseli -> zemin metresi" dönüşümünü (homografi, drone_yolo.homography_dlt, kendi kodumuz) kurar.

Önemli: noktalar boru hattının karesinde (880x616) seçilir, çünkü drone_vision.py her kareyi bu boya
küçültüyor ve GroundProjector.from_file bunu bekliyor. Bu araç videonun ilk karesini zaten 880x616'ya
küçültüp gösterir; tıkladığın yer doğru koordinata yazılır.

İyi nokta seçimi: dördü bir dikdörtgenin köşeleri gibi geniş yayılsın (hepsi yakında ya da bir çizgi
üstünde olmasın), yerde olsun (duvar, araba üstü değil), metreyle ölçülebilsin (kaldırım taşı köşesi,
park çizgisi, rögar kapağı). En az iki nokta yakında, iki nokta uzakta.

Kullanım:
  python tools/kalibrasyon_sec.py --video kampus.mp4 --ad kampus
      Pencere açılır: noktalara sırayla sol tıkla (geri almak: sağ tık), bitince Enter.
      Sonra terminal her nokta için "X Y" (metre) sorar. kalibrasyon/kampus.json yazılır.
  python tools/kalibrasyon_sec.py --video kampus.mp4 --ad kampus --goruntu "120,560;760,548;610,300;250,310" ^
         --zemin="-6,4;6,4;5,20;-5,20"           (pencere açmadan, noktaları elle ver)
  python tools/kalibrasyon_sec.py --deneme       (pencere açmadan kendi kendini dene)
Sonra:
  python drone_vision.py --video kampus.mp4 --yontem yolo --perspektif --kalibrasyon kalibrasyon/kampus.json
"""
import argparse                                          # komut satırı seçenekleri
import json                                              # kalibrasyon dosyası
import os                                                # dosya yolları
import sys                                               # depo kökünü import yoluna eklemek için

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # depo kökü
sys.path.insert(0, KOK)                                  # drone_yolo bulunsun

import cv2                                               # video okuma, pencere, çizim
import numpy as np                                       # sayı tabloları

import drone_yolo as Y                                   # homography_dlt, apply_h, FRAME_W/H, Camera

EN_AZ = 4                                                # homografi için en az nokta
UYARI_HATA_M = 0.5                                       # geri hesapta bundan büyük hata: ölçüm/tıklama şüpheli


def ilk_kare(video):
    """Videonun ilk karesi, boru hattının boyunda (880x616)."""
    cap = cv2.VideoCapture(video)                        # videoyu aç
    ok, kare = cap.read()                                # ilk kareyi oku
    cap.release()                                        # kapat
    if not ok:
        raise SystemExit(f"[!] {video} okunamadı")
    return cv2.resize(kare, (Y.FRAME_W, Y.FRAME_H))      # drone_vision.Source ile aynı küçültme


def noktalari_tikla(kare):
    """Pencerede sol tık: nokta ekle, sağ tık: sonuncuyu sil, Enter: bitir. [(u, v), ...] döner."""
    noktalar = []                                        # tıklanan noktalar (piksel)

    def fare(olay, x, y, *_):
        if olay == cv2.EVENT_LBUTTONDOWN:
            noktalar.append((x, y))                      # yeni nokta
        elif olay == cv2.EVENT_RBUTTONDOWN and noktalar:
            noktalar.pop()                               # sonuncuyu geri al

    pencere = "kalibrasyon: sol tik nokta, sag tik geri al, Enter bitir"   # OpenCV yazısı ASCII
    cv2.namedWindow(pencere)
    cv2.setMouseCallback(pencere, fare)
    while True:
        goster = kare.copy()                             # her turda temiz kopya
        for i, (u, v) in enumerate(noktalar):
            cv2.circle(goster, (u, v), 5, (0, 0, 255), -1)                       # nokta
            cv2.putText(goster, str(i + 1), (u + 7, v - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)   # sırası
        cv2.imshow(pencere, goster)
        tus = cv2.waitKey(30) & 0xFF                     # klavye
        if tus in (13, 10) and len(noktalar) >= EN_AZ:   # Enter: yeterli nokta varsa bitir
            break
        if tus == 27:                                    # ESC: vazgeç
            cv2.destroyAllWindows()
            raise SystemExit("[i] vazgeçildi")
    cv2.destroyAllWindows()
    return noktalar


def metreleri_sor(n):
    """Terminalden her nokta için 'X Y' (metre) okur."""
    print("Her nokta için zemindeki yerini yaz: X (sağa +, sola -) ve Y (ileri), metre, kamera ayağı (0, 0).")
    zemin = []
    for i in range(n):
        while True:
            yazi = input(f"  nokta {i + 1}: X Y = ").replace(",", " ").split()   # "−6 4" ya da "-6,4"
            try:
                zemin.append((float(yazi[0]), float(yazi[1])))   # iki sayı
                break
            except (ValueError, IndexError):
                print("    iki sayı yaz, ör: -6 4")
    return zemin


def cift_oku(yazi):
    """'120,560;760,548' -> [(120.0, 560.0), (760.0, 548.0)]"""
    return [tuple(float(v) for v in p.split(",")) for p in yazi.split(";") if p.strip()]


def kontrol(goruntu, zemin):
    """
    Homografiyi kurar ve geri hesaplar: her pikselin zemine inince ölçülen metreden ne kadar saptığı.
    4 noktada hata hep ~0 çıkar (4 nokta homografiyi tam belirler); 5+ noktada hata ölçüm/tıklama kalitesini gösterir.
    """
    H = Y.homography_dlt(goruntu, zemin)                 # piksel -> metre (kendi kodumuz)
    tahmin = Y.apply_h(H, goruntu)                       # tıklanan pikseller zemine
    hata = np.linalg.norm(tahmin - np.asarray(zemin, float), axis=1)   # her noktada sapma (m)
    return H, hata


def kaydet(goruntu, zemin, yol):
    """kalibrasyon JSON'u (GroundProjector.from_file biçimi) yazar."""
    os.makedirs(os.path.dirname(yol) or ".", exist_ok=True)   # klasör yoksa aç
    with open(yol, "w", encoding="utf-8") as f:
        json.dump({"goruntu": [[round(u, 1), round(v, 1)] for u, v in goruntu],
                   "zemin": [[round(x, 3), round(y, 3)] for x, y in zemin]}, f, ensure_ascii=False, indent=1)


def kus_bakisi(kare, H, yol):
    """Kontrol resmi: kareyi bu kalibrasyonla zemine ser. Yol çizgileri düz ve paralelse kalibrasyon iyidir."""
    s = Y.CELL_PX / Y.CELL_M                             # metre -> kuşbakışı piksel (grid ile aynı ölçek)
    G = np.array([[s, 0, Y.FRAME_W / 2], [0, -s, Y.FRAME_H], [0, 0, 1]])   # zemin -> kuşbakışı resim
    cv2.imwrite(yol, cv2.warpPerspective(kare, G @ H, (Y.FRAME_W, Y.FRAME_H)))


def deneme():
    """Bilinen bir kameradan noktalar üret: dosyaya yaz, GroundProjector okusun, aynı homografi çıksın."""
    import tempfile
    cam = Y.Camera(12.0, 30.0, 70.0)                      # 12 m'lik terasta, 30 derece aşağı bakan telefon
    zemin = [(-6.0, 15.0), (6.0, 15.0), (5.0, 35.0), (-5.0, 35.0), (0.0, 22.0)]   # 5 nokta (biri ortada)
    px, _ = cam.project(np.c_[np.asarray(zemin), np.zeros(len(zemin))])           # kameradaki pikselleri
    H, hata = kontrol(px, zemin)
    assert hata.max() < 1e-6, hata                       # gürültüsüz noktalarda geri hesap birebir
    gurultulu = px + np.random.default_rng(0).normal(0, 2.0, px.shape)   # 2 piksellik tıklama hatası
    _, hata2 = kontrol(gurultulu, zemin)
    assert 0 < hata2.max() < UYARI_HATA_M, hata2         # küçük tıklama hatası küçük metre hatası
    with tempfile.TemporaryDirectory() as tmp:
        yol = os.path.join(tmp, "k.json")
        kaydet(px, zemin, yol)
        gp = Y.GroundProjector.from_file(yol, cam)       # boru hattının okuyacağı gibi oku
        geri = gp.to_ground(px)                          # pikseller zemine
        assert np.abs(geri - np.asarray(zemin)).max() < 0.05, geri   # JSON'daki yuvarlama payı içinde
        kare = np.full((Y.FRAME_H, Y.FRAME_W, 3), 90, np.uint8)
        kus_bakisi(kare, H, os.path.join(tmp, "kus.png"))
        assert os.path.exists(os.path.join(tmp, "kus.png"))
    print(f"deneme: 5 nokta, geri hesap hatası 0; 2 px tıklama hatası -> en fazla {hata2.max():.2f} m; "
          f"GroundProjector dosyayı aynı okudu")


def main():
    ap = argparse.ArgumentParser(description="Y-5: kampüs videosu için 4+ noktalı zemin kalibrasyonu")
    ap.add_argument("--video", help="video (ilk karesi kullanılır)")
    ap.add_argument("--ad", default="kampus", help="kalibrasyon/<ad>.json")
    ap.add_argument("--goruntu", help="pencere açmadan pikseller: 'u,v;u,v;...' (880x616 karede)")
    ap.add_argument("--zemin", help="pencere açmadan metreler: --zemin=\"x,y;x,y\" (eşittirle: eksiyle başlayabilir)")
    ap.add_argument("--deneme", action="store_true", help="kendi kendini dene")
    args = ap.parse_args()
    if args.deneme:
        deneme(); print("TAMAM"); return
    if not args.video:
        ap.error("--video ver (ya da --deneme)")
    kare = ilk_kare(args.video)                          # 880x616 ilk kare
    goruntu = cift_oku(args.goruntu) if args.goruntu else noktalari_tikla(kare)
    zemin = cift_oku(args.zemin) if args.zemin else metreleri_sor(len(goruntu))
    if len(goruntu) != len(zemin) or len(goruntu) < EN_AZ:
        raise SystemExit(f"[!] en az {EN_AZ} nokta ve her pikselin bir metresi olmalı ({len(goruntu)} / {len(zemin)})")
    H, hata = kontrol(goruntu, zemin)
    for i, e in enumerate(hata):
        print(f"  nokta {i + 1}: geri hesap hatası {e:.2f} m" + ("   <- ölçümü/tıklamayı kontrol et" if e > UYARI_HATA_M else ""))
    if len(goruntu) == EN_AZ:
        print("  (4 noktada hata hep ~0 çıkar; kontrol için 5. bir nokta eklemek iyi olur)")
    yol = os.path.join(KOK, "kalibrasyon", args.ad + ".json")
    kaydet(goruntu, zemin, yol)
    kus = os.path.join(KOK, "veri", "_kalibrasyon", args.ad + "_kusbakisi.png")   # resim depoya girmez (veri/*/)
    os.makedirs(os.path.dirname(kus), exist_ok=True)
    kus_bakisi(kare, H, kus)
    print(f"Yazıldı: {yol}\nKontrol resmi: {kus} (yol çizgileri düz ve paralel mi?)")
    print("TAMAM")


if __name__ == "__main__":
    main()
