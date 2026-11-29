"""S-1 v1.1 moving_now testi: algı "şu an hareket eden engelin hücrelerini" doğru veriyor mu?
Çalıştır: python tests/test_moving_now.py  (yarım dakika kadar sürer)"""
import os, sys, random, math
os.environ["SDL_VIDEODRIVER"] = "dummy"; os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"   # pencere açılmasın
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))       # depo kökünü bul
import cv2                                                    # şekil çizmek için
import numpy as np                                            # diziler
import drone_vision as V                                      # algı + sahte sahne

SEEDS = range(3)                                              # kaç farklı sahne
FRAMES = 300                                                  # sahne başına kaç kare
ISINMA = 100                                                  # ilk kareler sayılmaz: sabit harita ve izler otursun


def hareketli_gercek(sc):
    """Sahnede şu an hareket eden şeylerin (kamyon, vinç kolu + karşı ağırlık, kuş) hücreleri: doğru cevap.
    render() ile aynı çizim, ama sadece hareketliler; render'dan ÖNCE çağrılmalı (o karenin konumu)."""
    m = np.zeros((V.FRAME_H, V.FRAME_W), np.uint8)            # boş maske
    tx, ty = sc.road_x, int(sc.truck_y)                       # kamyonun merkezi
    cv2.rectangle(m, (tx - 13, ty - 26), (tx + 13, ty + 26), 255, -1)   # kamyon
    mx, my = sc.crane_mast                                    # vinç kulesi (kendisi sabit, sayılmaz)
    a = sc.crane_angle                                        # kolun açısı
    tip = (int(mx + math.cos(a) * sc.crane_len), int(my + math.sin(a) * sc.crane_len))   # kolun ucu
    back = (int(mx - math.cos(a) * 55), int(my - math.sin(a) * 55))                      # karşı ağırlık
    cv2.line(m, back, tip, 255, 12)                           # dönen kol
    cv2.rectangle(m, (back[0] - 12, back[1] - 12), (back[0] + 12, back[1] + 12), 255, -1)   # karşı ağırlık
    cv2.circle(m, (int(sc.bird[0]), int(sc.bird[1])), 12, 255, -1)                         # kuş
    hucre = V.ObstacleDetector.to_cells(m)                    # algıyla aynı kuralla hücreye çevir
    dokunan = m.reshape(V.ROWS, V.CELL_PX, V.COLS, V.CELL_PX).max(axis=(1, 3)) > 0   # tek pikseli bile değen hücreler
    return hucre, dokunan


tp = fp = fn = 0                                              # doğru işaret, yanlış işaret, kaçırılan
sabit_yanlis = 0                                              # hiçbir hareketliye yakın olmayan sabit hücre işaretlendi mi
for seed in SEEDS:
    random.seed(seed)                                         # tekrarlanabilir sahne
    sc = V.SimScene(seed)                                     # sahte şantiye sahnesi
    det = V.ObstacleDetector("renk")                          # en hızlı algılayıcı (test için yeterli)
    det.calibrate(sc.background())                            # boş zemini öğret
    perc = V.Perception(det)                                  # sadece algı (planlama yok)
    for f in range(FRAMES):
        gm, dokunan = hareketli_gercek(sc)                    # bu karenin doğru cevabı
        frame, gt = sc.render(); sc.step()                    # kareyi çiz, sahneyi ilerlet
        raw, _ = perc.process(frame)                          # algı
        mn = perc.moving_now                                  # test ettiğimiz alan
        assert mn.shape == (V.ROWS, V.COLS) and mn.dtype == bool   # sözleşme: 28x40 bool
        assert not (mn & ~raw).any(), "moving_now dolu olmayan hücre içeriyor"   # sözleşme: raw'ın alt kümesi
        if f < ISINMA:
            continue
        tp += int((mn & gm).sum())
        fp += int((mn & ~gm).sum())
        fn += int((gm & ~mn).sum())
        yakin = cv2.dilate(dokunan.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0   # hareketlinin değdiği hücre + 1 çevresi
        sabit_yanlis += int((mn & ~yakin).sum())              # bundan uzaktaki işaret = sabit engeli hareketli sanmak

kes, duy = tp / max(tp + fp, 1), tp / max(tp + fn, 1)
print(f"moving_now: kesinlik={kes:.3f} duyarlilik={duy:.3f} (dogru={tp} yanlis={fp} kacan={fn}) "
      f"sabit_engel_hareketli_sanildi={sabit_yanlis} hucre")
assert kes > 0.80, "moving_now çok fazla yanlış hücre işaretliyor"
assert duy > 0.70, "moving_now hareketli engellerin çoğunu kaçırıyor"
assert sabit_yanlis == 0, "sabit bir engel hareketli sanıldı"

# Sahte veri (S-1): sahte_moving_now kamyonun hücreleri olmalı (sözleşmedeki tarif)
import sahte_veri as S
for k in (0, 7, 30):
    raw, _, _, _ = S.sahte_algi(k)
    mn = S.sahte_moving_now(k)
    assert mn.dtype == bool and mn.shape == (V.ROWS, V.COLS)
    assert (mn == (raw & (np.arange(V.COLS) >= 30) & (np.arange(V.COLS) <= 31))).all()
print("TAMAM")
