# Y-5 · Gerçek görüntü testi

İki parça: **(A) VisDrone**, modelin hiç görmediği gerçek drone görüntüleri, hata analizi; **(B) kampüs videosu**, 4 noktalı kalibrasyon ve uçtan uca deneme (çekim yapılınca doldurulacak).

## A. VisDrone: 3 sahne, 2 model

Kaynak: VisDrone2019-DET-val (eğitimde hiç kullanılmadı, `veri/README.md`'deki sebeple). Her sahneden 10 resim, `tools/visdrone_sahne.py`. Etiket çevirisi Y-1 ile aynı: yaya ve diğer insanlar → `insan`; araba, van, kamyon, otobüs, bisiklet, motosiklet, üç teker → `arac`.

| Sahne | Ne | Neye benziyor |
|---|---|---|
| s0000359 | alçak irtifa, eğik, yakın plan kavşak | **kampüs terası çekimi** |
| s0000291 | orta irtifa, çok kalabalık kavşak, çok yaya ve motosiklet | şehir içi teslimat |
| s0000333 | yüksek irtifa, neredeyse tepeden | UAVid, Gazebo'nun tepeden kamerası |

Modeller: `kendi_y2` (Y-2, UAVid'le ince ayar) ve `droneroute_yoloe` (projedeki eski açık sözlük model). Aynı araç (`tools/hata_analizi.py`, IoU ≥ 0.5), sayılar `sonuclar/y-5_visdrone.csv`.

### Sahne başına duyarlılık (yanlış alarm)

| Sahne | kendi_y2 araç | kendi_y2 insan | YOLOE araç | YOLOE insan |
|---|---|---|---|---|
| alçak-yakın (359) | 0.39 (84) | 0.05 (11) | **0.51** (20) | **0.54** (19) |
| kalabalık (291) | 0.20 (180) | 0.02 (29) | 0.26 (16) | 0.19 (33) |
| yüksek-tepeden (333) | **0.62** (73) | **0.25** (99) | 0.03 (0) | 0.00 (0) |
| **Toplam** | 0.36, kesinlik 0.62 | 0.06, kesinlik 0.30 | 0.22, kesinlik 0.90 | 0.19, kesinlik 0.77 |

**Asıl bulgu: iki model birbirinin tersi.** `kendi_y2` yukarıdan bakınca iyi (UAVid'e benzeyen sahne), alçak ve eğik bakınca kötü. YOLOE tam tersi: yerden yakın görünen sahnede iyi, tepeden bakınca neredeyse hiçbir şey bulmuyor. Kampüs çekimi alçak ve eğik olacağı için **bugün kampüs videosunda YOLOE daha uygun**.

### Ne tür nesneleri kaçırıyor? (VisDrone'un kendi kategorileriyle)

| VisDrone kategorisi | adet | kendi_y2 | YOLOE |
|---|---|---|---|
| araba | 835 | 0.55 | 0.33 |
| van | 211 | 0.28 | 0.23 |
| kamyon | 28 | 0.32 | 0.18 |
| otobüs | 20 | 0.35 | 0.30 |
| motosiklet | 285 | 0.02 | 0.00 |
| bisiklet | 63 | 0.00 | 0.00 |
| üç teker (+ tenteli) | 102 | 0.11 | 0.06 |
| yaya | 569 | 0.07 | 0.22 |
| insan (oturan, araçta) | 354 | 0.06 | 0.13 |

(Bu tablo aynı tahmin dosyalarından, VisDrone'un ham etiketlerine bakılarak çıkarıldı; CSV'de yok.)

1. **Yandan görünen insan.** `kendi_y2` 50 m'den neredeyse tepeden bakan UAVid'le eğitildi; insanı birkaç piksellik bir nokta olarak öğrendi. Alçaktan, ayakta ve yandan görünen insanı (yaya geçidindeki insanlar, 30-50 piksel) hiç bulmuyor: 32 pikselden büyük 141 insanın **hiçbiri** bulunmadı. YOLOE'de aynı boydaki insanların %43'ü ve daha büyüklerin hepsi bulundu. Altın kural açısından en tehlikeli eksik bu.
2. **İki teker.** Motosiklet ve bisiklet neredeyse hiç bulunmuyor (iki modelde de). UAVid bunları "clutter" saydığı için `kendi_y2` hiç görmedi; YOLOE'ye verdiğimiz sözlükte de yok (`drone_yolo.CLASSES`'ta `arac` = truck, bus, car, van, excavator). Drone için ikisi de engel. YOLOE'ye "motorcycle", "bicycle" eklemek kolay ama modelin yeniden hazırlanması gerekir (`python drone_yolo.py --model-hazirla`, internet).
3. **Araba iyi, van ve kamyon orta.** `kendi_y2` arabada UAVid'deki gibi (0.55); kutu biçimli büyük araçlarda düşüyor.
4. **Yanlış alarm.** `kendi_y2` yüksek sahnede çok yanlış insan alarmı veriyor (99), YOLOE çok az yanlış alarm veriyor ama çok kaçırıyor.

### Öneriler ve kararlar (Lider, 30 Kasım)

1. **Kampüs denemesinde YOLOE kullanılacak** (karar). `kendi_y2` ile de çalıştırılıp karşılaştırılacak.
2. **Y-4 ikinci ince ayarda alçak ve eğik görüntü şart** (karar, Kerem'e iletildi). Kerem'in planındaki açılar (15/25/40 m, 30/45/60°) tam bu eksiği kapatır; Gazebo'da yandan görünen yürüyen insan ve motosiklet/bisiklet modeli istendi. VisDrone train'i doğrudan eğitime koymak yine sorunlu (bina ve ağaç etiketsiz, `veri/README.md`).
3. **İki modeli birlikte çalıştırmak** (birinin bulduğu engel sayılır): altın kurala uygun, kısa vadede en ucuz çözüm. Süre iki katı. İstenirse ayrı bir kart olarak yapılabilir.
4. **Motosiklet ve bisiklet ayrı sınıf olmayacak, `arac` sayılacak** (karar). YOLOE sözlüğüne eklendi, sonucu aşağıda.

### İki teker YOLOE sözlüğüne eklendi

`drone_yolo.CLASSES`'ta `arac`'a "motorcycle" ve "bicycle" eklendi; model yeniden hazırlandı (`python drone_yolo.py --model-hazirla`; eski sözlüklü model artık açılışta fark edilip kendiliğinden yeniden hazırlanıyor). Aynı 30 resim, CSV'de `droneroute_yoloe_iki_teker`.

| | Eski sözlük | Yeni sözlük |
|---|---|---|
| Motosiklet (285) | 0.00 | **0.14** |
| Bisiklet (63) | 0.00 | 0.05 |
| Üç teker (72) | 0.03 | 0.12 |
| Araç toplam duyarlılık | 0.22 | 0.25 |
| Araç yanlış alarm / kesinlik | 36 / 0.90 | 68 / 0.85 |
| Alçak-yakın sahnede araç (359) | 0.51 | 0.57 |
| Kalabalık sahnede araç (291) | 0.26 | 0.30 |
| İnsan duyarlılık | 0.19 | 0.18 |

İki teker artık en azından bazen bulunuyor; yanlış alarm biraz arttı (altın kurala göre kabul edilebilir), insan neredeyse aynı. Motosiklette %14 hâlâ düşük: kalıcı çözüm Y-4'te Gazebo'daki etiketli iki tekerle kendi modelimizi eğitmek.

## B. Kampüs videosu (çekimden sonra doldurulacak)

Hazırlık bitti:
- `tools/kalibrasyon_sec.py`: videonun ilk karesinde (880x616) yerdeki 4+ noktaya tıkla, metrelerini yaz → `kalibrasyon/<ad>.json` + kontrol için kuşbakışı resim (`veri/_kalibrasyon/`, depoya girmez). 5. bir nokta ölçüm hatasını gösterir.
- Video kareleri artık YOLO'ya büyük hâliyle gidiyor (telefon videosu 1080p/4K), kutular 880x616'ya ölçekleniyor; kalibrasyon aynı kalıyor.

Çekim için:
1. Kampüste izinli ve güvenli bir yer (teras, üst kat penceresi), telefon sabit, 1-2 dakika.
2. Yerde ölçülebilir 4-5 nokta: kaldırım taşı köşesi, park çizgisi, rögar kapağı. İkisi yakında, ikisi uzakta, geniş yayılmış. Aralarındaki mesafeyi metreyle ölç; kamera ayağını (0, 0), ileriyi Y, sağı X al.
3. Çalıştır:
   - `python tools/kalibrasyon_sec.py --video kampus.mp4 --ad kampus`
   - `python drone_vision.py --video kampus.mp4 --yontem yolo --perspektif --kalibrasyon kalibrasyon/kampus.json --3d`
   - aynısı `--model models/kendi_y2.pt --imgsz 1280` ile; ekran kaydı al.
4. Video ve resimler depoya girmez (Drive).
