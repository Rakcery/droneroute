# Y-3 · Algılama hata analizi

Model: `kendi_y2.pt` (Y-2 ince ayar, yolo11n-seg, 1280 px). Test seti: UAVid seq17, seq19, seq36 (30 resim, eğitimde hiç görülmedi), eğik kamera, ~50 m.
Araç: `python tools/hata_analizi.py` → `sonuclar/y-3_hata.csv`, `veri/algi_ozet.json`, örnekler `veri/_hata_ornekleri/` (depoya girmez).

Nesne nesne analiz (IoU ≥ 0.5) **araç ve insan** için. Bina ve ağaç UAVid'de bitişik bölgeler hâlinde etiketli, model ise tek tek buluyor; kutu eşleme orada yanıltır. Onların alan bazlı sonucu Y-2'de (bina duyarlılık 0.91, ağaç 0.74).

## 1. Sınıf başına

| Sınıf | Gerçek nesne | Bulundu | Duyarlılık | Yanlış alarm | Kesinlik |
|---|---|---|---|---|---|
| araç | 247 | 135 | 0.55 | 72 | 0.65 |
| insan | 57 | 7 | 0.12 | 8 | 0.47 |

Araç duyarlılığı nesne bazında 0.55, alan bazında 0.73 (Y-2): büyük araçlar bulunuyor, küçükler kaçıyor. Kesinlik gerçekte bundan yüksek (bkz. §4: "yanlış alarm"ların bir kısmı etiketlenmemiş gerçek araç, bir kısmı da kutusu biraz kaymış ama aslında bulunmuş araç/insan). Eşleme eşiği IoU 0.3'e indirilince duyarlılık araçta 0.57, insanda 0.14; kesinlik 0.68 ve 0.53 oluyor.

Not: Sayılar `sonuclar/y-3_hata.csv` ve `veri/algi_ozet.json` ile aynı koşudan (Yağmur'un bilgisayarı, CPU). Başka bir makinede tahminler çok az farklı çıkabiliyor: duyarlılık ve tüm etken tabloları aynı kalıyor, yanlış alarm sayısı ve kesinlik birkaç puan oynayabiliyor.

## 2. Asıl etken: boy

| Boy (4K piksel, √alan) | Modelin gözünde (1280'e küçültülmüş) | araç | insan |
|---|---|---|---|
| 0-16 | 0-5 px | 0.00 (5) | 0.00 (18) |
| 16-24 | 5-8 px | 0.00 (32) | 0.10 (10) |
| 24-32 | 8-11 px | 0.12 (17) | 0.25 (12) |
| 32-48 | 11-16 px | 0.36 (33) | 0.30 (10) |
| 48-64 | 16-21 px | 0.59 (34) | 0.00 (4) |
| 64-96 | 21-32 px | 0.73 (60) | 0.00 (1) |
| 96+ | 32+ px | 0.86 (66) | 0.00 (2) |

(parantez içi: o aralıktaki nesne sayısı)

**Sonuç:** 4K resimde ~48 pikselden (modelin gözünde ~16 piksel) küçük nesnelerin yarısından azı bulunuyor. Test setindeki insanların %70'i 32 pikselin altında; insan duyarlılığının 0.12'de kalmasının ana sebebi bu. 48 px üstündeki insan sayısı (7) yorum yapmaya yetmiyor.

## 3. Diğer etkenler

| Etken | Grup | Duyarlılık (araç + insan) |
|---|---|---|
| uzaklık | yakın (resmin alt üçte biri) | 0.71 (51) |
| uzaklık | orta | 0.48 (124) |
| uzaklık | uzak (üst üçte bir) | 0.36 (129) |
| keskinlik | bulanık | 0.48 (100) |
| keskinlik | orta | 0.48 (104) |
| keskinlik | keskin | 0.44 (100) |
| kadraj | kesik (kenara değiyor) | 0.45 (11) |
| kadraj | tam | 0.47 (293) |

- **Uzaklık** etkili, ama büyük ölçüde boyun başka bir yüzü: eğik kamerada uzaktaki nesne küçük görünüyor.
- **Bulanıklık** belirgin bir etken değil (0.44-0.48). Not: keskinlik ilk denemede nesnenin kendi kutusunda ölçülmüştü ve minik kutular yapay olarak "keskin" çıkıyordu (keskin 0.24 gibi yanıltıcı bir sonuç). Şimdi her nesne için aynı boy (96x96) pencerede ölçülüyor.
- **Kadrajdan kesik** olmak fark yaratmıyor (az örnek: 11).

## 4. Hata örnekleri (28 örnek, `veri/_hata_ornekleri/`)

| # | Tür | Sınıf | Gözlem | Sebep grubu |
|---|---|---|---|---|
| 00-04 | kaçırıldı | araç | 16-28 px, uzakta park etmiş araçlar | çok küçük / uzak |
| 05 | kaçırıldı | araç | 58 px, gölgede koyu araç | gölge |
| 06 | kaçırıldı | araç | 90 px, çatının yanında, kısmen örtülü | kısmen görünür |
| 07, 08, 10 | kaçırıldı | insan | 20-29 px, açık zeminde net görünen yürüyen insan | çok küçük |
| 09, 12 | kaçırıldı | insan | şezlongda uzanmış insanlar | alışılmadık duruş |
| 11 | kaçırıldı | insan | 17 px, motosiklet üstünde | çok küçük + başka nesneyle iç içe |
| 13 | kaçırıldı | insan | 167 px kutu, içinde insan görünmüyor | etiket hatası (UAVid) |
| 14 | yanlış alarm | araç | mavi branda / çadır | benzer görünüm |
| 15 | yanlış alarm | araç | terasta masa-sandalye (bahçe mobilyası) | benzer görünüm |
| 16 | yanlış alarm | araç | bahçede yuvarlak şişme havuz | benzer görünüm |
| 17 | yanlış alarm | araç | resmin kenarında koyu bir otomobil; UAVid "alçak bitki" etiketlemiş | etiketsiz gerçek nesne |
| 18 | yanlış alarm | araç | park etmiş araç, etiketli; kutu kaymış (IoU < 0.5) | kutu uyuşmazlığı (aslında bulundu) |
| 19 | yanlış alarm | araç | garaj önünde kısmen görünen araç; kutu fazla geniş | kutu uyuşmazlığı (aslında bulundu) |
| 20 | yanlış alarm | araç | motosiklet + insan kümesi | UAVid'de sınıfı yok (clutter) |
| 21 | yanlış alarm | insan | yolda yürüyen insan, etiketli; kutu tutmadı | kutu uyuşmazlığı (aslında bulundu) |
| 22, 25 | yanlış alarm | insan | yolda siyah-beyaz yol işareti (aynı yer, iki kare) | benzer görünüm |
| 23, 26 | yanlış alarm | insan | çimde uzanmış insan gibi görünüyor; etiket "alçak bitki" (aynı yer, iki kare) | büyük olasılıkla etiketsiz gerçek nesne |
| 24 | yanlış alarm | insan | yukarıdan direk / lamba ve gölgesi | benzer görünüm (direk sınıfı yok) |
| 27 | yanlış alarm | insan | kaldırımda küçük koyu nesne; insan mı, bariyer mi seçilemiyor | belirsiz |

Gruplanmış: **kaçırılanlar** (14): çok küçük/uzak 9, alışılmadık duruş 2, gölge 1, kısmen görünür 1, etiket hatası 1. **Yanlış alarmlar** (14): benzer görünüm 6, etiketsiz gerçek nesne 3, kutu uyuşmazlığı 3, sınıfı olmayan nesne (motosiklet) 1, belirsiz 1. Yanlış alarm örnekleri tek tek UAVid maskesiyle karşılaştırılarak kontrol edildi.

Yani yanlış alarmların bir kısmı aslında doğru; ölçtüğümüz kesinlik gerçeğinden düşük. Planlama açısından "benzer görünüm" yanlış alarmları zararsız (drone gereksiz dolaşır), ama altın kuralımıza göre asıl sorun küçük nesneleri kaçırmak.

## 5. Enes'e özet (`veri/algi_ozet.json`)

- **En küçük güvenilir nesne:** 4K resimde ~48 px (√alan), modelin gözünde ~16 px. UAVid'in ~50 m eğik çekiminde yaklaşık **3.2 m** (aynı resimdeki araçlar 4.5 m sayılarak; yaklaşık bir değer, kesin ölçek için kalibrasyon lazım, Y-5).
- **Konum hatası:** bulunan nesnelerde kutu kenarı medyan 0.33 m, %95'te 1.04 m kayıyor. Gazebo hücresi 2 m olduğuna göre **1 hücre güvenlik payı yeterli** (bugünkü değer).
- **Ama:** pay sadece *bulunan* nesneyi korur. 3 m'den küçük olup hiç bulunmayan nesneye (insan ~0.5 m, direk, tabela) pay işe yaramaz. Alçak uçuşta (5-10 m) bunlar için ayrı bir kural gerekir: ör. insan olabilecek bölgelerde (kaldırım, meydan) en alçak katmanı kapatmak ya da bu nesneleri boy aralığına göre "bilinmiyor = sonsuz" saymak. Enes ve Lider'le konuşulacak.

## 6. Ne yapılabilir? (öneriler)

1. **Parçalı tahmin (tiling):** 4K resmi 1280'lik 6 parçaya bölüp her birini ayrı tahmin etmek. **Denendi, sonuç §7'de:** küçük nesneler beklendiği gibi daha çok bulunuyor ama yanlış alarm 3 katına çıkıyor; tek başına bedava bir kazanç değil.
2. **Daha çok insan örneği:** pilot sette 5495 insan var ama çoğu çok küçük. Daha alçaktan çekilmiş veri (kampüs çekimleri, Y-5; Gazebo, Y-4).
3. **Etiket temizliği:** test setindeki etiketsiz gerçek araçlar/insanlar ölçümü bozuyor; Y-4'te Gazebo'nun otomatik etiketleri bu sorunu taşımaz.
4. **Direk / motosiklet sınıfı** (açık konu, `veri/README.md`).

## 7. Parçalı tahmin denemesi (§6.1, Lider'in isteği)

Aynı model (`kendi_y2`, 1280), aynı 30 test resmi. Parçalı: 4K resim yatayda 3, dikeyde 2 parçaya bölündü (komşular %20 biniyor), her parçaya ve bir kez de resmin tamamına bakıldı (büyük nesneler bölünmesin), aynı nesnenin kopyaları elendi (`drone_yolo.yolo_tahmin`, `ayni_nesneleri_ele`). Sayılar `sonuclar/y-3_parcali.csv`; parçasız satırlar `y-3_hata.csv` ile aynı koşu.

| | Araç duyarlılık | Araç yanlış alarm | Araç kesinlik | İnsan duyarlılık | İnsan yanlış alarm |
|---|---|---|---|---|---|
| Bütün resim (Y-3) | 0.55 | 72 | 0.65 | 0.12 | 8 |
| 6 parça + bütün resim | **0.62** | **215** | **0.42** | **0.23** | 17 |

Boya göre duyarlılık (adet Y-3 §2'deki gibi):

| Boy (4K piksel, √alan) | araç: bütün → parçalı | insan: bütün → parçalı |
|---|---|---|
| 0-16 | 0.00 → 0.20 (5) | 0.00 → 0.17 (18) |
| 16-24 | 0.00 → 0.16 (32) | 0.10 → 0.20 (10) |
| 24-32 | 0.12 → 0.24 (17) | 0.25 → 0.42 (12) |
| 32-48 | 0.36 → **0.55** (33) | 0.30 → 0.30 (10) |
| 48-64 | 0.59 → 0.74 (34) | 0.00 → 0.00 (4) |
| 64-96 | 0.73 → 0.73 (60) | 0.00 → 0.00 (1) |
| 96+ | 0.86 → 0.85 (66) | 0.00 → 0.00 (2) |

- **Beklenen oldu:** küçük nesneler daha çok bulunuyor. Araçta "yarısından fazlası bulunur" eşiği 48 pikselden **32 piksele** iniyor; insan duyarlılığı neredeyse iki katı (ama 57 insanın 13'ü, sayı az).
- **Bedeli:** yanlış alarm 72'den 215'e. Bir kısmına baktık: birkaçı etiketlenmemiş gerçek araç, çoğu branda, kaydırak, tabela, bahçe eşyası. Sebep: model bütün resim üzerinde eğitildi, nesneleri hep küçük gördü; parçada 3 kat büyük görünen şeylerde şaşırıyor. Aynı yanlış alarm düzeyinde (güven eşiğini yükseltince) parçalı tahminin araç duyarlılığı bütün resimden iyi değil.
- **Süre:** her resme 7 kez bakılıyor, CPU'da ~3 kat yavaş.
- **Karar önerisi:** seçenek olarak kalsın, varsayılan kapalı (`--parca 3x2`). Altın kurala göre (kaçırmak daha kötü) küçük nesnenin önemli olduğu alçak uçuşta açılabilir; planlama yanlış alarmı "gereksiz dolaşma" olarak öder. Asıl çözüm Y-4'te: ikinci ince ayarda eğitim resimlerini de parçalara bölmek, model nesneleri o boyda da görsün. Sonra bu tablo yeniden ölçülür.
- Projede kullanmak: `python drone_vision.py --video ... --yontem yolo --model models/kendi_y2.pt --imgsz 1280 --parca 3x2`. Video kareleri artık YOLO'ya küçültülmeden gidiyor (eskiden 880x616'ya küçültülüp öyle bakılıyordu; parçalı tahmin o küçük karede anlamsızdı).
