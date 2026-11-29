# E-6 · SIPP okuma özeti (1 sayfa)

Yazan: Enes · Kaynak: M. Phillips, M. Likhachev, "SIPP: Safe Interval Path Planning for Dynamic Environments", ICRA 2011

## 1. Sorun

Hareketli engellerin (kamyon, vinç kolu) **gelecekte nerede olacağı** biliniyorsa, en iyi rota bazen dolanmak değil **beklemektir**.
Zamanı da hesaba katan en basit yol, her (hücre, kare) çiftini ayrı düğüm saymaktır. Ama bu çok büyür:
40 × 28 hücre × 100 kare = 112.000 düğüm, üstelik "kaç kare ileriye bakayım" sınırı keyfidir.

## 2. Fikir: güvenli aralık (safe interval)

Bir hücrenin **güvenli aralığı**, o hücrenin hiç engel görmediği, kesintisiz en uzun zaman dilimidir.
Örnek: kamyon 5. karede gelip 9. karede gidiyorsa hücrenin iki aralığı vardır: `[0, 5)` ve `[9, ∞)`.
Arama düğümü artık **(hücre, aralık)** çiftidir. Hücre başına genelde 1-3 aralık olduğu için düğüm sayısı neredeyse A* kadardır.

## 3. Algoritma (A*'tan farkı)

- Her düğüm için `g` = o düğüme **en erken varış zamanı** (A*'taki "maliyet" yerine).
- Komşuya geçerken: komşunun her güvenli aralığı için, mevcut aralığın içinde **gerekirse bekleyip** komşuya en erken ne zaman girilebileceği hesaplanır. Varış o aralığın içinde değilse o aralık atlanır.
- Sezgisel (heuristic) A*'taki gibi: kalan mesafe / en yüksek hız. Öncelik kuyruğu, kapalı liste aynı.
- Makaleye göre: bekleme serbestse ve engellerin gelecek yolları biliniyorsa, zaman-genişletilmiş ızgaradaki A* ile **aynı en kısa süreyi** bulur (optimal ve tam), ama çok daha az düğüm açar.

## 4. Bizim projeye uyumu

| Konu | Durum |
|---|---|
| Gelecek bilgisi | `moving_tti` (kaç kare sonra gelir) var; ne zaman **gideceği** yok → güvenli taraf: tahmin ufku (`HORIZON` = 20 kare) boyunca dolu say. **kontrol et:** takipçi hız ve boyu veriyorsa çıkış zamanı hesaplanabilir. |
| Bekleme | Drone havada asılı kalabiliyor → bekleme serbest varsayımı tutuyor. |
| Güvenlik payı | Aralıklar paylı (`inflate`) ızgaradan çıkarılmalı; "çarpma = 0" kuralı aynen geçerli. |
| Artımlılık | SIPP artımlı değil: her karede sıfırdan arar. D* Lite sadece değişen hücreleri günceller. Küçük ızgarada sorun olmayabilir — ölçülecek. |
| Duran engeller | Hiç aralığı olmayan hücre = duvar; tek aralığı `[0, ∞)` olan hücre = boş. Duran dünyada SIPP = A*. |

## 5. Plan

1. `drone_sipp.py`: güvenli aralıkları çıkaran fonksiyon + SIPP araması (kütüphanesiz).
2. `tests/test_sipp.py`: (a) hareketli engel yokken SIPP = A* süresi, (b) çarpma = 0 (her adımda drone'un hücresi o anda boş), (c) kamyonun yolu kestiği küçük sahnede D* Lite ile karşılaştırma: varış süresi, yol uzunluğu, bekleme, açılan düğüm, ms → `sonuclar/e-6_sipp.csv`.
3. Karşılaştırma tablosu Lider'e.
