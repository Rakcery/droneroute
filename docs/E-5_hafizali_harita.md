# E-5 · Hafızalı harita (tasarım)

Yazan: Enes · Durum: ekipçe okundu, kararlar alındı · Dosya: `drone_worldmap.py` (ROS'suz, saf Python)

## 1. Sorun

Planlayıcı (`GridPlanner.update`) her karede sadece kameranın **o an** gördüğünü kullanıyor.
Bina kamera alanından çıkınca "yok" sayılıyor; drone geri dönerken binaya doğru rota çizebilir.
Tersine, kamyonun bıraktığı izleri sonsuza kadar tutarsak harita hayalet duvarlarla dolar.

## 2. Hücre başına ne saklıyoruz?

| Alan | Tip | Anlamı |
|---|---|---|
| `dolu` | bool | en son görüldüğünde engel var mıydı |
| `boy` | float (m) | en son görülen engel boyu (S-1 `height`) |
| `hareketli` | bool | o engel hareketli miydi (kamyon, vinç kolu) |
| `son` | int (kare) | hücre en son hangi karede görüldü; hiç görülmediyse -1 |

## 3. Kurallar

1. **Görülen hücre:** dört alan o karenin algısıyla güncellenir (algı her zaman hafızadan önce gelir).
2. **Görülmeyen, duran engel:** hatırlanır; silinmez. Ancak kamera tekrar görüp boş derse silinir.
3. **Görülmeyen, hareketli engel izi:** `son`'dan `IZ_OMRU = 50` kare sonra silinir (kamyon gitmiştir).
4. **Hiç görülmemiş hücre:** "bilinmiyor"; planlayıcı bugünkü gibi `UNSEEN_PEN` cezası verir (güvenli taraf).

Benzetme: odadan çıkınca dolabın yerini hatırlarsın; kedinin 5 dakika önce durduğu yeri hatırlamazsın.

## 4. Planlayıcıya ne veriyoruz?

`wm.update(raw, height, gorunen, hareketli)` her kare çağrılır; `wm.harita()` şu üçlüyü döner:
`(raw, height, bilinmeyen)` → `raw` ve `height` S-1 biçiminde (28×40), `bilinmeyen` = hiç görülmemiş hücreler.
GridPlanner'ın kendisi değişmez; sadece algının `raw`/`height`'i yerine hafızanınki verilir.

## 5. Ölçütler (test)

- Bina 10 kare görülür, sonra 200 kare kamera dışında kalır → 200. karede hâlâ `raw`'da.
- Kamyon görüş alanından çıkar → izi en geç 50 kare sonra `raw`'dan silinir.
- Kamera boş gördüğü hücreyi hemen siler (hafıza algıyı ezmez).
- D* = A* ve çarpma = 0 testleri hafızalı haritayla da geçer.

## 6. Sözleşme etkisi (v2 önerisi)

S-1'e isteğe bağlı iki alan: `gorunen` (28×40 bool, kamera o karede bu hücreyi gördü mü) ve
`hareketli` (28×40 bool). Yağmur'un algısı bunları zaten hesaplıyor olabilir — **kontrol et**.
Öneri ayrı PR olarak Lider'e gider; kabul edilene kadar prototip sahte veriyle çalışır.

## 7. Ekip kararları

- **İz ömrü saniye cinsinden:** `IZ_OMRU = 2.5` s. Kod şimdilik `KARE_HIZI = 20` Hz ile kareye çeviriyor (50 kare). Kare hızı değişirse süre de değişmesin diye ileride her karenin gerçek zamanı (`header.stamp`) kullanılacak (sözleşme önerisinde).
- **3D için ayrı katman yok:** hücre başına `boy` yeterli; 3D planlayıcı katmanı boydan kendisi çıkarıyor.
