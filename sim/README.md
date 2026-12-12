# sim: PX4 + Gazebo simülasyonu (K-2, K-3, K-4)

**Yalnızca simülasyon (SITL).** Buradaki hiçbir şey gerçek bir drone'a bağlanmak için değildir. Gerçek uçuş konusu Lider'in L-9 araştırmasıdır (SHGM kuralları, danışman onayı).

Kurulum: [KURULUM_WSL.md](../KURULUM_WSL.md) adım 5 ve 6. Sürümler sabit: PX4 `v1.18.0`, px4_msgs `v1.18.0`, Micro XRCE-DDS Agent `v2.4.3`, Gazebo Harmonic.

PX4'ü hep `px4sim` ile başlat (adım 5): ROS kütüphaneleri olmadan, takip kamerası kapalı, `santiye` dünyasıyla. `px4sim default` boş dünyayı açar.

## Dosyalar

| Dosya | Ne yapar |
|---|---|
| `scripts/kalk_bekle_in.py` | K-2. ROS 2 düğümü: 1 s setpoint ısınması → offboard + arm → 5 m'ye tırman → varınca 10 s bekle → in |
| `worlds/santiye.sdf` | K-3. Şantiye dünyası: bina, depo, ağaç, kamyon, vinç, insan, bisiklet + sabit gözlem kamerası (S-4 kamera v1) |
| `../launch/gazebo.launch.py` | K-3. Köprü (kamera + saat) + algılama + planlama + görsel, Gazebo saatiyle. K-4: `ucus:=true` ile px4_bridge |
| `../droneroute_ros/px4_bridge_node.py` | K-4. Planlayıcı (ENU) ↔ PX4 (NED): `/px4/pose`, `/safety/state`, 20 Hz hedef nokta |
| `../droneroute_ros/guvenlik.py` | K-4. Güvenlik bekçisi (NORMAL / BEKLE / EVE_DON), ROS'suz |

# K-2: kalk, bekle, in

## Çalıştır

Her biri ayrı Ubuntu 24.04 penceresinde, hepsi açık kalır:

```bash
px4sim default                                     # 1: simülasyon (pxh> gelene kadar bekle)
```
```bash
MicroXRCEAgent udp4 -p 8888                        # 2: PX4 <-> ROS 2 köprüsü
```
```bash
source ~/ros2_ws/install/setup.bash                # 3: bizim kod
python3 <PROJE_YOLU>/sim/scripts/kalk_bekle_in.py
```

`<PROJE_YOLU>`: kurulum rehberi adım 3'teki `wslpath` çıktısı.

İsteğe bağlı, irtifayı izlemek için 4. pencere:

```bash
ros2 topic echo /fmu/out/vehicle_local_position_v1 --field z   # havadayken ~ -5.0 (NED)
```

## Beklenen çıktı

Pencere 3:

```
[INFO] [...] [kalk_bekle_in]: offboard + arm gonderildi
[INFO] [...] [kalk_bekle_in]: 5 m'ye varildi, 10 s bekleniyor
[INFO] [...] [kalk_bekle_in]: inis gonderildi
```

Pencere 1: `Armed by external command` → `Takeoff detected` → `Landing detected` → `Disarmed by landing`.

`Disarmed by landing` görününce pencere 3'te Ctrl+C. Sıra önemli: Python önce kapanırsa PX4 offboard sinyalini kaybeder ve kendi güvenlik moduna geçer.

## Nasıl çalışıyor

- **Kalp atışı:** `OffboardControlMode` + `TrajectorySetpoint` her tikte, 20 Hz (PX4 en az 2 Hz ister). Offboard'a geçmeden önce 1 s boyunca akması gerekir, yoksa PX4 geçişi reddeder.
- **NED:** PX4'te z aşağı pozitif. 5 m yukarı = `z = -5`. Haritamız ENU (S-4), dönüşüm K-4'te `codec.py`'de.
- **Varış:** `|z - (-5)| < 0.3 m` olunca 10 s sayılmaya başlar. Tırmanma süresi tahmin edilmez, ölçülür. Konum mesajı gelmeden `z = nan`; `nan` ile her karşılaştırma `False` olduğundan bilinmeyen konum asla "vardı" sayılmaz.
- **Komutlar bir kez gider:** offboard + arm ve iniş `==` ile tek bir tikte gönderilir. Setpoint ise her tikte.

## Kullanılan topic'ler (Sözleşme S-4, v1.2)

| Yön | Topic |
|---|---|
| biz → PX4 | `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command` |
| PX4 → biz | `/fmu/out/vehicle_local_position_v1` |

Adlar PX4 sürümüyle değişir. Sürüm değişirse `ros2 topic list -t` ile yeniden bak.

## Bilinen kısıtlar

- `param set NAV_DLL_ACT 0` gerekli (yer istasyonu olmadan kalkış). **Yalnızca simülasyon.**
- Yön (yaw) verilmiyor; drone burnunu kuzeye (yaw = 0) çevirir.
- Python kapanırsa ya da donarsa drone'u PX4'ün kendi güvenlik davranışı yönetir. Bizim güvenlik bekçisi (`BEKLE` / `EVE_DON`) K-4'te gelecek.

## Ölçümler

`sonuclar/k-2_ilk-ucus.csv` (S-6): odometri hızı, tırmanma süresi, bekleme süresi.

# K-3: şantiye dünyası ve gözlem kamerası

## Çalıştır

```bash
px4sim                                             # 1: PX4 + Gazebo, santiye dünyası
```
```bash
ros2 launch droneroute gazebo.launch.py            # 2: köprü + algılama + planlama + görsel
```

Pencere 2'de görsel açılır: Gazebo kamerasının görüntüsü üstünde engeller (kırmızı), güvenlik payı (turuncu), hareketli engel tahmini (mor) ve rota. Ayarlar: `yontem` (varsayılan `kenar`), `hucre_m` (2.0), `tahmin`, `uc_boyut`, `pay`, `goster`.

Kamera görüntüsünü Gazebo'da görmek için: sağ üst ⋮ → `Image Display` → `/santiye/kamera`.

## Gözlem kamerası (S-4 kamera v1)

| Ayar | Değer |
|---|---|
| Konum | kalkış noktasına göre (37, 1, 46) m. Kalkış = Gazebo orijini |
| Yön | tam aşağı; görüntünün üstü kuzey, sağı doğu (`pose` açıları 0, 1.5708, 1.5708) |
| Görüntü | 880 × 616 piksel, `rgb8`, Gazebo'da saniyede 30 kare |
| Yatay görüş açısı | 82° (1.431 rad) → yerde 80 m × 56 m = 40 × 28 hücre × 2 m |
| Topic | Gazebo: `/santiye/kamera` → ROS 2: `/camera/image_raw` |

## Dünyadaki nesneler

Koordinatlar Gazebo'da, metre (x doğu, y kuzey, z yukarı; `pose` kutunun merkezi). Izgara x −3…77, y −27…29. K-5'teki çarpma sayacı bu sayıların aynısını kullanır: dünyayı değiştiren aynı PR'da bu tabloyu da değiştirir.

| Ad | Şekil | Merkez / yol | Boyut | Çarpışma |
|---|---|---|---|---|
| `bina_1` | kutu | (15, 8, 10) | 8 × 6 × 20 | var |
| `depo_1` | kutu | (45, −15, 1.5) | 12 × 8 × 3 | var |
| `agac_1` | silindir | (28, −10, 4) | yarıçap 2, boy 8 | var |
| `vinc_kule` | kutu | (30, 5, 12.5) | 2 × 2 × 25 | var |
| `vinc_kol` | kutu, oyuncu | (30, 5, 24.5) etrafında döner, 40 s'de bir tur | 20 × 1 × 1, dönme noktasından 10 m ileride | yok |
| `kamyon_1` | kutu, oyuncu | x = 60, y 25 ↔ −23, 12 s tek yön (4 m/s) | 8 × 3 × 4 | yok |
| `insan_1` | yürüyen insan | y = −20, x 5 ↔ 20, 12 s tek yön (1,25 m/s) | | yok |
| `bisiklet_1` | bisiklet | x = 70, y 20 ↔ −20, 8 s tek yön (5 m/s) | | yok |

Oyuncuların (`<actor>`) Gazebo'da çarpışması yok; konumları sadece zamana bağlı olduğu için K-5'te aynı duraklardan hesaplanır.

## Bilinen kısıtlar

- **Perspektif:** Yüksek nesnelerin tepesi görüntüde merkezden dışa kayar (20 m'lik bina 1,8 kat, 24 m'deki vinç kolu 2,1 kat). Izgarada yerinden geniş ve kaymış görünürler. Düzeltmesi kamera v2'nin işi (S-4, Hafta 9-10).
- **Derinlik yok:** Kamera boy vermediği için her engel "boyu bilinmiyor = sonsuz" (S-0 güvenli taraf). 3D planlayıcı alçak deponun üstünden de geçmez.
- **Gölgeler kapalı:** Algı gölgeyi engel sanıyordu. Gerçek kamerada gölge olacak; bu bir kolaylık, çözüm değil.
- **Kenar yöntemi:** Vinç kolu, açık gri depo ve kamyon maskede çoğunlukla dış çizgi olarak çıkıyor, içleri dolmuyor. Yağmur'a iletildi.
- **Hız:** Kamera render'ı işlemcide yapıldığı için simülasyon gerçek zamandan yavaş akar (WSL). Bütün node'lar Gazebo saatini kullanır (`use_sim_time`).
- **Motosiklet yok:** Gazebo Fuel'de motosiklet modeli bulunmuyor. Y-4 için motosiklet görüntüleri açık veri setlerinden tamamlanmalı.

## Model kaynakları ve lisanslar

| Model | Kaynak | Lisans |
|---|---|---|
| Yürüyen insan | Gazebo Fuel, `Mingfei/actor` (`walk.dae`) | CC BY 4.0 |
| Bisiklet | Gazebo Fuel, `athackst/bicycle` | CC BY 4.0 |

CC BY 4.0: kullanırken kaynağı belirtmek zorunlu. Bu görüntülerden üretilen veri setinin `veri/README.md` kaynak listesine de girmeli (S-5).

## Ölçümler

`sonuclar/k-3_santiye.csv` (S-6): algılama hızı, en uzun aralık, simülasyon hızı (RTF).

Kamera Gazebo saatinde saniyede 30 kare üretir; gerçek saatte bu 30 × RTF eder (RTF 0,76 iken ~23). Algılama da ~23 Hz ölçüldü, yani her kare işleniyor. `ros2 topic hz /camera/image_raw` daha düşük gösterir: büyük görüntüleri ölçen komut kendisi yetişemiyor. Hızı küçük mesajdan (`/obstacles/grid`) ölç.

# K-4: px4_bridge ve güvenlik bekçisi

## Çalıştır

```bash
px4sim                                             # 1: PX4 + Gazebo, santiye
```
```bash
MicroXRCEAgent udp4 -p 8888                        # 2: PX4 <-> ROS 2
```
```bash
ros2 launch droneroute gazebo.launch.py ucus:=true # 3: + px4_bridge, planlayıcı konum:=px4
```

Drone rota ve kamera gelince kalkar (`guvenlik: NORMAL` → `offboard + arm`), planlayıcının hedeflerine uçar. Viz'de sol tık yeni hedef; sağ tık (ışınlama) `konum:=px4` iken yok sayılır, gerçek drone ışınlanamaz. `takip:=pp` Enes'in PurePursuit'i (ileri bakış 2 m, dışarı açık değil), varsayılan `sahte`.

ROS'suz test: `python tests/test_px4_bridge.py` (ENU ↔ NED, yön açısı, bekçi senaryoları).

## Her tur (20 Hz)

1. Kalp atışı (`offboard_control_mode`), ne olursa olsun.
2. Bekçiye sor: `NORMAL` → takipten hedef; `BEKLE` → BEKLE'ye girilen noktada dur; `EVE_DON` → PX4'e eve dönüş komutu, bir kez.
3. `/px4/pose` (ENU) ve `/safety/state` yayınla.

Çeviri `codec.enu_to_ned` / `ned_to_enu` (S-4). Kalkış noktası zorunlu argüman: `codec.kalkis_xy(hucre_m)`, Gazebo'da (3, 27) m. Verilmezse hata verir, sessizce 0,5 m'lik ölçek kullanılmaz.

## Güvenlik bekçisi (S-4)

| Durum | Ne zaman | Drone |
|---|---|---|
| `BEKLE` | Açılışta (hiçbir şey gelmedi), kamera ya da rota 1 s gelmedi, rota boş | Girdiği noktada havada durur. Kalkmadıysa kalkmaz |
| `EVE_DON` | BEKLE 10 s sürdü | PX4 eve dönüş (yükselir, kalkışa döner, iner) |
| `NORMAL` | Kamera ve rota taze, rota boş değil | Rotayı takip eder |

Tasarım kararları (İdris onayladı, #34):
- **"Kamera geldi" haberi `/obstacles/grid`'den alınır**, ham görüntüden değil. Algı çökerse de BEKLE olur (S-4'ten biraz sıkı). Görüntü 1,6 MB; sadece saymak için okumak işlemciyi yorar.
- **Sınırlar güvenli tarafta:** tam 1,0 s'de BEKLE, tam 10,0 s'de EVE_DON.
- **EVE_DON geri alınmaz:** kamera ve rota geri gelse de bekçi EVE_DON'da kalır. Yeniden uçmak için node baştan açılır.
- Zaman Gazebo saatinden (`use_sim_time`): simülasyon yavaş akınca kurallar da aynı oranda yavaşlar.

## Bilinen kısıtlar

- **Rota hızları (S-3 v1.3):** köprü noktalara sabit hız yazmaz; `speed_profile(noktalar, v0=anlık hız)` hesaplar (en yüksek `V_MAX` = 3 m/s, virajda yavaş). Rota her karede yeniden geldiği için ilk noktanın hızı drone'un anlık hızıdır; eskiden 0 verildiğinde `takip:=pp` düz yolda ~0,5 m/s'de kalıyordu. Rota drone'un hücre merkezinden başlar (izdüşüm kuralı, v1.3).
- **Takipte PX4'e sadece hız gider:** NORMAL'de konum `NaN`, hız = drone'dan havuca doğru × `target`'ın v'si. Konum da verilirse PX4 hızı iki kez sayar (havuca yetişme + ileri besleme) ve `V_MAX`'ı aşar (ölçüldü: 4,95 m/s). Dururken (BEKLE, kalkıştan önce, rota sonu, v = 0) konum gider, hız `NaN`. Ölçüm: pp düz yolda 0,5 → 0,73 (v0) → 2,97 m/s (sadece hız) ≈ `V_MAX`.
- **Son 2 m konumla:** hedefe `YAKLASMA_M` (2 m, ileri bakış kadar) yakınsa hız yerine hedefin konumu gider. Sadece hızla yaklaşınca drone hedefi geçip etrafında dolanıyordu; konumla PX4 yavaşlayıp üstünde duruyor.
- Yön (yaw) gönderilmiyor (`nan`), PX4'e bırakılıyor.
- Planlayıcı `konum:=px4`'te drone yeni hücreye geçtikçe `set_drone` ile yeniden planlar (D* Lite'ın artımlı onarımı değil); 2 m hücrede sorun olmadı.

## Ölçümler

`sonuclar/k-4_px4_bridge.csv` (S-6): BEKLE → EVE_DON 13,7 s gerçek saat (= 10 s Gazebo saati, RTF ~0,73), eve dönüş komutu 1 kez; takip hızı sahte 1,7 m/s; pp 0,5 m/s (v0 = 0) → 0,73 (v0 = anlık hız) → 4,95 (konum + hız, fazla) → 2,97 m/s (sadece hız).
