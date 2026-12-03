# sim: PX4 + Gazebo simülasyonu (K-2)

**Yalnızca simülasyon (SITL).** Buradaki hiçbir şey gerçek bir drone'a bağlanmak için değildir. Gerçek uçuş konusu Lider'in L-9 araştırmasıdır (SHGM kuralları, danışman onayı).

Kurulum: [KURULUM_WSL.md](../KURULUM_WSL.md) adım 5. Sürümler sabit: PX4 `v1.18.0`, px4_msgs `v1.18.0`, Micro XRCE-DDS Agent `v2.4.3`, Gazebo Harmonic.

## Dosyalar

| Dosya | Ne yapar |
|---|---|
| `scripts/kalk_bekle_in.py` | ROS 2 düğümü: 1 s setpoint ısınması → offboard + arm → 5 m'ye tırman → varınca 10 s bekle → in |

## Çalıştır

Her biri ayrı Ubuntu 24.04 penceresinde, hepsi açık kalır:

```bash
cd ~/PX4-Autopilot && make px4_sitl gz_x500        # 1: simülasyon (pxh> gelene kadar bekle)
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
