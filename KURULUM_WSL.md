# Sıfırdan kurulum ve test (Windows)

İki aşama var. **A** hiçbir şey kurmadan bugün yapılır, **B** Ubuntu + ROS 2 ister (ilk sefer ~30-45 dk, çoğu indirme beklemesi).

---

## A) Önce ROS'suz test (Windows, VS Code terminali)

VS Code'da DroneRoute klasörünü aç → üst menü **Terminal → New Terminal**:

Önce testin ihtiyaç duyduğu kütüphaneleri kur (bir kere yeterli):

```powershell
python -m pip install -r requirements.txt
```

Sonda `Successfully installed` ya da `Requirement already satisfied` görmelisin. Sonra testi çalıştır:

```powershell
python tests/test_ros_split.py
```

Sonda `TAMAM` görmen lazım (1-2 dk). Bu, ROS'a böldüğümüz zincirin (algılama → mesaj → planlama) doğru çalıştığını ROS kurmadan kontrol ediyor. Eski demo da hâlâ çalışıyor mu bak:

```powershell
python drone_vision.py
```

---

## B) Ubuntu (WSL2) + ROS 2 Jazzy

WSL2 = Windows'un içinde gerçek bir Ubuntu. Ayrı bilgisayar ya da çift boot gerekmiyor, Ubuntu açılan bir terminal penceresi gibi çalışıyor.

### 1. Ubuntu'yu kur

1. Başlat'a **PowerShell** yaz → sağ tık → **Yönetici olarak çalıştır**.
2. Şunu yapıştır, Enter:
   ```powershell
   wsl --install -d Ubuntu-24.04
   ```
3. Bitince **bilgisayarı yeniden başlat**.
4. Açılışta Ubuntu penceresi kendiliğinden açılır (açılmazsa Başlat → **Ubuntu 24.04**). Biraz bekler, sonra:
   - `Enter new UNIX username:` → küçük harf, boşluksuz bir ad (ör. `ryu`)
   - `New password:` → şifre. **Yazarken ekranda hiçbir şey görünmez, normal.** Bu şifreyi unutma, `sudo` her seferinde soracak.
5. Ubuntu penceresinde sürümü kontrol et:
   ```bash
   lsb_release -a
   ```
   `Release: 24.04` görmelisin. Başka bir sürüm (ör. `26.04`) görüyorsan bilgisayarında zaten başka bir Ubuntu vardı ve sen onu açtın; ROS 2 Jazzy orada **kurulmaz**. PowerShell'de 24.04'ü varsayılan yap:
   ```powershell
   wsl --set-default Ubuntu-24.04
   ```
   Bundan sonra Ubuntu'yu hep Başlat → **Ubuntu 24.04**'ten aç.

Takılırsan:
- `Virtualization is not enabled` / `0x80370102` hatası → BIOS'ta sanallaştırma kapalı. BIOS'a gir (açılışta genelde F2 / Del), **Intel VT-x** ya da **AMD SVM** seçeneğini **Enabled** yap.
- `wsl` komutu tanınmıyor → Windows Update yap, tekrar dene.
- Kontrol: PowerShell'de `wsl -l -v` → Ubuntu-24.04 yanında **VERSION 2** yazmalı.

### 2. ROS 2 Jazzy'yi kur

Bundan sonraki her şey **Ubuntu penceresinde**. Blokları tek tek kopyala, Ubuntu penceresine **sağ tıkla** (yapıştırır), Enter. Şifre sorarsa Ubuntu şifren.

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
```

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-ros-base ros-jazzy-rqt-image-view ros-jazzy-rviz2 ros-jazzy-turtlesim python3-colcon-common-extensions python3-opencv python3-numpy
```

(Bu sonuncusu uzun sürer, birkaç yüz MB iniyor.)

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
ros2 --help
```

Son komut bir yardım listesi basıyorsa ROS 2 kuruldu. ✅

### 3. Projeyi ROS'a tanıt (bir kere)

Önce projenin Windows'taki yerini Ubuntu'nun anladığı yola çevir. Windows'ta proje klasörüne sağ tık → **Yolu kopyala**, sonra Ubuntu'da tek tırnakların arasına yapıştır:

```bash
wslpath 'C:\Users\<KULLANICI>\Desktop\droneroute'
```

Çıkan satır senin `<PROJE_YOLU>`'n (ör. `/mnt/c/Users/<KULLANICI>/Desktop/droneroute`). Aşağıda `<PROJE_YOLU>` yerine onu yaz:

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
ln -s "<PROJE_YOLU>" DroneRoute
ls DroneRoute
```

`ls` çıktısında `drone_vision.py`, `package.xml` vs. görmen lazım (Windows'taki klasörün ta kendisi; Ubuntu C: diskini `/mnt/c` olarak görüyor).

```bash
cd ~/ros2_ws && colcon build --symlink-install
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

`Summary: 1 package finished` görmelisin.

### 4. Çalıştır ve test et

```bash
ros2 launch droneroute droneroute.launch.py
```

Windows'ta bir pencere açılır (ilk sefer birkaç saniye sürebilir). Neye bakacaksın:

- [ ] Şantiye sahnesi, sarı drone, yeşil hedef, mavi rota görünüyor
- [ ] Drone hedefe gidiyor, varınca yeni hedef seçiyor
- [ ] Sol tık → hedef oraya taşınıyor, sağ tık → drone oraya ışınlanıyor
- [ ] Kamyon yoluna hedef koy: kamyon gelince drone kenara çekilip sonra geri dönüyor
- [ ] Mor hücreler (hareketli engelin geleceği yer) kamyonun ve vinç kolunun önünde

Kapatmak için Ubuntu terminalinde **Ctrl+C**.

Node'ların gerçekten ayrı çalıştığını görmek için: launch açıkken **ikinci bir Ubuntu penceresi** aç (Başlat → Ubuntu 24.04):

```bash
ros2 node list                  # /camera /detection /planner /viz
ros2 topic hz /obstacles/grid   # saniyede ~25-30 mesaj (Ctrl+C ile dur)
ros2 topic echo /plan/status    # drone'un o anki durumu
```

Karşılaştırma (kamyonun drone'u ezdiğini görürsün):

```bash
ros2 launch droneroute droneroute.launch.py tahmin:=false
```

### 5. PX4 + Gazebo (simülasyonla çalışanlar için, K-2)

Sürümler **sabit**, başkasını kurma. Topic adları PX4 sürümüyle değişiyor (Sözleşme S-4, v1.2):

| Parça | Sürüm |
|---|---|
| PX4-Autopilot | `v1.18.0` |
| px4_msgs | `v1.18.0` (PX4 ile **aynı** olmalı) |
| Micro XRCE-DDS Agent | `v2.4.3` |
| Gazebo | Harmonic (gz-sim 8, PX4'ün kurulum betiği kurar) |

İhtiyaç: C:'de en az 30 GB boş yer. İlk derleme 5-15 dk, indirmeler daha uzun sürebilir.

**PX4'ü indir ve bağımlılıklarını kur** (bir kere):

```bash
cd ~
git clone -b v1.18.0 --recursive https://github.com/PX4/PX4-Autopilot.git
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh
```

Betik bitince Ubuntu penceresini kapatıp yeniden aç.

**NumPy'yi düzelt** (bir kere). PX4'ün betiği kullanıcı klasörüne (`~/.local`) NumPy 2 kuruyor; ROS'un OpenCV'si NumPy 1 ile derlendiği için ROS node'ları `import cv2`'de çöküyor. Kullanıcı klasöründeki kopyayı kaldır, sistemdeki (apt) kalsın:

```bash
python3 -m pip uninstall --break-system-packages numpy
python3 -c "import numpy, cv2; print(numpy.__version__, cv2.__version__)"
```

Sonda `1.26.x 4.6.x` görmelisin. PX4'ün derlenmesi ve uçması NumPy 2'ye ihtiyaç duymuyor.

**`px4sim` kısayolu** (bir kere). ROS'u tanıtan satır (`source /opt/ros/jazzy/setup.bash`) Gazebo'nun eski bir kopyasını öne alıyor (köprü paketi kurulunca); PX4 + Gazebo bununla açılmıyor. Bu kısayol PX4'ü ROS kütüphaneleri olmadan, takip kamerası kapalı ve istediğin dünyayla başlatır. Bloğun tamamını yapıştır:

```bash
cat >> ~/.bashrc << 'EOF'

# PX4 + Gazebo'yu ROS kütüphaneleri olmadan başlat (K-3). Kullanım: px4sim  ya da  px4sim default
px4sim() {
  env -u LD_LIBRARY_PATH GZ_CONFIG_PATH=/usr/share/gz bash -c "cd ~/PX4-Autopilot && PX4_GZ_NO_FOLLOW=1 PX4_GZ_WORLD=${1:-santiye} make px4_sitl gz_x500"
}
EOF
source ~/.bashrc
type px4sim
```

`px4sim is a function` görmelisin. PX4'ü bundan sonra hep `px4sim` ile başlat.

**İlk uçuş:**

```bash
px4sim default
```

Gazebo penceresi açılır, terminalde `pxh>` çıkar. `pxh>` istemine:

```
ver all
param set NAV_DLL_ACT 0
commander takeoff
commander land
```

- `ver all` → `PX4 version: Release 1.18.0` görmelisin.
- `NAV_DLL_ACT 0`: yer istasyonu (QGroundControl) olmadan kalkışa izin verir. **Yalnızca simülasyon içindir.** Bir kere yapmak yeter, ayar kaydedilir (`make distclean` silerse tekrarla).
- Kapatırken pencereyi çarpıdan kapatma, **Ctrl+C**'ye bas. Yoksa Gazebo arkada çalışmaya devam eder.

**PX4 ↔ ROS 2 köprüsü (ajan)** (bir kere):

```bash
cd ~
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake .. && make
sudo make install && sudo ldconfig /usr/local/lib/
```

**PX4 mesajlarının ROS 2 tanımları (px4_msgs)** (bir kere; adım 3'teki `~/ros2_ws` gerekli):

```bash
cd ~/ros2_ws/src
git clone -b v1.18.0 https://github.com/PX4/px4_msgs.git
cd ~/ros2_ws && colcon build --packages-select px4_msgs
source ~/ros2_ws/install/setup.bash
```

**Test (3 Ubuntu penceresi, hepsi açık kalır):**

```bash
px4sim default                                     # pencere 1: simülasyon
```
```bash
MicroXRCEAgent udp4 -p 8888                        # pencere 2: köprü
```
```bash
ros2 topic list -t | grep vehicle_status           # pencere 3: ROS 2
```

Pencere 3'te `/fmu/out/vehicle_status_v4 [px4_msgs/msg/VehicleStatus]` görmelisin.

### 6. Şantiye dünyası ve kamera (K-3)

**Gazebo ↔ ROS 2 köprüsü ve dünya** (bir kere). Dünya dosyası projede (`sim/worlds/santiye.sdf`); PX4 dünyaları kendi klasöründe aradığı için oraya kısayol konur. `<PROJE_YOLU>` adım 3'teki yol:

```bash
sudo apt install -y ros-jazzy-ros-gz-bridge
ln -s <PROJE_YOLU>/sim/worlds/santiye.sdf ~/PX4-Autopilot/Tools/simulation/gz/worlds/santiye.sdf
```

**Test (3 Ubuntu penceresi, hepsi açık kalır):**

```bash
px4sim                                             # pencere 1: şantiye + PX4
```
```bash
ros2 run ros_gz_bridge parameter_bridge "/santiye/kamera@sensor_msgs/msg/Image[gz.msgs.Image" --ros-args -r /santiye/kamera:=/camera/image_raw   # pencere 2
```
```bash
ros2 topic hz /camera/image_raw                    # pencere 3
```

Pencere 1'de `Gazebo world is ready` ve `Ready for takeoff!`, Gazebo'da bina ve vinç görmelisin. Pencere 3'te `average rate` saniyede birkaç kare ile birkaç on kare arası (bilgisayara göre değişir).

---

## Sonra ne değişirse

- `.py` dosyasını VS Code'da değiştirdin → sadece launch'ı kapatıp tekrar aç.
- Yeni dosya eklendi, `setup.py` ya da launch dosyası değişti → önce `cd ~/ros2_ws && colcon build --symlink-install`.

## Sık sorunlar

| Belirti | Çözüm |
|---|---|
| `Package 'droneroute' not found` | `source ~/ros2_ws/install/setup.bash`, olmadıysa adım 3'teki build'i tekrar et |
| `option --editable not recognized` | `pip install --upgrade setuptools` yapılmış. `pip uninstall setuptools` ile geri al |
| Pencere açılmıyor, `ekran yok` uyarısı | PowerShell'de `wsl --update`, sonra `wsl --shutdown`, Ubuntu'yu tekrar aç |
| `ls DroneRoute` boş / bulunamadı | Klasör yolu farklı. Windows'ta klasöre sağ tık → Yolu kopyala; `C:\a\b` → `/mnt/c/a/b` olarak `ln -sfn` ile tekrar bağla |
| Webcam açılmıyor | WSL2 USB kamerayı görmüyor; ROS'ta sim ya da `kaynak:=video` kullan |
| `Unable to locate package ros-jazzy-...` | Ubuntu 24.04 değil. `lsb_release -a` ile bak; 26.04 ise `wsl --install -d Ubuntu-24.04`, sonra `wsl --set-default Ubuntu-24.04` (Ubuntu'yu kur, adım 5) |
| `ModuleNotFoundError: No module named 'pygame'` | Aşama A'daki kütüphaneler kurulmamış: `python -m pip install -r requirements.txt` |
| Ubuntu'da `wsl: command not found` | `wsl` bir Windows komutu; Ubuntu penceresinde değil, PowerShell'de çalıştır |
| Yeni terminalde `ros2: command not found` | ROS terminale tanıtılmamış: `echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc`, sonra `source ~/.bashrc` |
| `gazebo already running`, Gazebo penceresi açılmıyor | Önceki Gazebo arkada kalmış: Ctrl+C, `pkill -f "gz sim"`, sonra `px4sim` |
| ROS node'u `numpy.core.multiarray failed to import` (`import cv2` satırında) | PX4 betiğinin kurduğu NumPy 2 öne geçmiş: adım 5'teki "NumPy'yi düzelt" |
| `gz` yardım ekranı basıyor (`sim` komutu yok), PX4 `Waiting for Gazebo world...` diye bekliyor | PX4'ü `make` ile değil `px4sim` ile başlat (adım 5). Kısayol yoksa ekle |
| `gz-transport-service: symbol lookup error` / `Version mismatch` | Aynı sebep: ROS'un Gazebo kütüphaneleri öne geçmiş. PX4'ü `px4sim` ile başlat |
| Gazebo'da kamera drone'a kilitli, döndürülemiyor | PX4 takip kamerasını açmış: `px4sim` bunu kapatır (`PX4_GZ_NO_FOLLOW=1`) |
| Gazebo'da şantiye yerine boş dünya açılıyor | Dünya adı verilmemiş ya da kısayol yok: `px4sim` (adım 6'daki `ln -s`'i kontrol et) |
| `Arming denied: Resolve system health failures first` | `pxh>`'de `commander check` ile eksik maddeye bak. `No connection to the GCS` ise `param set NAV_DLL_ACT 0` (yalnızca simülasyon) |
| `The message type 'px4_msgs/msg/...' is invalid` | px4_msgs derlenmemiş ya da tanıtılmamış: adım 5'teki `colcon build`, sonra `source ~/ros2_ws/install/setup.bash` |
| `ros2 topic list`'te `/fmu/...` yok | Köprü kapalı: ayrı pencerede `MicroXRCEAgent udp4 -p 8888` |
| `/fmu/in/vehicle_command_v1` gibi başka adlar görünüyor | PX4 ya da px4_msgs sabit sürümde değil: `ver all` ve `git describe --tags` ile bak, ikisi de `v1.18.0` olmalı |
