"""
px4_bridge (K-4, S-4): planlayıcı (ENU, metre) <-> PX4 (NED). YALNIZCA SIMÜLASYON (SITL).

Girdi:  /fmu/out/vehicle_odometry   (px4_msgs/VehicleOdometry, NED)   drone'un konumu
        /plan/path                  (nav_msgs/Path, map, ENU)          planlayıcının rotası
        /obstacles/grid             (nav_msgs/OccupancyGrid)           "kamera + algı canlı" haberi
Çıktı:  /px4/pose                   (geometry_msgs/PoseStamped, map, ENU, metre)
        /safety/state               (std_msgs/String: NORMAL | BEKLE | EVE_DON)
        /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint, /fmu/in/vehicle_command

Her tur (20 Hz): kalp atışı -> bekçiye sor -> NORMAL: takipten hedef, BEKLE: olduğun yerde dur, EVE_DON: eve dön (bir kez).
Kalkış (offboard + arm) bekçi ilk kez NORMAL deyince: rota ve kamera yokken drone yerden kalkmaz.
Rota hızları (S-3 v1.3): noktalara sabit hız yazılmaz, drone_smooth.speed_profile hesaplar (virajda yavaş, ivme
sınırlı). Rota saniyede ~20 kez yeniden geldiği için ilk noktanın hızı drone'un anlık hızıdır (v0); kalkışta bu ~0.
Algoritma yok: çeviri codec.py'de, güvenlik guvenlik.py'de, hız planı drone_smooth.py'de, takip drone_follow.py /
sahte_veri.py'de. Node sadece kablo.
Parametreler: hucre_m (hücre boyu, m; Gazebo 2.0), takip (sahte | pp)
"""
import math                                   # yön açısı, hız büyüklüğü

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleOdometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from drone_smooth import V_MAX, speed_profile    # S-3 hız planı (Enes, E-3 / v1.3)
from droneroute_ros import codec
from droneroute_ros.guvenlik import Bekci
from droneroute_ros.ros_util import FRAME_ID, spin

HZ = 20.0                                     # döngü hızı (Hz): S-3 takip 20 Hz, PX4 en az 2 Hz kalp atışı ister
ISINMA_S = 1.0                                # offboard'dan önce kaç saniye kalp atışı (s), K-2
YAKLASMA_M = 2.0                              # hedefe bu kadar yakınsa hız değil konum gönder: PX4 yavaşlayıp üstünde durur (m)

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,      # PX4 böyle yayınlar (K-2)
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)


def yaw_q(q):
    """Kuaterniyon (w, x, y, z) -> yön açısı (radyan), aynı çerçevede."""
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def takipci(ad):
    """S-3 takip denetleyicisi: sahte (sahte_veri.SahteTakip) ya da pp (Enes'in PurePursuit'i, ileri bakış 2 m)."""
    if ad == "pp":
        from drone_follow import PurePursuit
        return PurePursuit()                  # varsayılan ileri bakış 2.0 m: test_follow bunu güvenli kanıtlıyor
    from sahte_veri import SahteTakip
    return SahteTakip()


class Px4BridgeNode(Node):
    def __init__(self):
        super().__init__("px4_bridge")
        self.res = self.declare_parameter("hucre_m", 2.0).value      # Gazebo hücre boyu (m)
        takip = self.declare_parameter("takip", "sahte").value       # sahte | pp
        self.kalkis = codec.kalkis_xy(self.res)                      # kalkışın haritadaki yeri: 2 m -> (3, 27)
        self.takip = takipci(takip)
        self.bekci = Bekci()
        self.pos = None                       # drone konumu (ENU, metre); PX4'ten gelmeden bilinmiyor
        self.yaw = 0.0                        # drone yönü (ENU, radyan)
        self.hiz_anlik = 0.0                  # drone'un hızının büyüklüğü (m/s); yerdeyken 0
        self.rota_sonu = None                 # son gelen rotanın hedef noktası (ENU)
        self.tur = 0                         # kaç tur döndük
        self.ucuyor = False                   # offboard + arm gönderildi mi
        self.eve_gonderildi = False           # eve dönüş komutu gitti mi (bir kez)
        self.dur_noktasi = None               # BEKLE'ye girdiğimiz nokta (ENU)
        self.son_durum = None                 # durum değişince ekrana yazmak için

        self.pub_pose = self.create_publisher(PoseStamped, "/px4/pose", 5)
        self.pub_durum = self.create_publisher(String, "/safety/state", 5)
        self.pub_mod = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.pub_nokta = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", PX4_QOS)
        self.pub_komut = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)  # v1.18.0: ek yok
        self.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", self.on_odom, PX4_QOS)
        self.create_subscription(Path, "/plan/path", self.on_path, 5)
        self.create_subscription(OccupancyGrid, "/obstacles/grid", self.on_grid, 5)
        self.create_timer(1.0 / HZ, self.tik)                       # 20 Hz döngü
        self.get_logger().info(f"hucre_m={self.res} kalkis={self.kalkis} takip={takip} V_MAX={V_MAX}")

    def simdi(self):
        return self.get_clock().now().nanoseconds / 1e9              # saniye (use_sim_time ile Gazebo saati)

    # ---------------- girdiler ----------------
    def on_odom(self, msg):
        n, e, d = (float(v) for v in msg.position)                   # PX4 konumu (NED, kalkışa göre)
        if any(math.isnan(v) for v in (n, e, d)):                    # PX4 henüz konum tahmini yapmadıysa
            return                                                   # eski değeri koru
        self.pos = codec.ned_to_enu(n, e, d, self.kalkis)            # haritaya çevir
        self.yaw = codec.yaw_ned_to_enu(yaw_q(msg.q))                # yönü de çevir
        vx, vy, vz = (float(v) for v in msg.velocity)                # PX4 hızı (NED, m/s)
        if not any(math.isnan(v) for v in (vx, vy, vz)):             # hız tahmini varsa
            self.hiz_anlik = math.sqrt(vx * vx + vy * vy + vz * vz)  # hızın büyüklüğü (m/s): okun boyu

    def on_grid(self, _msg):
        self.bekci.kamera_geldi(self.simdi())                        # kamera + algı canlı

    def on_path(self, msg):
        noktalar = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in msg.poses]   # metre (ENU)
        self.bekci.rota_geldi(self.simdi(), bos=len(noktalar) < 2)   # tek nokta = gidilecek yol yok
        if len(noktalar) >= 2:
            self.rota_sonu = noktalar[-1]                            # hedef: son 2 m'de konumla yaklaşılacak
            v0 = min(self.hiz_anlik, V_MAX)                          # S-3 v1.3: ilk nokta = anlık hız (kalkışta ~0)
            self.takip.set_path(speed_profile(noktalar, v0=v0))      # hızları hız planı hesaplar, son nokta 0

    # ---------------- 20 Hz döngü ----------------
    def tik(self):
        self.tur += 1
        self.kalp_atisi()                                            # 1) her turda, ne olursa olsun
        durum = self.bekci.durum(self.simdi())                       # 2) bekçiye sor
        if self.pos is not None:
            self.pub_pose.publish(self.poz_mesaji())                 # S-4: /px4/pose
            hedef = self.hedef_sec(durum)                            # 3) nereye
            if hedef is not None:
                self.hedef_gonder(hedef)
            if durum == "NORMAL" and not self.ucuyor and self.tur >= ISINMA_S * HZ:
                self.komut(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)          # offboard (K-2)
                self.komut(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)      # arm
                self.ucuyor = True
                self.get_logger().info("rota ve kamera hazir: offboard + arm")
        self.pub_durum.publish(String(data=durum))                   # 4) /safety/state
        if durum != self.son_durum:
            self.get_logger().info(f"guvenlik: {durum}")
            self.son_durum = durum

    def hedef_sec(self, durum):
        """Bu turda PX4'e gidecek (x, y, z, v): nokta (ENU) ve o noktadaki hız (m/s); None = hiçbir şey gönderme."""
        if durum == "EVE_DON":
            if self.ucuyor and not self.eve_gonderildi:
                self.komut(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)          # PX4 eve dönüş, bir kez
                self.eve_gonderildi = True
                self.get_logger().warn("EVE_DON: PX4'e eve donus komutu gonderildi")
            return None                                              # artık yönetim PX4'te
        if durum == "BEKLE" or not self.ucuyor:
            if self.dur_noktasi is None:
                self.dur_noktasi = self.pos                          # girdiğimiz yerde dur
            return (*self.dur_noktasi, 0.0)                          # hız 0: dur
        self.dur_noktasi = None                                      # NORMAL: bekleme noktasını unut
        if self.rota_sonu is not None and math.dist(self.pos, self.rota_sonu) < YAKLASMA_M:
            return (*self.rota_sonu, 0.0)                            # hedefe yakın: konumla yaklaş ve dur (dolanmasın)
        hedef = self.takip.target(self.pos)                          # S-3: drone konumu -> (x, y, z, v)
        return (*self.pos, 0.0) if hedef is None else hedef          # rota bitti/yoksa olduğun yerde dur

    # ---------------- PX4'e çıktılar ----------------
    def zaman_us(self):
        return self.get_clock().now().nanoseconds // 1000            # PX4 mikrosaniye ister

    def kalp_atisi(self):
        msg = OffboardControlMode()
        msg.timestamp = self.zaman_us()
        msg.position = True                                          # konumla yönetiyoruz
        self.pub_mod.publish(msg)

    def hedef_gonder(self, h):
        """h = (x, y, z, v). v > 0: takip, sadece hız (havuca doğru, v büyüklüğünde). v = 0: o noktada dur (konum)."""
        p, hiz = h[:3], h[3]                                         # nokta (ENU) ve hız (m/s)
        nan3 = [float("nan")] * 3                                    # PX4: NaN = bu alanı kullanma
        msg = TrajectorySetpoint()
        msg.timestamp = self.zaman_us()
        if hiz > 0:                                                  # takip: konum verilmez, yoksa hız iki kez sayılır
            vel = codec.hiz_enu(self.pos, p, hiz)                    # drone'dan havuca doğru, hiz büyüklüğünde (ENU)
            msg.position = nan3
            msg.velocity = [float(v) for v in codec.enu_to_ned(*vel, (0.0, 0.0))]  # hız bir yön: kalkış çıkarılmaz
        else:                                                        # dur: konum kontrolü, noktada sabit
            msg.position = [float(v) for v in codec.enu_to_ned(*p, self.kalkis)]   # haritadan PX4'e
            msg.velocity = nan3
        msg.yaw = float("nan")                                       # yönü PX4'e bırak (kontrol et: yaw sabit kalmalı)
        self.pub_nokta.publish(msg)

    def komut(self, komut, p1=0.0, p2=0.0):
        msg = VehicleCommand()                                       # K-2'deki komut_gonder
        msg.timestamp = self.zaman_us()
        msg.command = komut
        msg.param1, msg.param2 = p1, p2
        msg.target_system = msg.target_component = 1
        msg.source_system = msg.source_component = 1
        msg.from_external = True
        self.pub_komut.publish(msg)

    def poz_mesaji(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()           # Gazebo saati (use_sim_time)
        msg.header.frame_id = FRAME_ID                               # "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.pos
        msg.pose.orientation.z = math.sin(self.yaw / 2)              # sadece yön (yaw)
        msg.pose.orientation.w = math.cos(self.yaw / 2)
        return msg


def main():
    spin(Px4BridgeNode)
