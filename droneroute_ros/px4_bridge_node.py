"""
px4_bridge (K-4, S-4): planlayıcı (ENU, metre) <-> PX4 (NED). YALNIZCA SIMÜLASYON (SITL).

Girdi:  /fmu/out/vehicle_odometry   (px4_msgs/VehicleOdometry, NED)   drone'un konumu
Çıktı:  /px4/pose                   (geometry_msgs/PoseStamped, map, ENU, metre)
        /fmu/in/offboard_control_mode   kalp atışı, her turda (20 Hz)

Algoritma yok: çeviri codec.py'de, güvenlik guvenlik.py'de, takip drone_follow.py'de. Node sadece kablo.
Parametreler: hucre_m (hücre boyu, m; Gazebo 2.0)
"""
import math                                   # yön açısı

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import OffboardControlMode, VehicleOdometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from droneroute_ros import codec
from droneroute_ros.ros_util import FRAME_ID, spin

HZ = 20.0                                     # döngü hızı (Hz): S-3 takip 20 Hz, PX4 en az 2 Hz kalp atışı ister

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,      # PX4 böyle yayınlar (K-2)
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)


def yaw_q(q):
    """Kuaterniyon (w, x, y, z) -> yön açısı (radyan), aynı çerçevede."""
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class Px4BridgeNode(Node):
    def __init__(self):
        super().__init__("px4_bridge")
        self.res = self.declare_parameter("hucre_m", 2.0).value      # Gazebo hücre boyu (m)
        self.kalkis = codec.kalkis_xy(self.res)                      # kalkışın haritadaki yeri: 2 m -> (3, 27)
        self.pos = None                       # drone konumu (ENU, metre); PX4'ten gelmeden bilinmiyor
        self.yaw = 0.0                        # drone yönü (ENU, radyan)

        self.pub_pose = self.create_publisher(PoseStamped, "/px4/pose", 5)
        self.pub_mod = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)
        self.create_subscription(VehicleOdometry, "/fmu/out/vehicle_odometry", self.on_odom, PX4_QOS)
        self.create_timer(1.0 / HZ, self.tik)                       # 20 Hz döngü
        self.get_logger().info(f"hucre_m={self.res} kalkis={self.kalkis} -> /px4/pose")

    def on_odom(self, msg):
        n, e, d = (float(v) for v in msg.position)                   # PX4 konumu (NED, kalkışa göre)
        if any(math.isnan(v) for v in (n, e, d)):                    # PX4 henüz konum tahmini yapmadıysa
            return                                                   # bilinmiyor: eski değeri de güncelleme
        self.pos = codec.ned_to_enu(n, e, d, self.kalkis)            # haritaya çevir
        self.yaw = codec.yaw_ned_to_enu(yaw_q(msg.q))                # yönü de çevir

    def tik(self):
        self.kalp_atisi()                                            # her turda, ne olursa olsun
        if self.pos is not None:                                     # konum biliniyorsa yayınla
            self.pub_pose.publish(self.poz_mesaji())

    def kalp_atisi(self):
        msg = OffboardControlMode()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000   # PX4 mikrosaniye ister
        msg.position = True                                          # konumla yönetiyoruz
        self.pub_mod.publish(msg)

    def poz_mesaji(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()           # Gazebo saati (use_sim_time)
        msg.header.frame_id = FRAME_ID                               # "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.pos
        msg.pose.orientation.z = math.sin(self.yaw / 2)              # sadece yön (yaw): z ekseni etrafında dönüş
        msg.pose.orientation.w = math.cos(self.yaw / 2)
        return msg


def main():
    spin(Px4BridgeNode)
