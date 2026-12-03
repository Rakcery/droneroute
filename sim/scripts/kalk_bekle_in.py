"""K-2: kalk, 5 m'de 10 s bekle, in. YALNIZCA SITL (simülasyon) içindir."""
import math                                      # nan (bilinmeyen sayı) için
import rclpy                                     # ROS 2'nin Python kütüphanesi
from rclpy.node import Node                      # her düğümün atası
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition  # konum mesajı eklendi

ISINMA_S = 1.0          # offboard'dan önce kaç saniye setpoint akıtılacak (s)
HIZ_HZ = 20.0           # setpoint gönderme hızı (Hz); PX4 en az 2 Hz ister
HEDEF_IRTIFA_M = 5.0    # kalkış yüksekliği (m, yukarı pozitif)
BEKLE_S = 10.0          # hedef irtifada bekleme süresi (s)
VARIS_TOL_M = 0.3       # hedefe bu kadar yaklaşınca "vardı" say (m)

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,      # kaybolan mesajı tekrar yollama
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,    # son mesajı sonradan geleni için sakla
                     history=HistoryPolicy.KEEP_LAST, depth=1)       # sadece en yeni mesaj önemli

class KalkBekleIn(Node):
    def __init__(self):
        super().__init__("kalk_bekle_in")                                   # düğümün adı
        self.pub_mod = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", PX4_QOS)  # kalp atışı kanalı
        self.pub_nokta = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", PX4_QOS)     # hedef nokta kanalı
        self.pub_komut = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", PX4_QOS)             # komut kanalı (v1.18.0: ek yok)
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
            self.konum_geldi, PX4_QOS)                                      # PX4'ün konumunu dinle
        self.z = math.nan                                                   # son ölçülen z (m, NED); henüz bilinmiyor
        self.varis_tik = None                                               # 5 m'ye vardığımız tik; henüz varmadık
        self.sayac = 0                                                      # kaç tik geçti
        self.create_timer(1.0 / HIZ_HZ, self.tik)                           # her 0.05 s'de tik() çağır

    def konum_geldi(self, msg):
        self.z = msg.z                       # her yeni konum mesajında en son z'yi sakla

    def komut_gonder(self, komut, p1=0.0, p2=0.0):
        msg = VehicleCommand()                                      # boş komut mesajı
        msg.timestamp = self.get_clock().now().nanoseconds // 1000  # mikrosaniye
        msg.command = komut                                         # hangi komut
        msg.param1, msg.param2 = p1, p2                             # komutun ayarları
        msg.target_system = msg.target_component = 1                # alıcı: drone'un kendisi
        msg.source_system = msg.source_component = 1                # gönderen: biz
        msg.from_external = True                                    # "dışarıdan geliyor"
        self.pub_komut.publish(msg)                                 # gönder

    def tik(self):
        zaman_us = self.get_clock().now().nanoseconds // 1000  # PX4 zamanı mikrosaniye ister
        mod = OffboardControlMode()          # kalp atışı mesajı
        mod.timestamp = zaman_us
        mod.position = True                  # konumla mı yönetiyoruz?
        self.pub_mod.publish(mod)            # gönder
        nokta = TrajectorySetpoint()         # hedef nokta mesajı
        nokta.timestamp = zaman_us
        nokta.position = [0.0, 0.0, -HEDEF_IRTIFA_M]    # NED: x kuzey, y doğu, z AŞAĞI
        self.pub_nokta.publish(nokta)        # gönder
        if self.sayac == int(ISINMA_S * HIZ_HZ):                                  # ısınma bitti mi? (1 s = 20 tik)
            self.komut_gonder(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)   # offboard'a geç
            self.komut_gonder(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)  # motorları aç
            self.get_logger().info("offboard + arm gonderildi")                   # ekrana yaz
        if self.varis_tik is None and abs(self.z - (-HEDEF_IRTIFA_M)) < VARIS_TOL_M:   # hedefe vardık mı? (NED: -5)
            self.varis_tik = self.sayac                                                # vardığımız anı kaydet
            self.get_logger().info("5 m'ye varildi, 10 s bekleniyor")                 # ekrana yaz
        if self.varis_tik is not None and self.sayac == self.varis_tik + int(BEKLE_S * HIZ_HZ):  # bekleme bitti mi?
            self.komut_gonder(VehicleCommand.VEHICLE_CMD_NAV_LAND)                     # in
            self.get_logger().info("inis gonderildi")                                 # ekrana yaz
        self.sayac += 1                      # bir tik daha geçti


def main():
    rclpy.init()                 # ROS'u başlat
    dugum = KalkBekleIn()        # düğümü oluştur
    rclpy.spin(dugum)            # Ctrl+C'ye kadar tik'leri çalıştırmaya devam et
    rclpy.shutdown()             # temiz kapan


if __name__ == "__main__":
    main()