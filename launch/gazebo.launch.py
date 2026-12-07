"""
Gazebo şantiyesiyle başlat (K-3). PX4 + Gazebo ayrı pencerede ve önce açılır:

  pencere 1:  px4sim                                         # KURULUM_WSL.md adım 5 (ROS kütüphaneleri olmadan)
  pencere 2:  ros2 launch droneroute gazebo.launch.py        # köprü + algılama + planlama + görsel
  ros2 launch droneroute gazebo.launch.py tahmin:=false      # hareketli engel tahmini kapalı
  ros2 launch droneroute gazebo.launch.py goster:=false      # pencere yok (/viz/image yine yayınlanır)

Kamera node'u yok: görüntü Gazebo'daki sabit gözlem kamerasından (S-4 kamera v1) köprüyle gelir.
Bütün node'lar Gazebo'nun saatini kullanır (use_sim_time, /clock köprüden gelir).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

GZ_KAMERA = "/santiye/kamera"                         # santiye.sdf'teki kamera topic'i (Gazebo tarafı)
SIM_SAATI = {"use_sim_time": True}                    # ROS saati yerine Gazebo'nun simülasyon saati

ARGS = [  # (ad, varsayılan, tip, açıklama)
    ("yontem", "kenar", str, "algılama: renk | kenar | yolo | hibrit (Gazebo'da renk için zemin kalibrasyonu yok)"),
    ("hucre_m", "2.0", float, "Gazebo'da hücre boyu (m), S-0"),
    ("uc_boyut", "true", bool, "irtifalı (3D) planlama"),
    ("pay", "1", int, "güvenlik payı (hücre)"),
    ("tahmin", "true", bool, "hareketli engel tahmini"),
    ("seed", "-1", int, "hedef tohumu (-1 = rastgele)"),
    ("goster", "true", bool, "OpenCV penceresi"),
]


def p(name):
    typ = next(t for n, _, t, _ in ARGS if n == name)     # argümanın tipini tablodan bul
    return {name: ParameterValue(L(name), value_type=typ)}


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, _, desc in ARGS] + [
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_kopru", output="screen",
                 arguments=[f"{GZ_KAMERA}@sensor_msgs/msg/Image[gz.msgs.Image",      # kamera: Gazebo -> ROS
                            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],          # saat: Gazebo -> ROS
                 remappings=[(GZ_KAMERA, "/camera/image_raw")],                       # algının beklediği ad
                 parameters=[SIM_SAATI]),
            Node(package="droneroute", executable="detection_node", name="detection", output="screen",
                 parameters=[p("yontem"), SIM_SAATI]),
            Node(package="droneroute", executable="planner_node", name="planner", output="screen",
                 parameters=[p("hucre_m"), p("uc_boyut"), p("pay"), p("tahmin"), p("seed"), SIM_SAATI]),
            Node(package="droneroute", executable="viz_node", name="viz", output="screen",
                 parameters=[p("goster"), SIM_SAATI]),
        ])
