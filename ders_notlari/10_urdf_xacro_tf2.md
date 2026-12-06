# Yan ders 10 — URDF, Xacro ve TF2

Ana teori ayrı tutulur: sıradaki ana ders 12 — Launch ve Parameters.

URDF XML tabanlı robot tanımıdır. Link parça/referans çerçevesi, Joint iki Link arasındaki bağlantıdır. Xacro özellik ve makrolarla URDF üretir. TF2 koordinat çerçeveleri arasındaki dönüşümleri takip eder. robot_state_publisher URDF ve JointState kullanarak dönüşümleri yayınlar. Sabit eklemler /tf_static, hareketli eklemler /tf üzerinden yayınlanır.

## Kurulum
Eski deneyleri Ctrl+C ile durdur. Herhangi bir Fish dizininden:
```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rmodel deps
rbuild
```
rmodel deps eksik paket gösterirse önce Pixi ortamını tamamla. xacro, robot_state_publisher, tf2_ros, sensor_msgs, rcl_interfaces, launch_ros, ros2launch gerekir. RViz2 isteğe bağlıdır.

## Deney
Terminal 1: rmodel launch
Terminal 2: rmodel tf base_link left_track
Beklenen translation [0, 0.18, -0.04] m, rotation kimlik.
Ctrl+C ile yalnızca Terminal 2 komutunu durdur.
Terminal 2: rmodel tf base_link camera_link
Terminal 3: rparam set /camera_joint_state camera_angle_deg 30.0
Beklenen translation [0.20, 0, 0.06] m; yaw yaklaşık +30 derece, quaternion [0, 0, 0.258819, 0.965926]. Sonra -45.0 dene. 120.0 reddedilir. Kamera frame'i pivot noktasındadır; görsel geometri ondan 0.035 m ileridedir.
Terminal 3: rmodel joints (position radyan, 30 derece = 0.523599 rad).
Terminal 3: rmodel static (sabit dönüşümleri bir kez al).
rmodel xml Xacro'dan üretilen URDF'yi ekrana basar.
İsteğe bağlı Terminal 4: rmodel rviz (RViz2 kuruluysa). Fixed Frame = base_link; Add > RobotModel, Description Source = Topic, Description Topic = /robot_description. Add > TF. Model hareketi sanal eklem değerini gösterir, fizik simülasyonu değildir.

## Model
6 Link, 5 Joint: base_link kök; left_track, right_track, vacuum_1_link, vacuum_2_link sabit; camera_link revolute. Eksenler x ileri, y sol, z yukarı. origin xyz metre, rpy radyan; joint origin ebeveyn frame'e göre sıfır konumundaki çocuk frame'i tanımlar. axis eklem koordinatında dönme/kayma yönüdür. Kamera Z ekseninde -90..90 derece döner. JointState.name URDF joint adıyla eşleşir.

Xacro property tekrar kullanılan ölçüleri, macro tekrar kullanılan link/joint yapısını tanımlar. Launch xacro komutunu çalıştırır ve XML metnini robot_description parametresi olarak verir. camera_joint_state 10 Hz sanal JointState üretir. robot_state_publisher bu veriyle hareketli dönüşümleri hesaplar.

## Sınırlar
Bu model eğitim amaçlı kutu geometrileridir, gerçek CAD ölçülerinin birebir kopyası değildir. Kamera hareketi varsayımsaldır. Paletler sabit görsellerdir; hareket, collision, inertial, sürüş, vakum fiziği, odom/map ve gerçek donanım yoktur. effort ve velocity değerleri örnek URDF limitleridir; sanal yayıncı hız sınırı uygulamaz. Kamera açısı anında değiştirilir. Gazebo için sonraki derste ayrı fizik modeli gerekir. E0 üzerinde derleme ve çalışma testi yapılmalıdır.
