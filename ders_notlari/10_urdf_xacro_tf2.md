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
rmodel deps eksik paket gösterirse rmodel install ile eksikleri Pixi projesine ekle, ardından rmodel deps ve rbuild çalıştır. Kurulum komutu RViz2'yi de eklemeye çalışır; paket bulunmazsa Pixi çıktısını incele. xacro, robot_state_publisher, tf2_ros, sensor_msgs, rcl_interfaces, launch_ros, ros2launch gerekir. RViz2 isteğe bağlıdır.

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
İsteğe bağlı Terminal 4: rmodel rviz (RViz2 kuruluysa). Fixed Frame = odom; Add > RobotModel, Description Source = Topic, Description Topic = /robot_description. Add > TF. Model hareketi sanal eklem değerini gösterir, fizik simülasyonu değildir.

## Model
10 Link, 9 Joint: base_link kök; left_track, right_track, vacuum_1_link, vacuum_2_link sabit; camera_link revolute; dört tekerlek continuous. Eksenler x ileri, y sol, z yukarı. origin xyz metre, rpy radyan; joint origin ebeveyn frame'e göre sıfır konumundaki çocuk frame'i tanımlar. axis eklem koordinatında dönme/kayma yönüdür. Kamera Z ekseninde -90..90 derece döner. JointState.name URDF joint adıyla eşleşir.

Xacro property tekrar kullanılan ölçüleri, macro tekrar kullanılan link/joint yapısını tanımlar. Launch xacro komutunu çalıştırır ve XML metnini robot_description parametresi olarak verir. camera_joint_state 20 Hz sanal JointState üretir. robot_state_publisher bu veriyle hareketli dönüşümleri hesaplar.

## Sınırlar
Bu model eğitim amaçlı kutu geometrileridir, gerçek CAD ölçülerinin birebir kopyası değildir. Kamera hareketi varsayımsaldır. Palet kayış çizimleri sabit görsellerdir; dört tekerlek ve gövde ideal kinematikle hareket eder. Collision, inertial, fiziksel sürüş, vakum fiziği, map ve gerçek donanım yoktur. Odometri komutlardan hesaplanır, ölçüm değildir. effort ve velocity değerleri örnek URDF limitleridir; sanal yayıncı hız sınırı uygulamaz. Kamera açısı anında değiştirilir. Gazebo için sonraki derste ayrı fizik modeli gerekir. E0 üzerinde derleme ve çalışma testi yapılmalıdır.

## V0.10.1 — Sanal sürüş
Eski süreçleri durdur. rpull, rmodel deps; eksik varsa rmodel install, tekrar rmodel deps; rbuild.
Terminal 1: rmodel launch
Terminal 2: rmodel rviz (Fixed Frame odom; RobotModel /robot_description; TF)
Terminal 3: rmodel drive 0.1 0.0 (ileri), Ctrl+C, rmodel drive 0.0 0.8 (yerinde dönüş), Ctrl+C, rmodel drive -0.1 0.0 (geri). Aynı anda yalnız bir komut yayıncısı çalıştır. Ctrl+C sonrasında 0.5 s komut zaman aşımıyla durur; rmodel stop sıfır Twist gönderir.
Terminal 4: rmodel joints veya rmodel tf odom base_link veya rmodel odom.
Sürüş komutları gerçek robotla karışmaması için /model/cmd_vel; odometri /model/odom. Modelde odom -> base_link TF yayınlanır. Diğer robot model süreçlerini aynı ROS domain'de kapat.
Tekerlek yarıçapı 0.05 m, iz genişliği 0.36 m. Sol/sağ doğrusal hız v +/- w*b/2; açısal hız v_teker/r. Sınırlar +/-0.25 m/s ve +/-1.5 rad/s. Dört tekerlek continuous joint, görünür turuncu işaretlerle dönme gösterilir. Gövde konumu ideal kaymasız kinematikle entegre edilir; gerçek palet kayması veya dinamik model yoktur. E0 testi bekleniyor.
