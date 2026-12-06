# 03 — C++ Subscriber ve paket

Dosya: src/vacuum_cpp/src/pressure_subscriber.cpp.
Paket: vacuum_cpp. Derleme: rbuild. Çalıştırma: rsub.

| C++ | Python karşılığı |
|---|---|
| #include | import (benzer amaç, farklı mekanizma) |
| rclcpp::init(argc, argv) | rclpy.init() |
| Node::make_shared | Node() |
| create_subscription<T>() | create_subscription() |
| msg->data | msg.data |
| RCLCPP_INFO | get_logger().info() |
| rclcpp::spin | rclpy.spin |
| rclcpp::shutdown | rclpy.shutdown |

auto: tip çıkarımı. :: kapsam operatörü. -> işaretçi üzerinden üye erişimi. Lambda: isimsiz fonksiyon; [logger] logger'ı değerle yakalar. ConstSharedPtr mesajı salt okunur biçimde paylaşır. Subscriber nesnesi spin süresince hayatta kalmalıdır.

package.xml paket kimliği ve bağımlılıkları; CMakeLists.txt derleme talimatlarıdır. find_package paketleri bulur, add_executable hedef oluşturur, target_link_libraries kütüphaneleri bağlar, install hedefi yerleştirir, ament_package ROS 2 paketini kaydeder.

Colcon derleme sürecini yönetir; CMake yapılandırır; Compiler kaynak kodu derler; Linker kütüphaneleri bağlar. build/ ara dosyalar, install/ çalıştırılabilirler, log/ derleme kayıtlarıdır. source install/setup.bash derleme değildir, ortamı tanıtır.

Terminal 1: rpub. Terminal 2: rsub. Terminal 3: rstatus. Beklenen: /pressure_node, /pressure_subscriber; /vacuum_1 için 1 Publisher ve 1 Subscriber. Diğer aboneler çalışıyorsa sayı değişebilir.

Deney: Publisher'ı kapat; Subscriber beklemeye devam eder. Python'daki basıncı değiştirip yeniden başlat; C++ kodunu derlemeden yeni veriyi alır. C++ kaynak kodu değişirse rbuild gerekir.
