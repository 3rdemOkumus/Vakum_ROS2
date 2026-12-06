# Yan ders 05 — Özel Message

Ana teori ayrı ilerler; sıradaki ana konu 12: Launch ve Parameters.

## Amaç
Önceki dersin iki Python sensörünü yeniden kullanıp C++ hesaplayıcıdan üç alanlı bir ROS 2 mesajı yayınlamak ve Python ile okumak. Eski dersin rdiff komutu korunur.

## Mesaj tanımı
src/vacuum_interfaces/msg/VacuumStatus.msg:
```
float32 pressure_1
float32 pressure_2
float32 pressure_difference
```
Alanlar Pa cinsinden pozitif vakum basınç büyüklükleri ve mutlak farktır. .msg bir şema, veri örneği değildir. Bir mesaj birden fazla alan taşıyabilir. Mesaj tipi vacuum_interfaces/msg/VacuumStatus, Topic adı /vacuum_status.

rosidl_generate_interfaces CMake sırasında Python ve C++ dahil desteklenen diller için kod ve type support üretir. package.xml bağımlılıkları colcon'un doğru sırada derlemesini sağlar. Mesaj şeması değişirse ilgili paketler yeniden derlenir ve Node'lar yeniden başlatılır. Üretilen dosyalar Git'e eklenmez.

## Kurulum
Eski süreçleri Ctrl+C ile kapat. Herhangi bir dizinde rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish, rbuild. rosidl_default_generators ve rosidl_default_runtime Pixi ortamında bulunmalıdır. Eksikse ~/ROS2_Robot dizininden uygun RoboStack paketlerini kurmak gerekir; hata çıktısını incele.

## Çalıştırma
- Terminal 1: rpressure 1
- Terminal 2: rpressure 2
- Terminal 3: rmsg
- Terminal 4: rmsgtool read

Dördüncü terminalde Ctrl+C sonrası rmsgtool echo ile ham mesajı incele; rmsgtool show ile şemayı, rmsgtool info ile Topic bilgisini gör. Varsayılan mesaj 5000.0, 4200.0, 800.0. rpressure 2 3500 ile ikinci sensörü yeniden başlatırsan fark 1500.0 olur.

## Kod
C++: #include "vacuum_interfaces/msg/vacuum_status.hpp"; create_publisher<vacuum_interfaces::msg::VacuumStatus>; msg.pressure_1, msg.pressure_2, msg.pressure_difference; publish(msg).
Python: from vacuum_interfaces.msg import VacuumStatus; create_subscription(VacuumStatus, "/vacuum_status", self.on_status, 10); callback içinde alanları oku.

İki sensör 10 Hz Float32 gönderir. C++ Node 2 Hz son ölçümleri bir mesajda yayınlar. Python Node bu mesajı okur. 4 uygulama Node'u, 3 uygulama Topic'i, 3 Publisher ve 3 Subscriber vardır. ROS varsayılan Topic'leri ve CLI aboneleri dahil değildir.

Bir mesajda alanların birlikte taşınması sensörlerin aynı anda ölçüm yaptığı anlamına gelmez. Bu sürüm önceki dersin son ölçüm mantığını korur; zaman aşımı ve gerçek güvenlik kontrolü yoktur. Gerçek donanımı sürmez.
