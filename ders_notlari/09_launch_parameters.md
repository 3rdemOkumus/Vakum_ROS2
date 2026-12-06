# Yan ders 09 — Launch ve Parameters

Ana teorik seri ayrı tutulur: sıradaki ana ders 12 — Launch ve Parameters. Bu belge uygulama dersidir.

## Amaç
İki sanal basınç Publisher'ı, önceki C++ vacuum_status hesaplayıcısı ve Python status_reader tek komutla başlatılır. Yeni vacuum_bringup paketi önceki dersleri değiştirmez. Gerçek donanım yoktur.

## Kurulum
Önce eski Node'ları Ctrl+C ile kapat. Herhangi bir dizinden:
```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rbuild
```
Yeni paket ve kurulum dosyaları için build gerekir. Pixi ortamında launch, launch_ros, ros2launch, rcl_interfaces ve önceki ders bağımlılıkları gerekir.

Terminal 1: rlaunch
Terminal 2: rstatus (Node listesi; diğer durum çıktıları eski derslerden gelebilir).
Terminal 2: rparam list /pressure_sensor_2
Terminal 2: rparam get /pressure_sensor_2 pressure_pa
Terminal 2: rparam set /pressure_sensor_2 pressure_pa 3500.0

Beklenen: P1 5000 Pa, P2 başlangıçta 4200 Pa, fark 800 Pa. Set komutundan sonra P2 3500 Pa ve fark 1500 Pa. Node yeniden başlamaz. Ondalık nokta önemlidir: pressure_pa double tipindedir. Negatif değerler ve sonlu olmayan değerler reddedilir. publish_hz başlangıçta belirlenir ve çalışırken salt okunurdur. Örnek: rparam set /pressure_sensor_2 publish_hz 20.0 reddedilir. Ctrl+C ile launch süreçlerini durdur.

## YAML ve Launch
src/vacuum_bringup/config/robot.yaml iki Node'un parametrelerini içerir. Her Node adı altında ros__parameters bulunur. Node adı YAML ile eşleşmelidir. rlaunch --show-args ile config argümanını incele.
Farklı yapılandırma için varsayılan dosyayı kopyala:
```fish
cp ~/Vakum_ROS2/src/vacuum_bringup/config/robot.yaml ~/robot_test.yaml
nano ~/robot_test.yaml
rlaunch config:=$HOME/robot_test.yaml
```
Önce önceki launch'ı durdur. Bu şekilde yeniden derleme gerekmez. Kaynak paketteki varsayılan YAML'ı değiştirirsen kurulum kopyasını güncellemek için rbuild kullan veya config argümanıyla doğrudan kaynak dosyayı seç.

LaunchDescription, çalıştırılacak eylemlerin listesidir. launch_ros.actions.Node paket ve executable seçer, name ile isim verir, parameters ile YAML yükler, remappings ile aynı sensor kodunun pressure topic'ini iki farklı topic'e bağlar. output=screen logları terminale yönlendirir. Launch süreçleri yönetir; kendi başına Node haberleşmesini veya hazır olma sırasını garanti etmez.

## Parameter kodu
declare_parameter("pressure_pa", 5000.0) parametreyi tanımlar. get_parameter("pressure_pa").value güncel değeri okur. add_on_set_parameters_callback değişiklik isteğini doğrular. Her timer callback güncel basıncı okuduğu için kabul edilen değişiklik bir sonraki yayına yansır. publish_hz için read_only=True kullanılır; timer çalışırken otomatik yeniden oluşturulmaz.

rparam list/get/set/describe/dump ROS 2 param CLI kısayoludur. Parametreler Node'a aittir; Topic değildir. Parametre servisleri üzerinden okunabilir ve değiştirilebilir. Runtime set, YAML dosyasını kendiliğinden değiştirmez; yeniden başlatınca YAML değerleri geri gelir.

## Sınırlar
Sanal değerler pozitif basınç farkı büyüklüğüdür. Basınç sınırı 0–100000 Pa, frekans 0.1–100 Hz; bunlar eğitim amaçlı yazılım sınırlarıdır, donanım limitleri değildir. Hesaplayıcı önceki dersteki gibi son iki ölçümü kullanır, veri yaşını kontrol etmez. Launch güvenlik denetleyicisi değildir; sensör kaybı, süreç hatası ve gerçek fan/motor güvenliği ayrıca tasarlanmalıdır. E0 üzerinde test gerekir.
