# Yan ders 04 — İki vakum odası ve basınç farkı

Ana teori dersi 11 (Python/C++) tamamlandı; sonraki ana konu 12 (Launch ve Parameters). Bu uygulama serisi ayrı ilerler.

## Amaç
Bir Python dosyasından iki bağımsız Node çalıştırmak, C++ Node içinde iki Subscriber ve bir Publisher kullanmak, son ölçümleri saklamak ve Timer ile hesaplamak.

## Çalıştırma
Eski rpub/rsub süreçlerini Ctrl+C ile kapat. Herhangi bir dizinden:
```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rbuild
```
Ayrı terminaller: rpressure 1, rpressure 2, rdiff, rdualstatus. Son terminalde istenirse rdiff_echo. Beklenen P1=5000 Pa, P2=4200 Pa, mutlak fark=800 Pa.

## Mimari
pressure_sensor_1 -> /vacuum_1 -> pressure_difference_node
pressure_sensor_2 -> /vacuum_2 -> pressure_difference_node
pressure_difference_node -> /pressure_difference

3 Node, 3 uygulama Topic'i, 3 Publisher, 2 Subscriber (echo açılırsa 3). Varsayılan ROS Topic'leri bu sayılara dahil değildir. Sensörler 10 Hz, hesaplama 2 Hz. std_msgs/msg/Float32 tüm uygulama Topic'lerinde.

## Python
argparse terminalden oda numarası ve isteğe bağlı basınç alır. f-string Node/Topic adını dinamik oluşturur. Aynı dosya iki ayrı süreçte çalışır. rclpy.init(args=[]) ile argparse'ın işlediği argümanlar ROS'a tekrar verilmez. Basınç sabittir ve gerçek sensörden gelmez.

## C++
std::optional<float> başlangıçta boştur; henüz ölçüm yok anlamına gelir. [&p1] ve [&p2] callback'lerin ilgili değişkeni referansla güncellemesini sağlar. Timer her 500 ms çalışır. if (!p1 || !p2) iki ölçüm gelmeden yayın yapılmasını engeller. *p1 optional içindeki değere erişir. std::abs mutlak farkı verir. publish(msg) sonucu yeni Topic'e gönderir.

## Deney
1. Yalnız rdiff başlat: veri bekler, sonuç yayınlamaz.
2. İki sensörü başlat: 800 Pa.
3. Oda 2'yi Ctrl+C ile durdur, rpressure 2 3500 ile yeniden başlat: 1500 Pa. C++ derlemesi gerekmez.
4. rdiff_echo ile sonucu bağımsız Subscriber olarak izle.
5. Oda 2'yi durdur: hesaplayıcının eski değeri kullanmaya devam ettiğini gözlemle. Bu bilinçli eğitim sınırlamasıdır.

Bu örnek gerçek güvenlik kontrolü değildir. Sensör zaman aşımı, eşzamanlılık, ölçüm geçerliliği, her odanın ayrı basınç sınırları ve donanım güvenliği sonraki tasarım konularıdır. Farkın sıfır olması iki odanın güvenli olduğu anlamına gelmez.
