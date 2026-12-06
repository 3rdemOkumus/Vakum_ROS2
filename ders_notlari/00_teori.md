# 00 — ROS 2 teorik temel

## ROS 2 ve mimari
ROS 2 bir işletim sistemi değil, robot yazılımlarını modüler ve dağıtık biçimde geliştirmeye yarayan altyapıdır. Node belirli bir işi yapar; bir Node bir dosya veya süreç olmak zorunda değildir. Bir Node birden çok Publisher, Subscriber, Timer, Service ve Action içerebilir. Farklı bilgisayar ve diller uygun ağ/ROS yapılandırmasıyla haberleşebilir. Merkezi ROS master zorunlu değildir.

## Haberleşme
| Kavram | Görev |
|---|---|
| Node | İş yapan yazılım birimi |
| Publisher | Mesaj yayınlayan birim |
| Subscriber | Mesaj alan birim |
| Topic | İsimli haberleşme kanalı |
| Message | Taşınan veri |
| Message Type | Verinin yapısı |
| Callback | Olay gerçekleşince çalıştırılan fonksiyon |
| Timer | Belirli periyotla callback tetikleyen birim |

Topic sürekli/asenkron veri akışı içindir. Birden fazla yayıncı ve abone olabilir. Aynı topic adı, uyumlu mesaj tipi ve QoS gerekir. İki farklı sürüş komutu aynı /cmd_vel'e gönderilirse ROS 2 kendiliğinden öncelik seçmez; komut seçici (ör. twist_mux) tasarlanmalıdır.

## Mesajlar
std_msgs/msg/Bool, Int32, Float32, Float64, String standart örneklerdir. geometry_msgs/msg/Twist, linear ve angular vektörlerini içerir. Diferansiyel/paletli robotta genellikle linear.x (m/s) ve angular.z (rad/s) kullanılır. Özel .msg dosyaları birden çok alanı tek mesajda birleştirebilir.

## Service ve Action
Service: Client request gönderir, Server response döndürür. Örnek: enkoder sıfırlama.
Action: uzun görevlerde Goal, Feedback, Result ve Cancel isteği. Örnek: 20 m tarama. İptal isteği anında duruş garantisi değildir.
Topic: kamera, IMU, basınç ve joystick gibi sürekli veriler.

## DDS ve QoS
DDS, ROS 2'nin yaygın haberleşme altyapısıdır; RMW katmanı middleware'i soyutlar. QoS, haberleşmenin davranışını belirleyen politikalar bütünüdür.
- Reliability: Best Effort yeniden iletim garantisi vermez; Reliable kayıpları telafi etmeye çalışır, uygulamanın her mesajı işlediğini garanti etmez.
- History: Keep Last son N örneği, Keep All kaynak sınırları dahilinde örnekleri saklar.
- Depth: Keep Last için N değeridir; frekans veya süre değildir.
- Durability: Volatile geçmişi yeni abonelere sunmaz; Transient Local uyumlu geç abonelere yayıncıda saklanan geçmişi sunabilir.
- Deadline: beklenen mesaj aralığı; Lifespan: mesajın geçerlilik süresi; Liveliness: yayıncının canlılık bildirimi.
- Reliable isteyen Subscriber, yalnız Best Effort sunan Publisher ile uyumsuzdur. Diğer QoS politikaları da kontrol edilir.

Canlı görüntü için örnek profil: Best Effort, Keep Last, Depth 1, Volatile. Harita gibi geç katılanların son durumu alması gereken veri için Transient Local değerlendirilebilir. 30 Hz yaklaşık 33,3 ms periyottur. Kayıt veya denetim verisinin tümünü saklamak farklı bir tasarım gerektirebilir.

## Proje örneği
İki basınç Node'u /vacuum_1 ve /vacuum_2 üzerinden yayın yapar. Fark hesaplayıcı iki Topic'e abone olur ve /pressure_difference yayınlar. Kontrol, arayüz ve kayıt Node'ları ilgili verileri alabilir. Basınç farkı tek başına güvenliği göstermez: iki odanın ayrı ölçümleri, ölçüm geçerliliği, zaman aşımı ve bağımsız donanım güvenliği gerekir.
