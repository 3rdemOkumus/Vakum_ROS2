# Yan ders 08 — DDS ve QoS

Ana teori ayrı ilerler; sıradaki ana konu 12 — Launch ve Parameters.

DDS yaygın ROS 2 haberleşme altyapısıdır. RMW, ROS 2'nin middleware arayüzüdür. QoS, haberleşme politikalarıdır. Bu deneyde /qos_test üzerinde std_msgs/msg/Int32 sıra numaraları kullanılır; gerçek sensör veya motor yoktur.

## Kurulum
Eski deney Node'larını Ctrl+C ile durdur. Herhangi bir dizinde rpull ve source ~/Vakum_ROS2/kisayollar/setup_fish.fish. Bu ders yeni C++ veya özel arayüz içermediği için rbuild gerekmez. rqos rmw aktif RMW uygulamasının kimliğini gösterir.

## Deney 1 — Reliability uyumu
Terminal 1: rqos pub --reliability best_effort
Terminal 2: rqos sub --reliability reliable
Terminal 3: rqos info
Beklenen: iki uç keşfedilir, ancak uyumsuz QoS nedeniyle veri akmaz. Terminal 2'yi Ctrl+C ile durdur, rqos sub --reliability best_effort çalıştır. Mesajlar gelmeye başlar. Reliable Publisher hem Reliable hem Best Effort Subscriber ile reliability bakımından uyumludur. Best Effort Publisher Reliable Subscriber ile uyumsuzdur. Diğer politikalar da uyumlu olmalıdır. Reliable, tüm koşullarda teslimat veya zamanında teslim garantisi değildir.

## Deney 2 — Durability
Her iki Node'u durdur. Terminal 1: rqos pub --count 5
Yayin bitti mesajını bekle; Publisher'ı kapatma.
Terminal 2: rqos sub
Beklenen: geçmiş 1-5 mesajları gelmez (Volatile). Her iki Node'u kapat.
Terminal 1: rqos pub --durability transient_local --count 5
Yayin bitti mesajını bekle; Publisher açık kalmalı.
Terminal 2: rqos sub --durability transient_local
Beklenen: 1-5 mesajları gelir (Reliable, Keep Last 10 varsayılanlarıyla). Transient Local disk kaydı değildir. Publisher kapatılırsa bu deneyde geçmiş veri kaybolur. Volatile Subscriber geçmişi istemez.

## Deney 3 — History ve Depth
Her iki Node'u durdur.
Terminal 1: rqos pub --durability transient_local --depth 3 --count 5
Yayin bitti mesajını bekle, Publisher açık kalsın.
Terminal 2: rqos sub --durability transient_local --depth 10
Beklenen: 3, 4, 5 mesajları gelir. Publisher son 3 mesajı tutar, Subscriber daha büyük depth seçse de önceki iki mesajı geri getiremez. History/Depth farkı tek başına uyumsuzluk yaratmaz.
İsteğe bağlı tekrar: Publisher'ı --history keep_all --durability transient_local --count 5 ile çalıştır. Kaynak limitleri izin verirse 1-5 gelir. Keep All sınırsız bellek demek değildir.

## Kod
QoSProfile(history=..., depth=..., reliability=..., durability=...). create_publisher ve create_subscription son argüman olarak bu profili alır. 5 Hz varsayılanı timer=1/5=0.2 saniyedir. Depth bir mesaj adedidir, frekans veya süre değildir. --count 5 yalnızca timer'ı durdurur; Publisher ve cache yaşamaya devam eder.

## Sınırlar
Sonuçlar DDS tabanlı RMW ve kaynak limitlerine bağlıdır. Bu deney QoS uyumunu ve geç bağlanma davranışını gösterir, gerçek ağ paket kaybı üretmez. Deadline, Lifespan ve Liveliness bu sürümde ayarlanmamıştır. Gerçek robotta veri tazeliği, sensör zaman aşımı, güvenlik kilitlemeleri ve donanım kontrolü ayrıca tasarlanır.
