# 02 — Publisher, Timer ve Callback

Dosya: 02_publisher/pressure_publisher.py. Çalıştırma: rpub.

- class PressureNode(Node): ROS 2 Node sınıfından miras alır.
- __init__: nesne oluşturulurken çalışır. self: nesnenin kendisi. super(): üst sınıfa erişim.
- create_publisher(Float32, "/vacuum_1", 10): mesaj tipi, Topic, QoS Depth.
- create_timer(0.1, self.publish_pressure): 100 ms periyotla callback planlar.
- Float32(): mesaj oluşturur. msg.data: veri alanı. publish(msg): mesajı gönderir.
- f = 1/T; 0.1 s = 10 Hz. Depth 10 frekans değildir.
- Callback referansı parantezsiz verilir; hemen çağrılmaz.

Ayrı terminalde ~/ROS2_Robot dizininden:
```bash
pixi run ros2 topic info /vacuum_1 -v
pixi run ros2 topic echo /vacuum_1
# Ctrl+C, sonra:
pixi run ros2 topic hz /vacuum_1
```

Beklenen: Float32, 4850.5 Pa (sanal), yaklaşık 10 Hz. echo geçici bir Subscriber oluşturur. Logger tek başına haberleşmenin doğrulandığı anlamına gelmez.

Deney: basıncı 3500.0, periyodu 0.02 (50 Hz), Depth değerini 1 yapıp ayrı ayrı gözlemle. Her değişiklikten sonra Python programını yeniden başlat. Deney değişikliklerini Git'e göndermek zorunda değilsin; güncellemeden önce git diff ile kontrol et.
