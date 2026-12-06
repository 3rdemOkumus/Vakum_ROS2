# 01 — İlk Node

Dosya: 01_node/ilk_node.py. Çalıştırma: rnode.
Ayrı terminalde ~/ROS2_Robot dizininden:
```bash
pixi run ros2 node list
pixi run ros2 node info /ilk_node
pixi run ros2 topic list
```

rclpy.init(): ROS bağlamını başlatır. Node("ilk_node"): Node oluşturur. get_logger().info(): bilgi kaydı. spin(): hazır olayları/callback'leri işler. destroy_node(): kaynakları temizler. shutdown(): bağlamı kapatır. Ctrl+C ile durdur.

Node adı, dosya adı ve Python değişken adı bağımsızdır. /rosout ve /parameter_events gibi varsayılan Topic'ler görülebilir.

Deney: Node ismini değiştir, yeniden başlat, node list ile doğrula. spin satırını geçici kaldırınca programın kapanmasını gözlemle; sonra eski haline getir.
