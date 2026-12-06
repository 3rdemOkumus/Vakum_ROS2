# Vakum_ROS2

Denetim robotu hareket, sensör verileri, fiziksel yapı ve simülasyon çalışmaları.

## V0.3.1 — ROS 2 uygulamalı eğitim altyapısı

CachyOS / Fish, ROS 2 Lyrical (RoboStack/Pixi). İlk deneyler: Node, Python Publisher, C++ Subscriber ve kısayollar. Bu sürüm sanal basınç verisi kullanır; gerçek donanımı sürmez.

### Kurulum ve çalıştırma

Mevcut, çalışır durumdaki Pixi projesi varsayılan olarak `~/ROS2_Robot` dizininde olmalıdır. Başka bir konum için `ROS2_PIXI_DIR` ortam değişkeni kullanılabilir. Pixi manifesti ve lock dosyası E0'dan alınmadığı için bu depo ROS 2 kurulumunun kendisini içermez.

Gerekli araçlar: git, pixi, rclpy, rclcpp, std_msgs, ament_cmake, colcon, CMake ve uyumlu C++ derleyicisi.

```fish
cd ~
git clone https://github.com/3rdemOkumus/Vakum_ROS2.git
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rbuild
```

Bu işlem mevcut rbuild/rpub/rsub/rstatus Fish kısayollarını yeni depoya yönlendirir. Eski çalışma alanının dosyalarını değiştirmez. Yeni terminal açmak gerekmez; kurulum dosyasını mevcut Fish kabuğunda source et.

| Komut | İşlev |
|---|---|
| rnode | İlk Node deneyini başlat |
| rbuild | C++ paketlerini derle |
| rpub | Python sanal basınç sensörünü başlat |
| rsub | C++ Subscriber'ı başlat |
| rstatus | Node, Topic ve vakum haberleşme durumunu göster |
| rpull | GitHub güncellemelerini güvenli fast-forward ile çek |

Terminal 1: `rpub`; Terminal 2: `rsub`; Terminal 3: `rstatus`. Durdurmak için Ctrl+C. İlk deney olan `rnode` ayrı olarak çalıştırılabilir.

Güncelleme: `rpull`, C++ değiştiyse `rbuild`, sonra ilgili Node'ları yeniden başlat. Git pull çalışan programı otomatik güncellemez veya yeniden başlatmaz. Yerel değişiklikler çakışırsa Git çıktısını incele; reset/force kullanma.

### Ders notları

- [00 — ROS 2 teorik temel](ders_notlari/00_teori.md)
- [01 — İlk Node](ders_notlari/01_node.md)
- [02 — Publisher, Timer ve Callback](ders_notlari/02_publisher.md)
- [03 — C++ Subscriber, paket ve derleme](ders_notlari/03_subscriber.md)
- [03.1 — Kısayollar ve GitHub](ders_notlari/03_1_kisayollar.md)

### Dizinler

- 01_node/: ilk Python Node
- 02_publisher/: sanal basınç Publisher
- src/vacuum_cpp/: ament_cmake C++ paketi
- kisayollar/: Bash scriptleri ve Fish kısayolları
- ders_notlari/: Türkçe ders notları
- build/, install/, log/: yerel olarak oluşur, Git'e eklenmez

Sonraki ders: V0.4 — iki vakum odası ve basınç farkı hesabı.

Bu başlangıç sürümü sohbetimizdeki örneklerden yeniden oluşturulmuştur. E0 üzerindeki yerel dosyaların birebir kopyası değildir. E0'da derleme ve haberleşme testi yapılmalıdır.
