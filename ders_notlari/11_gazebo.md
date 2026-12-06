# Yan ders 11 — Gazebo fizik simülasyonu (V0.11.2)

RViz'in GLX/OGRE pencere hatası nedeniyle Gazebo Sim alternatifini ekledik. URDF/Xacro ve TF2 dersleri korunur. Bu bağımsız SDF dünyası Gazebo Sim 10 hedeflenerek hazırlanmıştır; önceki kinematik rmodel launch ile birlikte çalıştırma.

## Çalıştırma
Eski deneyleri Ctrl+C ile kapat.
```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rgz deps
```
Terminal 1: rgz launch. Gazebo için önce ~/Gazebo_Jetty_Test/pixi.toml, sonra ROS 2 Pixi ortamı ve sistem PATH kontrol edilir. GUI varsayılan olarak XCB ve mevcutsa önceki AMD DRM LD_PRELOAD ayarını kullanır. rgz x11 aynı uyumluluk yoludur. Farklı Gazebo Pixi projesi için ROS2_GAZEBO_DIR; DRM preload kapatmak için VACUUM_GZ_DRM_PRELOAD=0. ROS 2 komutları ROS2_Robot ortamında kalır; bridge önce orada, sonra eski ROS2_Egitim ve Gazebo ortamlarında aranır. ROS2_BRIDGE_DIR ile ortam seçilebilir. GUI açılmazsa rgz intel (varsayılan GPU, NVIDIA offload değişkenleri temizlenir) veya rgz software (Mesa yazılımsal render denemesi) kullan. Bu alternatifler E0'da doğrulanmamıştır. MESA-EGL uyarıları tek başına çökme kanıtı değildir; rgz topics ve rgz native-drive ile fizik sunucusunu kontrol et. Gazebo Transport sürüm uyumu henüz E0'da doğrulanmamıştır.
Terminal 2: rgz bridge. Eksikse rgz install ile mevcut Pixi ortamına ros-lyrical-ros-gz-bridge eklemeyi dene. Paket veya Gazebo ABI uyumu doğrulanmamıştır.
Terminal 3: rgz drive 0.1 0.0 (3 saniye ileri), rgz drive 0.0 0.8 (3 saniye dön), rgz drive -0.1 0.0 (3 saniye geri). İsteğe bağlı üçüncü sayı süre, en fazla 30 s. Normal bitişte ve Ctrl+C'de sıfır Twist gönderilir; ağ veya süreç çökmesinde durma garantisi yoktur. rgz stop sıfır komut gönderir.
Terminal 4: rgz odom veya rgz joints.
rgz camera 0.5 kamera eklemini radyan olarak komutlar.
Bridge yoksa Gazebo'yu doğrudan test etmek için rgz native-drive 0.1 0.0 (3 s) ve rgz native-stop. Native yol ROS 2 kullanmaz. rgz topics Gazebo Transport konularını listeler.
Yeni dosyalar doğrudan kullanılır; rbuild gerekmez.

## Model
5 kg toplam örnek kütle (3.9 kg gövde, dört 0.25 kg tekerlek, 0.1 kg kamera). Tekerlek yarıçapı 0.05 m, iz genişliği 0.36 m. Tekerlekler fizik motorunda döner, zemin teması gövdeyi hareket ettirir. Palet çizgileri yalnızca görseldir; gerçek palet mekanizması, vakumla tutunma ve kamera görüntüsü yoktur. SDF ayrı bir eğitim modeli, önceki URDF'den otomatik üretilmemiştir. DiffDrive tekerlek odometrisi hesaplar; gerçek konum ölçümü değildir. Sürtünme, atalet ve motor limitleri örnek değerlerdir. Gazebo'daki hareket ve bridge E0'da test edilmelidir.

ROS 2 Twist -> ros_gz_bridge -> Gazebo Transport -> DiffDrive -> fizik motoru -> tekerlekler/gövde.
Gazebo odometri ve joint state -> bridge -> ROS 2.
