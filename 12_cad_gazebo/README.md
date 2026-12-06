# CAD → URDF → Gazebo | Montaj V1

Kaynak: `ROS2_Montaj_Deney/Montaj_V1.step.stp` (CATIA V5 AP203).
91 katı gövde, montaj koordinatları korunarak 25 metre ölçekli STL
görsel mesh dosyasına dönüştürüldü. Renkler simülasyon için atanmıştır.

## Çalıştırma (CachyOS + mevcut Pixi ortamları)

Önce açık olan eski Gazebo simülasyonunu kapat. Depoyu güncelle:

```bash
git pull --ff-only
rgz cad
```

`rgz` takma adı yoksa, depo kökünden `bash kisayollar/gazebo_tools.sh cad`.
Grafik sürücü hatasında `rgz cad-software`; GUI olmadan `rgz cad-server`.
Mevcut Gazebo Jetty ortamı ve XCB / DRM ayarları kullanılır.

İkinci terminal (ROS gerekli değil):

```bash
rgz native-drive 0.1 0.0
rgz native-drive 0.0 0.6
rgz native-stop
```

İstersen ayrı terminalde `rgz bridge` ve üçüncü terminalde:

```bash
rgz drive 0.1 0.0 3
rgz odom
rgz joints
```

Bu deney önceki dersle aynı `/vacuum_sim/cmd_vel`, `/vacuum_sim/odom`,
`/vacuum_sim/joint_states` topic'lerini kullanır; iki dünyayı eşzamanlı
çalıştırma. Gazebo modelinin doğrudan çalışması için ROS build gerekmez.

## Dosyalar

- `src/vacuum_cad_description/urdf/vacuum_cad_v1.urdf`: ROS 2 kinematik modeli.
- `src/vacuum_cad_description/model.sdf`: Gazebo Sim modeli; URDF ile aynı mesh, link, eklem ve kütle değerleri.
- `src/vacuum_cad_description/meshes/`: gerçek CAD üzerinden oluşturulan STL.
- `cad_lab.sdf`: zemin, ışık, fizik ve CAD modelini içeren dünya.
- `generate_model.py`: FreeCAD Python ile kaynak STEP'ten iki modeli ve STL'leri yeniden üretir.
- `check_model.py`: ROS/Gazebo kurulu olmadan model yapısı ve STL kontrolü.

```bash
python3 12_cad_gazebo/check_model.py
```

İsteğe bağlı ROS 2 paketi: mevcut ROS 2 ortamında `colcon build --packages-select vacuum_cad_description`.
URDF'de mesh yolları `package://vacuum_cad_description/meshes/...` şeklindedir.
Gazebo SDF ise `model://vacuum_cad_description/meshes/...` kullanır.

## Mekanik model ve kabuller

- Base koordinatı CAD'deki (280, -146, -34) mm; ROS +X kamera yönüne, +Y sola, +Z yukarı bakar.
- Dört kasnak ekseni CAD'den: ön/arka X = +/-230 mm; sol/sağ Y = +/-173.5 mm; Z = 0. Dönüş ekseni (0,1,0).
- 10 link, 4 continuous + 5 fixed joint. Kamera kulesi, vakum odaları ve paletler sabit bağlanır.
- Montaj görsel boyutu yaklaşık 580 × 416 × 177 mm.
- Kütle ~6.069 kg: geometrik hacimler ve varsayılan Al/PETG/çelik/kauçuk yoğunlukları; malzeme/kütle ölçümü değildir. Ataletler kutu yaklaşımıyla hesaplanır.
- Kasnak silindirik yüzey yarıçapı 31.5 mm. İlk deneyde palet zarfını temsil eden 38 mm efektif tekerlek çarpışma yarıçapı kullanılır. Palet mesh'i sabit görünür; palet segmentleri dönmez.
- Dört tekerlekli diferansiyel sürüş, gerçek palet dinamiği değildir. Vakum emişi, duvara tutunma, fan akışı ve kamera sensörü bu sürümde simüle edilmez. Kamera kulesi sabit olduğu için eski `rgz camera` burada geçerli değildir.
- Çarpışmalar basit kutu/silindirlerle modellenir. Mevcut 11. ders davranışı değişmez.
- XML, tüm STL referansları, eklem koordinatları, kütle/atalet pozitifliği, mesh boyutları ve bash sözdizimi kontrol edilmiştir. Gazebo/ROS 2 çalışma zamanı testi kullanıcı ortamında yapılmalıdır.
