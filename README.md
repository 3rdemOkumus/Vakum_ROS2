# Vakum_ROS2

Denetim robotu hareket, sensör verileri, fiziksel yapı ve simülasyon çalışmaları.

## Deneysel çalışma sonucu — V0.16 (7 Aralık 2026)

**ROS 2 / Gazebo simülasyon çalışmasını deneysel olarak tamamladım.**

Görüntü İşleme Destekli Yapı Bakım ve Denetim Robotu projemde CATIA
montajımdan başlayarak URDF/SDF modelini, arka millerden tahrik edilen
paletleri ve iki bağımsız vakum odasını simülasyon ortamına aktardım.
0°, 30°, 60° ve 90° eğimlerden oluşan parkur için otonom hareket,
eğime göre vakum kontrolü, kayma ve ilerleyememe denetimi geliştirdim.
Tek ve çift vakum arızası senaryolarını, kontrollü geri dönüş stratejisini
ve tahmini 6S batarya enerji yönetimini de deney kapsamına aldım.

E0 üzerinde normal hareketi ve tırmanışı gözlemledim; 60° platosunu geçip
62,3° geçişinde karşılaştığım çekiş problemi üzerine kontrolü iyileştirdim.
Sonraki çalıştırmada sistemin çalıştığını gözlemledim. V0.16 ile bu
simülasyon geliştirme aşamasını kapatıyorum. 25 çevrimdışı test başarılıdır.
Her arıza senaryosunun canlı sonucu, 90°'deki tam çevrim ve enerji tüketimi
için ayrı CSV/JSON ölçüm kaydı bu depoda sunulmadığından bunları ölçülmüş
başarı olarak değerlendirmiyorum.

Bu sonuç bir **simülasyon ve kontrol algoritması ön doğrulamasıdır**;
gerçek prototipin tırmanma yeterliliği, düşme güvenliği veya batarya ömrü
için nihai onay değildir. Fiziksel prototip ve donanım testleri sonraki
aşamadır.

[Deneyin teknik açıklaması, çalıştırma ve kapanış değerlendirmesi](13_autonomous_climb/README.md)


## V0.18 — Yeni FAX tasarımının Gazebo'ya aktarılması (18 Aralık 2026)

Fanlı, GT2 redüktörlü yeni montaj (`Montaj_duz.step`) simülasyon koduna **dokunmadan**
modele çevrildi: STEP'ten mesh, SDF ve URDF üretiliyor (`15_fax_tasarim/build_fax.py`),
bağlantı/eklem adları eski modelle aynı. Aynı F310 sürüşü ve 30/60/90° dünyaları kullanılıyor
(`rgz fax30|fax60|fax90`).

İlk sonuç: CAD'deki haliyle **30° bile aşılamıyor**, çünkü şasi burnu yerden yalnızca 9 mm
yüksekte ve tamburun önüyle aynı hizada; rampaya paletten önce şasi değiyor. Şasi burnu
yükseltilirse (teşhis amaçlı) eski tasarımla aynı tablo çıkıyor. Ayrıntı, varsayımlar ve
CAD'de bulduğum çakışmalar:

[FAX deney notu](15_fax_tasarim/README.md)


## V0.17 — Keskin geçiş deneyi ve F310 ile elle sürüş (17 Aralık 2026)

V0.16 parkurunda her eğim değişimi 4 m yarıçaplı kavise yayılıyordu. Bu sürümde
**zeminle duvarın keskin birleştiği tek bir köşeyi** ayrı ayrı denedim: 0→30°,
0→60° ve 0→90° için üç bağımsız dünya. Otonom durum makinesi yerine robotu
**Logitech F310** ile elle sürüyorum: LB emniyet tuşu, sol/sağ kol sol/sağ palet,
kollara basmak (L3/R3) ön/arka vakum odasını açıp kapatıyor.

Sonuçlar: 30° keskin köşe vakumsuz bile aşılıyor; 60° yalnızca geçişe girerken
**ön oda kapatılırsa** aşılıyor; 90° keskin köşe rijit gövdeyle hiçbir vakum,
sürtünme, kasnak çapı veya kavis yarıçapı birleşiminde aşılamıyor.

Bunun üzerine gövdeyi ortadan ikiye bölüp aralarına motorlu menteşe koydum
(`--mafsal`): ön parça duvar açısına bükülüp ön vakum odasını duvara
yapıştırınca **90° dik duvara tırmandı**. Menteşe servosunun 10–12 Nm arasında
bir eşiği var; arka oda açık olmadan menteşeyi kaldırmak robotu devirmiyor
ama ön oda duvarı tutmazsa tırmanış olmuyor. Varsayımlar ve sınırlar deney
notundadır; E0 üzerinde fiziksel F310 ile henüz denenmedi.

[Deney kurulumu, kumanda eşlemesi, sonuç tabloları ve sınırlar](14_sharp_transition/README.md)


## V0.11.2 — ROS 2 uygulamalı eğitim altyapısı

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

## Yan ders 04 — İki vakum odası

Eski rpub/rsub süreçlerini Ctrl+C ile kapat. Güncelle:

```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rbuild
```

Ayrı terminallerde rpressure 1, rpressure 2, rdiff ve rdualstatus. rdiff_echo ile sonucu izle. Varsayılan basınçlar 5000 ve 4200 Pa, fark 800 Pa. İsteğe bağlı örnek: rpressure 2 3500. Bu ders gerçek donanım sürmez ve eski ölçüm zaman aşımını henüz denetlemez.

[Ders 04 notları](ders_notlari/04_dual_vacuum.md)

## Yan ders 05 — Özel Message

Güncelleme: rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish, rbuild. Pixi ortamında rosidl_default_generators ve rosidl_default_runtime gereklidir.

Eski Node'ları durdur. Ayrı terminallerde rpressure 1, rpressure 2, rmsg ve rmsgtool read. rmsgtool show şemayı, rmsgtool echo ham mesajı, rmsgtool info Topic bilgisini gösterir. Eski rdiff komutu korunur.

Yeni paket: src/vacuum_interfaces. Mesaj: vacuum_interfaces/msg/VacuumStatus. Topic: /vacuum_status. Python okuyucu: 05_custom_message/status_reader.py.

[Ders 05 notları](ders_notlari/05_custom_message.md)

## Yan ders 06 — Service ve Client

Güncelleme: rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish. Bu ders yalnızca Python ve hazır std_srvs/srv/SetBool arayüzünü kullanır; yeni derleme gerekmez. Pixi ortamında std_srvs bulunmalıdır.

Terminal 1: rservice. Terminal 2: rfan on veya rfan off. rservicetool list|show|type ile Service arayüzünü incele. Service adı /fan_enable. Önceki derslerden bağımsız, sanal fan durumunu değiştirir; gerçek donanım sürmez.

[Ders 06 notları](ders_notlari/06_service.md)

## Yan ders 07 — Action

Güncelleme: rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish, rbuild. Yeni .action tanımı nedeniyle derleme gerekir.

Terminal 1: raction server. Terminal 2: raction move 20; ardından raction move 20 --cancel-at 50. Terminal 3: raction list, raction info, raction show.

Action: /move_distance, tip: vacuum_interfaces/action/MoveDistance. Tamamen sanal ilerleme sayacı; gerçek motor veya odometri yok.

[Ders 07 notları](ders_notlari/07_action.md)

## Yan ders 08 — DDS ve QoS

Güncelleme: rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish. Yeni derleme gerekmez. rqos pub ve rqos sub ile /qos_test üzerinde sıra numaraları gönderilir. rqos info uçların QoS profillerini, rqos rmw aktif RMW kimliğini gösterir.

Reliability uyumu, Volatile/Transient Local ve Keep Last/Depth deneyleri için [Ders 08 notları](ders_notlari/08_qos.md). Gerçek paket kaybı simüle edilmez; gerçek donanım sürülmez.

## Yan ders 09 — Launch ve Parameters

Güncelleme: rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish, rbuild. Yeni vacuum_bringup paketi launch, launch_ros ve ros2launch gerektirir.

Terminal 1: rlaunch. Dört Node tek komutla başlar. Terminal 2: rparam get /pressure_sensor_2 pressure_pa; rparam set /pressure_sensor_2 pressure_pa 3500.0. Varsayılan YAML: src/vacuum_bringup/config/robot.yaml. Çalışma sırasında değiştirilen değerler dosyaya otomatik yazılmaz.

[Ders 09 notları](ders_notlari/09_launch_parameters.md)

## Yan ders 10 — URDF, Xacro ve TF2

Güncelleme: rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish, rmodel deps, eksik varsa rmodel install, rbuild. Yeni vacuum_description paketi xacro, robot_state_publisher, tf2_ros ve sensor_msgs gerektirir.

Terminal 1: rmodel launch. Terminal 2: rmodel tf base_link camera_link. Terminal 3: rparam set /camera_joint_state camera_angle_deg 30.0. rmodel xml, rmodel joints, rmodel static ile verileri incele. İsteğe bağlı rmodel rviz (RViz2 kuruluysa).

V0.10.1: dört döner tekerlek, kamera ve ideal diferansiyel sürüş. rmodel drive 0.1 0.0 ileri, rmodel drive 0.0 0.8 yerinde dönüş; Ctrl+C ile komut yayınını kes. 0.5 s zaman aşımı. rmodel rviz içinde Fixed Frame odom seç. /model/cmd_vel ve /model/odom eğitim amaçlıdır. Fizik simülasyonu veya gerçek CAD değildir.

[Ders 10 notları](ders_notlari/10_urdf_xacro_tf2.md)

## Yan ders 11 — Gazebo

Gazebo varsayılan olarak ~/Gazebo_Jetty_Test Pixi ortamından, ROS 2 komutları ~/ROS2_Robot ortamından çalışır; bridge bu ortamda, eski ~/ROS2_Egitim ortamında veya Gazebo ortamında aranır. ROS2_BRIDGE_DIR ile açıkça seçilebilir. rgz launch önceki XCB/AMD DRM ayarlarını uygular. Farklı Gazebo dizini için ROS2_GAZEBO_DIR kullan. GUI açılmazsa rgz intel, sonra rgz software denenebilir. MESA-EGL uyarısı tek başına simülasyonun durduğunu göstermez; rgz topics ile kontrol et. RViz alternatifidir. rpull, source ~/Vakum_ROS2/kisayollar/setup_fish.fish, rgz deps. Terminal 1: rgz launch; Terminal 2: rgz bridge; Terminal 3: rgz drive 0.1 0.0. Bridge yoksa rgz install veya rgz native-drive 0.1 0.0 (ROS olmadan test). Yeni derleme gerekmez. SDF dünyası 11_gazebo/vacuum_lab.sdf. Dört fiziksel tekerlek, hareketli kamera, görsel paletler. Gerçek vakum fiziği yoktur.

[Ders 11 notları](ders_notlari/11_gazebo.md)

Ana teori ve yan uygulama serisi ayrı takip edilir. Ana teoride sıradaki konu 12 — Launch ve Parameters.

Bu başlangıç sürümü sohbetimizdeki örneklerden yeniden oluşturulmuştur. E0 üzerindeki yerel dosyaların birebir kopyası değildir. E0'da derleme ve haberleşme testi yapılmalıdır.

## CAD tabanlı robot simülasyonu — V0.13

CATIA'da tasarladığım vakumlu yapı bakım ve denetim robotunun gerçek montajını
STEP formatından ROS 2 URDF ve Gazebo SDF modeline dönüştürdüm. Parça geometrilerini
koruyarak 91 katı gövdeden 25 STL mesh, 10 link ve 9 joint oluşturdum.
Bu çalışmada kamera kulesinin bulunduğu yönü ön kabul ettim ve tahriki yalnızca
arkadaki iki kasnağa uygulayacak şekilde düzenledim. Ön kasnaklar palet hareketini
takip eder; paletlerin zeminle teması Gazebo'nun TrackController sistemi üzerinden
modellenir. Görsel pabuç hareketini palet odometrisiyle senkronize ettim.

İki bağımsız vakum odasının basınç farkından oluşan basma kuvvetini F = ΔP × A
bağıntısıyla hesaplayıp Gazebo ortamında ayrı ayrı uygulanabilir hale getirdim.
Bu deney yatay zeminde hareket ve normal kuvvet etkisini değerlendirmek içindir;
gerçek emiş, sızdırmazlık ve palet deformasyonu henüz simüle edilmez.

Güncelleme ve başlatma: `rpull`, `rgz cad`. Eksik Python bağımlılığı için
`rgz cad-deps`. Hareket: `rgz native-drive 0.1 0.0`. Vakum:
`rgz vacuum front 2500`, `rgz vacuum rear 5000`, `rgz vacuum both 0`.

[CAD simülasyonu, deney adımları ve teknik açıklama](12_cad_gazebo/README.md)

## Otonom tırmanış deneyi — V0.14

Mevcut CAD montajımı koruyarak 0°, 30°, 60° ve 90° yüzeylerden oluşan sürekli
bir parkurda çift vakum odasının ve arka tahrik millerinin yeterliliğini
incelemek için ayrı bir Gazebo fizik deneyi oluşturdum. Eşdeğer yuvarlanma
teması, tork sınırlı tahrik, yüzeye bağlı vakum kuvveti ve ROS 2 durum makinesi
kullanıyorum. Dik yüzeyde bekleyip aynı parkur üzerinden geri dönerek tur
tamamlanıyor; basınç kaybı ve ilerleyememe durumlarında hareket kesiliyor.

Güncelleme: `rpull`. Terminal 1: `rgz climb`; Terminal 2: `rgz climb-bridge`;
Terminal 3: `rgz climb-auto --cycles 1`. Gerekirse `rgz climb-deps`.
Teorik kontrol: `rgz climb-check`. Sürekli çevrim için `rgz climb-auto`.
Çevrimdışı testler geçti; gerçek Gazebo tırmanışının başarısı henüz ölçülmedi.

[Otonom tırmanış: hesaplar, varsayımlar, çalışma ve deney kriterleri](13_autonomous_climb/README.md)


V0.14.1: E0 Jetty/DART çökmesi için parkur çarpışmaları OBJ yerine kutu
geometrileriyle oluşturulur; ön kasnaklar pasiftir (DART mimic desteklemiyor).
CachyOS için eski entegre GPU ayarlarıyla `rgz climb-intel` eklendi.
Önce `rgz climb-server` ile fizik motorunu doğrula.


V0.15: Eğim bazlı sürekli otomatik vakum hedefi, pasif palet tork aktarımı,
44+44 hareketli görsel pabuç, yanal/yön kontrolü ve hızlı analitik parkur
izdüşümü. Terminal 1: `rgz climb-intel --rtf 2`; Terminal 2:
`rgz climb-bridge`; Terminal 3: `rgz climb-auto --cycles 1 --speed 0.065`.
Motor sınırı korunur; simülasyon zaman katsayısı ayrı parametredir.
14 çevrimdışı test geçti, V0.15 canlı deney sonucu henüz doğrulanmadı.


V0.15.1: E0 NO_PROGRESS kaydı üzerine düşük ataletli teker kontrolü
filtreli gövde hızı PI ve sınırlı tork rampasına geçirildi. Yatay motor
arızasında gereksiz azami vakum kaldırıldı. Terminalde tork, açısal hız,
kayma, watchdog bilgisi var. 16 çevrimdışı test; canlı tekrar gerekli.


V0.15.2: E0'da 60° platosu geçildi, 62,3° kavisinde kayma ve geri yuvarlanma
görüldü. Yüksek eğimde hız azaltma, basınç payı, kayma geri beslemesi
ve sınırlı RECOVER durumuyla kontrollü yeniden deneme eklendi.
19 çevrimdışı test geçti; yeni canlı deney sonucu henüz ölçülmedi.


V0.16: Tek oda arızasında sağlam odalı DEGRADED sürüş denemesi, çekiş
yetersizse güvenli geri dönüş, manuel çift arızada EMERGENCY geri iniş
girişimi, rastgele arıza + seed ve 6S batarya SOC/Wh/güç modeli.
`rgz climb-intel --rtf 2 --battery-ah 6 --soc 100`,
`rgz climb-bridge`, `rgz climb-auto --cycles 1 --fault random`.
Manuel arıza: `rgz climb-fault front|rear|both`. 25 çevrimdışı test
geçti. Simülasyon geliştirme aşaması tamamlandı; senaryo bazında canlı
ölçüm kayıtları ve fiziksel prototip doğrulaması ayrı tutulmaktadır.
