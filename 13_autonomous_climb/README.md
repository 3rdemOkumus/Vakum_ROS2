# V0.14 — Otonom eğimli yüzey ve vakum deneyi

## Amacım

Görüntü İşleme Destekli Yapı Bakım ve Denetim Robotu projemde, CATIA'da
oluşturduğum montajın eğimli yüzeylerde ve dik duvarda ilerleyip ilerleyemeyeceğini
üretime geçmeden önce deneysel olarak incelemek istedim. Önceki V0.13 URDF/SDF
dosyalarını ve tüm CAD geometrilerini değiştirmeden yeni bir Gazebo dünyası,
tork sınırlı bir hareket modeli ve ROS 2 otonom kontrol düğümü hazırladım.

Bu çalışmada hareketi yalnızca arka sağ ve arka sol tahrik millerine uyguladım.
V0.14.1 sürümünde Jetty DART mimic kısıtını desteklemediğinden ön miller
pasif yuvarlanan kasnaklardır; ideal palet tork aktarımı bu deneyde temsil edilmez. Palet pabuçlarının gerçek
esnekliği, temas basıncı dağılımı ve deformasyonu bu deneyde modellenmemiştir.
Dört eşdeğer yuvarlanma teması (38 mm dış yarıçap, 55 mm genişlik) kullanarak
Gazebo'nun temas kuvvetleriyle tahrik elde ediyorum. V0.13'teki ideal
TrackController hız komutu bu deneyde kullanılmaz; bu modelde görsel palet
mesh'i sabittir, kasnaklar döner. Amacım tork ve yüzey tutunma sınırlarını
incelemektir; orijinal URDF ve yatay deney aynen durmaktadır.

## Deney parkuru

Yatay başlangıç → 0°–30° geçişi → 30° plato → 30°–60° geçişi →
60° plato → 60°–90° geçişi → 90° dik yüzey → 5 saniye tutunma →
aynı yol üzerinden geri iniş → 2 saniye bekleme → yeniden tırmanış.

- Yüzey genişliği: 1,20 m; kavis yarıçapı: 4 m; yüzey örnek aralığı ≤25 mm.
- Parkur uzunluğu: 11,58 m; robot merkezinin tek yön hareketi yaklaşık 10,18 m.
- Hedef hız: 0,045 m/s. İdeal tek tur süresi yaklaşık 7,7 dakika (simülasyon zamanı).
- Yerçekimi: 9,81 m/s², dünya -Z yönünde. Gazebo fizik adımı 1 ms.
- Ani köşe yerine kavis kullandım; DART uyumluluğu için 88 kutu temas
  yüzeyi (kavislerde en fazla 75 mm) ile yaklaşım yaptım. Robotun bütün gövdesini
  konum komutuyla taşımıyorum, yerçekimini değiştirmiyorum. Vakum yalnızca
  yüzeye normal kuvvet, motor yalnızca eklem torku üretir.
- Düşen robotu görebilmek için parkurun altında ayrı bir yakalama zemini vardır.

## Eski tasarım hesapları ve simülasyon varsayımlarım

Tasarım ara raporumdaki seçilmiş motor ve fan değerlerini esas aldım.
Önceki RevD mekanik hesap raporundaki aktarım verimi, normal kuvvet aktarım
katsayısı ve conta direncini deneysel varsayım olarak kullandım.

| Parametre | Değer |
|---|---:|
| CAD modelinden tahmini toplam kütle | 6,069 kg |
| Yerçekimi kuvveti | 59,54 N |
| Motor | 2 × NFP-36GP-3429-OEN, 24 V, 139:1 |
| Motor redüktör çıkışı (anma) | 1,96 Nm, 41 rpm |
| Harici kasnak aktarımı | 18T → 36T, 2:1 |
| Aktarım verimi (varsayım) | 0,85 |
| Her arka tahrik mili anma torku sınırı | 3,332 Nm |
| Mil hızı sınırı | 20,5 rpm, 2,147 rad/s |
| Palet kasnak hatve yarıçapı / eşdeğer dış yarıçap | 31,5 / 38 mm |
| Hatveye göre teorik hız sınırı | 0,0676 m/s |
| Fan | 2 × Wonsmart WS7040AL-24-V200 |
| Her odanın etkin alanı | 0,04 m² (200 × 200 mm) |
| Hedef bağıl basınç farkı | 5.000 Pa/oda |
| İdeal / etkin normal kuvvet (oda başına) | 200 / 140 N |
| Normal kuvvet aktarım katsayısı (varsayım) | 0,70 |
| Sürtünme katsayısı (varsayım, ölçülmedi) | 0,60 |
| Toplam conta hareket direnci (varsayım) | 12 N |
| Hedef tutunma emniyet oranı | 2,0 |
| Motor seçimi kontrol katsayısı | 1,7 |

Fan için 5 kPa tasarım referansını kullandım. Yaklaşık 6 kPa azami statik
basınç, akış varken garanti edilen basınç değildir. Fan debi-basınç eğrisi,
kaçak, hava hacmi, PWM ve akım modeli ölçülerek sonraki sürümde eklenmelidir.
6,069 kg değeri gerçek tartım değil, mevcut CAD modelinin tahmini kütlesidir.

### Kuvvet dengesi

P burada ortam basıncına göre pozitif vakum farkıdır.

    F_vakum,i = eta_normal * A * P_i
    N = max(0, m*g*cos(theta) + F_vakum,1 + F_vakum,2)
    F_ihtiyac = m*g*abs(sin(theta)) + F_conta
    F_surtunme = mu*N
    T_mil = 1.96 * 2 * 0.85 = 3.332 Nm (her motor)
    F_motor = 2*T_mil/r = 175.37 N
    S = min(F_surtunme, F_motor) / F_ihtiyac

| Eğim | Normal yük (N) | Gerekli çekiş (N) | Sürtünme kapasitesi (N) | S | Eşit oda basıncı, S≥2 için (Pa) |
|---:|---:|---:|---:|---:|---:|
| 0° | 339,54 | 12,00 | 203,72 | 14,61 | 0 |
| 30° | 331,56 | 41,77 | 198,94 | 4,20 | 1.565 |
| 60° | 309,77 | 63,56 | 185,86 | 2,76 | 3.252 |
| 90° | 280,00 | 71,54 | 168,00 | 2,35 | 4.258 |

Dik yüzeyde gereken nominal mil torku motor başına yaklaşık 1,36 Nm'dir.
1,7 seçim katsayısı ile 2,31 Nm olup 3,332 Nm anma sınırının altındadır.
Tam basınçta 90° için S≥2 şartını sağlayan asgari teorik sürtünme katsayısı
yaklaşık 0,511'dir. Tek oda 5 kPa kaldığında S yaklaşık 1,17'ye düşer;
dolayısıyla tek odalı durumda tırmanmaya devam etmiyorum.

Bu tablo sürekli, yarı-statik ve ideal yük paylaşımı hesabıdır. Kavis geçişleri,
ağırlık merkezi, ani yük aktarımı, temas kaybı ve kayma Gazebo deneyinde
ayrıca gözlenmelidir. Üretim veya gerçek dik yüzeye çıkma onayı değildir.

## Vakum / motor / ROS 2 mimarisi

- Gazebo Python System odaların gerçek dünya pozlarını ve en yakın parkur
  yüzeyini hesaplar. 0–10 mm model conta aralığında tam, 10–25 mm arasında
  azalan, 25 mm üzeri veya 15° hizalama hatasında sıfır etki kullanılır.
  Basınç oluşumu 0,4 s, kayıp 0,15 s birinci derece zaman sabitiyle temsil edilir.
  Boşlukta etkili emiş kuvveti sıfırdır. Bu geometrik conta modeli CFD değildir.
- Yalnızca arka iki eklem Gazebo Joint.set_force ile sürülür. PI hız kontrolü,
  yerçekimi torku önbeslemesi ve ±3,332 Nm sınırı bulunur. Conta direnci
  gerçek hareket yönünün tersine uygulanır. Komut zaman aşımı 1,5 s.
- ROS 2 düğümü `autonomous_climb`, `/climb/state` üzerinden simülasyondaki
  konum, eğim, gövde yönelimi, basınç, kayma tahmini ve motor komut torkunu alır.
  `/climb/command` üzerinden hız ile iki ayrı basınç hedefini gönderir.
  ros_gz_bridge, String ile Gazebo StringMsg dönüşümünü yapar.
- DURUMLAR: PRECHARGE → ASCEND → HOLD → DESCEND → BOTTOM → tekrar veya DONE.
  Güvensiz durumda FAIL: ilerleme durur, sağlam odaların basıncı korunur.
  Başlangıçta ön dolum, güvenlik oranı <2, yüzey kaybı, 8 s ilerleyememe,
  90° tutunma sırasında 8 cm'den fazla kayma, telemetri zaman aşımı izlenir.
  Basınç kaybı 1 s sürerse FAIL kilitlenir. Operatör simülasyonu yeniden başlatmalıdır.
- Her 0,1 s simülasyon zamanında veri yayınlanır. Gazebo fizik adımları ve
  ROS 2 denetimi birbirinden ayrıdır. Bu deneyde ROS 2 SLAM veya IMU donanım
  sensörü yoktur; eğim ve konum simülasyon gerçek durumundan elde edilir.
  Kontrolcü gerçek donanıma doğrudan aktarılmamalıdır.

## E0 / CachyOS üzerinde çalışma

Mevcut Git deposunu güncelledikten sonra üç terminal açıyorum.

```bash
cd ~/Vakum_ROS2
git pull --ff-only
rgz climb-check
```

Gazebo Python modülleri eksikse bir kere:

```bash
rgz climb-deps
```

**Terminal 1 — Gazebo:** `rgz climb`

CachyOS grafik sorununda önce `rgz climb-intel` (eski entegre GPU/XCB/DRM
çözümü); yalnız fizik için `rgz climb-server`.
Dünya her çalıştırmada mevcut SDF modelinden `.runtime/climb.sdf` olarak
üretilir. Parkur görseli ve çarpışma geometrisi aynı kutulardır; OBJ kullanılmaz.
CAD mesh yolları aynıdır.
Gazebo Jetty / Sim 10, gz-transport 15 ve ilgili Python bağları gerekir.

**Terminal 2 — ROS 2/Gazebo köprüsü:** `rgz climb-bridge`

Köprü kurulu değilse `rgz install`. Gazebo ile uyumlu Jetty köprüsü
gereklidir. ROS 2 Lyrical Pixi ortamı mevcut kısayollardan seçilir.

**Terminal 3 — otonom kontrol:**

```bash
rgz climb-auto --cycles 1
```

Bir tur sonunda DONE / sabit tutunma komutu gönderilir; kontrolü durdurmak
için Ctrl+C. Sonsuz tur için `rgz climb-auto`. Yeni deneyden önce önceki
otonom düğümü durdurup Gazebo dünyasını kapatarak yeniden başlatıyorum.
Tek oda arızası deneyi:

```bash
rgz climb-auto --cycles 1 --fault rear
```

Bu senaryoda yüzey eğimi 85° olduğunda arka oda basınç hedefi 0 Pa'ya düşer.
Amaç arızayı algılamak ve ilerlemeyi kesmektir; robotun düşmeyeceği garanti
edilmez. Bu arıza yalnız Gazebo içindir, fiziksel robot üzerinde denenmemelidir.

### Deneyin tamamlanma ölçütleri

1. Sırasıyla 0°, 30°, 60° ve 90° yüzeylerin her biri görülmeli; gövde
   eğimi ilgili yüzeye ±4° içinde olmalı.
2. 90°'de en az 5 s tutunmalı, 8 cm'den fazla yer değiştirmemeli,
   çıkışta hız ≤0,01 m/s olmalı.
3. Tork komutları anma sınırı içinde kalmalı; S <2 olduğunda ilerleme komutu kesilmeli.
4. Başlangıç noktasına geri dönüp bir tam turu DONE ile bitirmeli.
5. Ayrı arıza deneyinde yetersiz tutunma tespit edilip FAIL durumuna geçilmeli;
   düşme olup olmadığı ayrıca incelenmeli.

`logs/climb_*.csv` telemetriyi, düğüm kapatıldığındaki `logs/climb_*.json`
sonucu, azami yüzey/gövde eğimini ve tamamlanan turu içerir. Tork sütunları
komut torkudur, tork sensörü ölçümü değildir. Kayma sütunu arka teker
açısal hızından tahmin edilir.

## Doğrulama durumu

```bash
python 13_autonomous_climb/test_climb.py
python 13_autonomous_climb/physics.py
```

Dokuz çevrimdışı test: DART uyumlu parkur, kuvvet bütçesi, parkur geometrisi, CAD link/mesh
korunumu, otonom durum makinesi, vakum arızası, ilerleyememe, yüzey kaybı,
dik duvarda kayma. Sentetik veriyle doğrulanan kontrol davranışı gerçek
Gazebo tırmanışı değildir. Bu sürüm hazırlanırken çalışma ortamında Gazebo
ve ROS 2 çalıştırıcısı bulunmadığından canlı dinamik test **henüz yapılmadı**.
Teorik olarak nominal koşullarda 90° için kuvvet bütçesi yeterli görünüyor.
Nihai deneysel karar için E0 üzerinde CSV ve JSON sonuçlarının oluşması gerekir.

Teknik referanslar: [Gazebo Sim 10 Python API](https://gazebosim.org/api/sim/10/python_interfaces.html),
[Gazebo Sim 10 sistem eklentileri](https://gazebosim.org/api/sim/10/createsystemplugins.html),
[ROS-Gazebo bridge](https://github.com/gazebosim/ros_gz/tree/ros2/ros_gz_bridge).


### V0.14.1 — E0 başlatma hatası düzeltmesi

E0 üzerinde V0.14'te PythonSystemLoader başarıyla yüklendi. Ancak DART
parkur OBJ'sinde normal sayısı uyumsuzluğu ve mimic desteği eksikliği
bildirdi; ODE çarpışma adımında abort oluştu. Parkuru kutu çarpışma
geometrisine geçirdim, unsupported mimic etiketlerini yalnızca tırmanış
SDF'sinden kaldırdım. Orijinal CAD modeli ve V0.13 deneyi korunuyor.

Arayüzde Qt/GLX ve EGL/Ogre bağlamı hataları ayrı bir problemdir.
Eski çalışan entegre GPU/DRM ayarlarını `rgz climb-intel` ile etkinleştiriyorum.
Önce `rgz climb-server` ile fiziğin açık kaldığını kontrol edip ardından
Ctrl+C ile kapatarak arayüzü başlatıyorum. Bu düzeltmenin E0 üzerinde
canlı fizik ve GUI doğrulaması henüz yapılmadı.
