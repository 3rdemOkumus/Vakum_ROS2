**V0.17 · 16 Aralık 2026** — [Rijit şasi, tam fan ve kaçak deneyinin sonuçları](SIZDIRMAZLIK.md).
Aşağıdaki V0.16 notları önceki ROS 2 deneyini anlatır.

# V0.16 — Otonom eğimli yüzey ve vakum deneyi

**Durum: Deneysel simülasyon çalışması tamamlandı (7 Aralık 2026).**

## Amacım

Görüntü İşleme Destekli Yapı Bakım ve Denetim Robotu projemde, CATIA'da
oluşturduğum montajın eğimli yüzeylerde ve dik duvarda ilerleyip ilerleyemeyeceğini
üretime geçmeden önce deneysel olarak incelemek istedim. Önceki V0.13 URDF/SDF
dosyalarını ve tüm CAD geometrilerini değiştirmeden yeni bir Gazebo dünyası,
tork sınırlı bir hareket modeli ve ROS 2 otonom kontrol düğümü hazırladım.

Bu çalışmada motor torkunu yalnızca arka sağ ve arka sol tahrik millerine
uyguladım. V0.15'te ön kasnaklar, DART'ın desteklemediği mimic kısıtı yerine
pasif, elastik palet aktarımı ile arka kasnaklardan tork alır. Her tarafta
ön kasnağa uygulanan iç aktarım torkunun eşiti ve tersi arka kasnağa
uygulanır; ikinci motor veya ilave dış çekiş kuvveti yoktur. Dört eşdeğer
yuvarlanma teması (38 mm dış yarıçap, 55 mm genişlik) kullanıyorum.

Her paletin 44 görsel pabucunu arka kasnağın ölçülen dönüşünden
hareket ettiriyorum. Pabuçlar çarpışma geometrisi değildir. Paletin gerçek
esnekliği, temas kuvveti dağılımı ve ayrı ayrı pabuçların fiziksel teması
henüz modellenmiyor. Orijinal CAD URDF/SDF ve yatay V0.13 deneyi korunuyor.

## Deney parkuru

Yatay başlangıç → 0°–30° geçişi → 30° plato → 30°–60° geçişi →
60° plato → 60°–90° geçişi → 90° dik yüzey → 5 saniye tutunma →
aynı yol üzerinden geri iniş → 2 saniye bekleme → yeniden tırmanış.

- Yüzey genişliği: 1,20 m; kavis yarıçapı: 4 m; yüzey örnek aralığı ≤25 mm.
- Parkur uzunluğu: 11,58 m; robot merkezinin tek yön hareketi yaklaşık 10,18 m.
- Varsayılan hedef hız: 0,060 m/s (6 cm/s). İdeal tek tur yaklaşık 5,8 dakika
  simülasyon zamanıdır; `--rtf 2` veya `--rtf 3` ile bilgisayar izin verdiği ölçüde hızlandırılır.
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
| İzin verilen üst bağıl basınç farkı | 5.000 Pa/oda |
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

### Otomatik basınç hedefi — V0.15

Önceki sürümde iki odayı her eğimde 5.000 Pa'ya çalıştırıyordum. Bu
sürümde gereksiz basma kuvvetini ve conta direncini azaltmak için
eğim, bir sonraki 0,30 m'lik parkur eğimi ve her odanın conta
kalitesine göre basınç hedefi hesaplıyorum.

    P_i = clamp(max(P_min, P_gerekli + 350 Pa) / q_i², 0, 5000 Pa)

Tam sızdırmazlık ve nominal parametrelerle plato üzerindeki hedefler:

| Eğim | Her oda hedefi |
|---:|---:|
| 0° | 350 Pa |
| 30° | 1.915 Pa |
| 60° | 3.602 Pa |
| 90° | 4.608 Pa |

Hedefler kademeli değil sürekli hesaplanır. Yükselişte önceden basınç
arttırılır; inişte eğim azaldıkça düşürülür. S < 2 durumunda hareket
kesilir ve sağlıklı odalar azami referansa çıkar. Gerçek uygulanan
normal kuvvet ve basınç Gazebo telemetrisinden takip edilir. Conta
direncini toplam etkin vakumla orantılı azalttım; emniyet hesabında
yine azami 12 N kullandım. Gerçek conta sürtünmesi deneyle ölçülmelidir.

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
dolayısıyla normal S≥2 koşuluyla tırmanmaya devam edemem. V0.16'da
tek oda için ayrı ve daha düşük deneysel eşikle sınırlı hareket deniyorum;
yeterli çekiş yoksa geri dönüşe geçiyorum.

Bu tablo sürekli, yarı-statik ve ideal yük paylaşımı hesabıdır. Kavis geçişleri,
ağırlık merkezi, ani yük aktarımı, temas kaybı ve kayma Gazebo deneyinde
ayrıca gözlenmelidir. Üretim veya gerçek dik yüzeye çıkma onayı değildir.

## Vakum / motor / ROS 2 mimarisi

- Gazebo Python System odaların gerçek dünya pozlarını ve en yakın parkur
  yüzeyini hesaplar. 0–10 mm model conta aralığında tam, 10–25 mm arasında
  azalan, 25 mm üzeri veya 15° hizalama hatasında sıfır etki kullanılır.
  Basınç oluşumu 0,4 s, kayıp 0,15 s birinci derece zaman sabitiyle temsil edilir.
  Boşlukta etkili emiş kuvveti sıfırdır. Bu geometrik conta modeli CFD değildir.
- Her arka motorun PI torku ±3,332 Nm ile sınırlanır; yerçekimi ve conta
  direnci önbeslemesi vardır. Pasif palet iç torku ±3,332 Nm ile sınırlı
  olup ön ekleme +T, arka ekleme -T uygulanır. Arka eklemde toplam
  motor + reaksiyon komutunun SDF sınırı 6,664 Nm'dir; motorun kendi
  sınırı değişmemiştir. Yanal konum ve yön hatası iki arka motorun
  hız hedefleriyle düzeltilir. Komut zaman aşımı 1,5 s.
- Parkur izdüşümünü yaklaşık 464 kısa parçayı her adımda taramak yerine
  7 analitik doğru/yay bölümünde hesaplıyorum. Böylece simülasyon
  işlemci yükünü azaltıyorum. 88 pabuç görseli ölçülen kasnak hareketini
  izler, fizik döngüsüne ilave temas veya kuvvet eklemez.
- ROS 2 düğümü `autonomous_climb`, `/climb/state` üzerinden simülasyondaki
  konum, eğim, gövde yönelimi, basınç, kayma tahmini ve motor komut torkunu alır.
  `/climb/command` üzerinden hız ile iki ayrı basınç hedefini gönderir.
  ros_gz_bridge, String ile Gazebo StringMsg dönüşümünü yapar.
- DURUMLAR: PRECHARGE → ASCEND → HOLD → DESCEND → BOTTOM → tekrar veya DONE.
  Güvensiz durumda FAIL: ilerleme durur, sağlam odaların basıncı korunur.
  Başlangıçta ön dolum, güvenlik oranı <2, yüzey kaybı, 8 s ilerleyememe,
  90° tutunma sırasında 8 cm'den fazla kayma, telemetri zaman aşımı izlenir.
  Bu normal sürüş mantığıdır. V0.16'da kontrollü arıza enjeksiyonu ayrı
  görev durumlarıyla yönetilir (aşağıdaki arıza tablosu). FAIL kilitli kalır;
  operatör yeni deney için simülasyonu yeniden başlatmalıdır.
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

**Terminal 1 — Gazebo:** `rgz climb-intel --rtf 2`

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
rgz climb-auto --cycles 1 --speed 0.065
```

Hız 0,01–0,0676 m/s arasında motor seçimine göre sınırlandırılmıştır.
`--pressure-min 350 --pressure-margin 350 --lookahead 0.30`
varsayılan parametrelerdir. Gerçek zaman katsayısı fiziksel robot
hızını değiştirmez; yalnız simülasyon saatini hızlandırmayı hedefler.
Bilgisayar yetişemezse 2× veya 3× gerçekleşmeyebilir.
Pabuçlar GUI'de marker servisi üzerinden otomatik başlar;
performans kıyaslaması için `VACUUM_CLIMB_PADS=0` ile kapatılabilir.

Bir tur sonunda DONE / sabit tutunma komutu gönderilir; kontrolü durdurmak
için Ctrl+C. Sonsuz tur için `rgz climb-auto`. Yeni deneyden önce önceki
otonom düğümü durdurup Gazebo dünyasını kapatarak yeniden başlatıyorum.
Tek oda arızası deneyi:

```bash
rgz climb-auto --cycles 1 --fault rear
```

Bu senaryoda yüzey eğimi 85° olduğunda arka oda basınç hedefi 0 Pa'ya düşer.
Amaç sağlam odayla kontrollü ilerlemeyi denemek, yeterli çekiş yoksa
geri dönmektir; robotun düşmeyeceği garanti edilmez. Bu arıza yalnız Gazebo içindir, fiziksel robot üzerinde denenmemelidir.

### Deneyin tamamlanma ölçütleri

1. Sırasıyla 0°, 30°, 60° ve 90° yüzeylerin her biri görülmeli; gövde
   eğimi ilgili yüzeye ±4° içinde olmalı.
2. 90°'de en az 5 s tutunmalı, 8 cm'den fazla yer değiştirmemeli,
   çıkışta hız ≤0,01 m/s olmalı.
3. Tork komutları anma sınırı içinde kalmalı; S <2 olduğunda ilerleme komutu kesilmeli.
4. Başlangıç noktasına geri dönüp bir tam turu DONE ile bitirmeli.
5. Tek oda arızasında sağlam oda devrede kalmalı; yeterli çekişte DEGRADED,
   yetersiz çekişte RETREAT seçilmeli. Başlangıca ulaşılırsa SAFE_RETURN.
6. Çift oda arızasında EMERGENCY ile geri hareket denenmeli; yüzey kaybı
   veya kontrol edilemeyen hareket FAIL olarak kaydedilmeli.
7. Batarya rezervi azaldığında RETREAT başlatılmalı, tüketim ve kalan
   enerji kaydedilmeli. Bunlar canlı senaryolar için değerlendirme
   ölçütleridir; bütün maddelerin sağlandığına dair ölçüm iddiası değildir.

`logs/climb_*.csv` telemetriyi, düğüm kapatıldığındaki `logs/climb_*.json`
sonucu, azami yüzey/gövde eğimini ve tamamlanan turu içerir. Tork sütunları
komut torkudur, tork sensörü ölçümü değildir. Kayma sütunu arka teker
açısal hızından tahmin edilir.

## Doğrulama durumu

```bash
python 13_autonomous_climb/test_climb.py
python 13_autonomous_climb/physics.py
```

25 çevrimdışı test: arıza ve batarya görevi, kayma toparlanması, eğim-hız azalması, gövde hızı/tork rampası, adaptif basınç, pasif palet torku, yön kontrolü, gerçek zaman hedefi, analitik izdüşüm, DART uyumlu parkur, kuvvet bütçesi, parkur geometrisi, CAD link/mesh
korunumu, otonom durum makinesi, vakum arızası, ilerleyememe, yüzey kaybı,
dik duvarda kayma. Sentetik veriyle doğrulanan kontrol davranışı gerçek
Gazebo tırmanışı değildir. V0.14.1 E0 üzerinde açıldı ve hareket gözlendi; başlangıçta yavaş ilerleme
gördüm. V0.15.1'de 60° platosu geçildi, 62,3° geçişinde NO_PROGRESS
gözlendi; V0.15.2 iyileştirmesinden sonra sistemin çalıştığını gözlemledim.
Nominal koşullarda 90° için teorik kuvvet bütçesi yeterli görünüyor.
Canlı tam tur, arıza ve batarya sonuçlarını nicel doğrulamak için
E0 üzerindeki CSV/JSON kayıtları gereklidir.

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


### V0.15 — Parametrik otonom kontrol ve hareketli paletler

V0.14.1'in E0'da açılması üzerine düşük eğimde gereksiz vakumu azaltıp
yüksek eğimde otomatik arttıracak şekilde kontrolü düzenledim. Arka
motorun seçilmiş fiziksel hız sınırını koruyarak varsayılan hızı artırdım,
pasif palet aktarımını ekledim ve görsel pabuçları ölçülen dönüşle
senkronize ettim. Telemetri hedef/gerçek hız ve basıncı, iç aktarım
torkunu, tahmini kaymayı ve yön hatasını içerir. V0.15 için canlı
Gazebo sonucu ayrıca kaydedilmelidir.


### V0.15.1 — NO_PROGRESS ve tork salınımı

E0 denemesinde robot 0° üzerinde s=0,85 m konumunda kaldı; gövde anlık
hızı yaklaşık ±0,009 m/s idi ve otonom denetim NO_PROGRESS ile durdu.
Durduktan sonra 5.000 Pa görülmesi vakum arızası değil, önceki FAIL
politikasının azami basınç komutuydu. Bu kayıt tek başına ilk duraklamanın
kesin nedenini ispatlamıyor.

Düşük ataletli (yaklaşık 0,00014 kg m²) kasnakların 1 ms fizik adımında
önceki 2,8 Nm/(rad/s) hız kazancıyla kararsızlaşabileceğini değerlendirip
kontrolü filtreli gövde hızı PI döngüsüne geçirdim. Küçük kasnak hız
sönümleme terimi (0,035), 15 Nm/s motor torku değişim sınırı ve
aşırı devir koruması ekledim. Motor anma torku ve basınç üst sınırı
aynıdır. Yatay NO_PROGRESS arızasında 5 kPa zorlanmaz; eğimde güvenlik
basıncı korunur. NO_PROGRESS denetimi devrede kalır.

Basitleştirilmiş yuvarlanma dinamiği sayısal testinde 0°–90° yumuşak
geçişte 0,065 m/s hedefi izlenmiştir; bu Gazebo temas deneyi değildir.
Terminal çıktısına motor torku, kasnak açısal hızı, kayma ve iletişim
watchdog durumu eklendi. Canlı Gazebo deneyi E0 üzerinde tekrar edilmelidir.


### V0.15.2 — 62° geçişi / adaptif çekiş

V0.15.1'in E0 canlı deneyinde 30° ve 60° platolarda yaklaşık 0,065 m/s
hız ve sıfıra yakın kayma görüldü. 62,3°'de s=8,20 m konumunda hız 0,024
m/s'ye düşüp kayma 0,029 m/s'ye yükseldi. Ardından robot geri yuvarlandı;
NO_PROGRESS oluştu. Tork anma sınırına ulaşmamış, emniyet hesabı S=2,28
göstermiştir. Bu oran toplam yükün ideal paylaşımıdır; gerçek anlık temas
ve çekiş kapasitesini garanti etmez. Kavis/temas geçişi olası etkendir,
kesin neden olarak değerlendirilmemiştir.

Bu nedenle yüksek eğimlerde motor hız hedefini azaltıyorum: 35°'ye
kadar istenen hız, 60° ve üzeri %60 hız. 0,065 m/s hedefiyle 60° üzerinde
0,039 m/s uygulanır. 45°–70° arasında basınç payı ek 0–450 Pa artar;
basınç 5 kPa üstüne çıkmaz. Kasnak aşırı devirde tork yumuşak azalır,
ölçülen kaymada çekiş torku azaltılır. 35° üzeri 0,018 m/s'den büyük
kayma veya geri hareket 0,25 s sürerse RECOVER durumuna geçiyorum:
ileri komut kesilir, iki oda (sağlıklı ise) en fazla 5 kPa olur, robot
motorla tutulur. 1,5 s ve yeterli basınç/kararlılık sonrası sorunlu
bölge 0,025 m/s ile geçilmeye çalışılır. En fazla iki toparlanma, 6 s
bekleme veya 0,18 m geri kayma sınırı vardır; aşılırsa FAIL.
Arıza enjeksiyonunda otomatik toparlanma yapılmaz.
Robot konumu zorlanmaz ve fiziksel motor/vakum sınırları değişmez.

Bu sürümde 19 çevrimdışı test kontrol mantığı, sayısal yuvarlanma modeli
ve geometri sözleşmesini doğruladı. Sonraki E0 çalıştırmasında sistemin
çalıştığını gözlemledim; 90° tam çevrim kaydı ayrıca sunulmadı.


## V0.16 — Arıza toleranslı görev ve enerji yönetimi

Bu sürümde normal V0.15.2 otonom deneyi korudum. Tek vakum odası
arızasında diğer odayı devrede bırakıyorum. Arıza komutu ilgili odayı
fizik eklentisinde de kilitler; yeniden basınç komutu verilmesi arızalı
odayı çalıştırmaz. Basınç 0,15 s zaman sabitiyle düşer. Arıza ancak yeni
Gazebo dünyasıyla sıfırlanır.

| Durum | Davranış |
|---|---|
| FAULT_HOLD | Sağlam oda 5 kPa, motorla tutunma, 1,2 s denetim |
| DEGRADED | Sağlam oda ölçülen basınca göre teorik S≥1,15 ise 0,025 m/s ileri deneme |
| RETREAT | Kayma, ilerlememe, basınç yetersizliği, hedefe ulaşma veya batarya rezervinde 0,035 m/s geri iniş |
| EMERGENCY | İki oda arızalıysa azami seçilmiş motor hızında (~0,0676 m/s) geri iniş girişimi |
| SAFE_RETURN | Başlangıçta durur, arızalı odayı tekrar açmaz |
| FAIL | Yüzey kaybı, kontrolsüz kayma, geri dönememe veya batarya tükenmesi; sonuç başarısız |

S≥1,15 tek odalı **deneysel** eşiğidir, normal S≥2 tasarım
kriterinin yerine geçmez. Sağlam oda tam 5 kPa'da 90° için ideal
çekiş kapasitesi 84 N ve nominal ihtiyaç 71,54 N, oran 1,17'dir.
Tek odanın ağırlık merkezi ve moment etkisi nedeniyle gerçek tutunma
garanti değildir. Her iki oda kaybedilirse 90° yüzeyde vakum kuvveti
yoktur, yerçekiminin yüzeye bastıran bileşeni sıfırdır. Motorun geri
komutu düşmeyi engelleyemez; Gazebo gerçek teması kaybettiğinde
FAIL oluşur. Acil geri dönüş yalnız temas sürdüğü sürece denenir.
Gerçek prototipte bağımsız düşme emniyeti/tether gerekir; bu simülasyon
güvenlik sertifikası veya gerçek duvar üzerinde arıza testi izni değildir.

### Deney komutları

Terminal 1:

```bash
rgz climb-intel --rtf 2 --battery-ah 6 --soc 100
```

Terminal 2:

```bash
rgz climb-bridge
```

Terminal 3 (normal görev, manuel arıza mümkün):

```bash
rgz climb-auto --speed 0.065 --cycles 1
```

Alternatif Terminal 3 (rastgele odada 35°–85° arasında tek kalıcı arıza):

```bash
rgz climb-auto --speed 0.065 --cycles 1 --fault random
```

Her çalıştırmada yeni rastgele seed seçilir. Aynı senaryoyu
tekrarlamak için `--seed 42`; aralık için `--fault-min-angle 45
--fault-max-angle 85`. Belirli 85° ön/arka arızası için önceki
`--fault front` veya `--fault rear` komutu da çalışır.

Terminal 4 (istenen anda, özellikle düşük eğimde önce dene):

```bash
rgz climb-fault both
```

Ayrı ayrı `rgz climb-fault front`, `rgz climb-fault rear` de kullanılabilir.
İkinci arıza ayrı komutla da oluşturulabilir. Yeni deney için önce
kontrolcü ve Gazebo kapatılıp dünya yeniden başlatılır.

### Batarya ve güç bütçesi

Ara raporumun 4.3.8 bölümünde BMS korumalı 6S Li-ion, nominal 22,2 V,
tam dolu 25,2 V belirtilmişti; kapasite henüz seçilmemişti. Bu nedenle
6 Ah (133,2 Wh nominal) bir **simülasyon varsayımıdır**, seçilmiş donanım değildir.
Batarya kapasitesini değiştirmek CAD kütlesini otomatik değiştirmez.

Üretici verilerinden Wonsmart WS7040AL-24-V200 için 24 V, açık hava
çalışmasında 2,8 A (67,2 W), statik basınçta 1,7 A (40,8 W), 5 kPa
çalışma noktası; NFP-36GP-3429-OEN 139:1 24 V için yüksüz ≤0,2 A ve
anma ≤1,5 A kullandım. Anma motor akımı 36 W'tır. Kalkış/kilitlenme
akımı ve kontrolcülerin gerçek kayıpları ayrıca ölçülmelidir.

| Yük | Elektriksel model / üst referans |
|---|---:|
| İki fan | 134,4 W |
| İki palet motoru (anma) | 72 W |
| Kamera, MCU, sensörler (tahmin) | 8 W |
| Toplam DC yük | 214,4 W |
| %90 dönüşüm verimiyle bataryadan | 238,2 W |

6 Ah kapasitenin %80'i kullanıldığında 106,56 Wh / 238,2 W ≈ 26,8
dakika teorik süre verir. 100 W ortalama yük varsayımında aynı enerji
≈ 64 dakika verir. Bunlar ölçülmüş çalışma süreleri değildir.

Fan tüketimini yaklaşık hız benzerlik yasasıyla
P_fan=67,2*(basınç_hedefi/5000)^1,5 olarak, motor tüketimini anma
ve yüksüz akım arasında motor torkuyla orantılı hesapladım. Arızalı
fanı elektriği kesilmiş saydım. Enerji Gazebo simülasyon zamanı
ile entegre edilir, rejenerasyon kredisi yoktur. SOC, Wh, gerilim
(19,2–25,2 V doğrusal açık-devre tahmini), akım ve güç CSV'de bulunur.
Sıcaklık, hücre dengesizliği, gerilim çökmesi, gerçek PWM/fan verimi,
BMS kesimi ve batarya yaşlanması henüz modellenmemiştir.

SOC %25'e düştüğünde VEYA kalan enerji, başlangıca 0,035 m/s hızda
en kötü yük + %30 rezerv hesabının altına düştüğünde robot RETREAT
durumuna geçer. Enerji biterse motor ve fan güçleri kesilir; kalan
vakum fizik modelindeki zaman sabitiyle azalır. Düşük batarya
deneyi için Terminal 1'de `--soc 28` kullanılır.

Gerçek donanımda 6S gerilimi 24 V yüklerin nominal geriliminden
hem düşük hem yüksek olabilir. Motor/fan sürücülerinin izin verilen
giriş aralığı, 24 V regülasyon ihtiyacı, hücre/BMS sürekli ve geçici
akım kapasitesi ve sigorta seçimleri ayrı görülmelidir.
Ölçüm yapılmadan kesin batarya kapasitesi veya güvenli gerçek
çalışma süresi iddia etmiyorum.

Üretici referansları:
- [Wonsmart WS7040AL-24-V200 teknik çizim ve performans tablosu](https://www.wonsmartblower.com/uploads/32291/files/WS7040AL.pdf)
- [Wonsmart ürün bilgisi](https://www.wonsmartblower.com/medical-blower/cpap-blower/68dba-low-noise-fan.html)
- [NFP-36GP-3429-OEN motor ürün tablosu](https://microdcmotors.com/product/36mm-dc-planetary-geared-motor-with-optical-encoder-model-nfp-36gp-3429-oen)

## Deneysel sonuç ve kapanış — 7 Aralık 2026

Bu çalışmada amacım yalnızca robotun CAD modelini Gazebo'da hareket
ettirmek değil; mekanik tasarımımın, vakum sistemimin ve otonom kontrol
algoritmamın birlikte nasıl davranacağını üretim öncesinde incelemekti.
İlk hareket denemelerinden başlayarak tırmanış sırasında ortaya çıkan
problemleri telemetri üzerinden değerlendirdim ve kontrolü iteratif
olarak geliştirdim.

| Deney / işlev | Sonuç ve kanıt düzeyi |
|---|---|
| CAD modelinin ROS 2 / Gazebo ortamına aktarılması | Tamamlandı; E0 üzerinde model ve hareket gözlendi. |
| 0°–30°–60° tırmanışı | E0 telemetrisinde gözlendi; 60° platosu geçildi. |
| 60°–90° geçişindeki çekiş sorunu | 62,3°'deki NO_PROGRESS kaydı üzerinden hız, basınç ve toparlanma algoritması iyileştirildi; sonraki çalıştırmada çalıştığını gözlemledim. |
| 90° tutunma ve tam çevrim | Parkur ve kontrol mantığı hazır; ayrı canlı DONE kaydı raporlanmadı. |
| Tek oda / rastgele arıza | Sağlam odanın devrede kalması, sınırlı sürüş ve geri dönüş senaryosu uygulandı; davranış çevrimdışı testlerle denetlendi. |
| Çift oda arızası | Manuel EMERGENCY geri dönüşü uygulandı; başarısı fiziksel temasın devamına bağlıdır. |
| Batarya ve enerji yönetimi | SOC, güç, enerji tüketimi ve rezervle geri dönüş modeli uygulandı; kapasite ve süre simülasyon tahminidir. |
| Çevrimdışı testler | V0.16: 25/25 başarılı. |

**Son kararım:** ROS 2 / Gazebo simülasyon çalışmasını deneysel olarak
tamamladım. Geliştirdiğim algoritma ve model, projemin otonom hareket,
vakum yönetimi ve arıza toleransı için bir ön doğrulama ortamı oluşturuyor.
V0.16 tek/çift arıza ve düşük batarya canlı senaryolarının ayrı ölçüm
kayıtları bu depoda sunulmadığı için kurtulma oranı, 90°'de kesin başarı
ve gerçek çalışma süresi iddia etmiyorum.

Gerçek prototipe geçildiğinde palet-pabuç teması, sürtünme ve conta
kaçakları, vakum basınç/debi davranışı, motor akım-tork ölçümleri,
batarya/BMS yük testleri ve bağımsız düşme emniyeti doğrulanmalıdır.
Simülasyonun tamamlanması gerçek robotun dik yüzeyde güvenli olduğunu
göstermez. Bu depo, tasarım çalışmamın deneysel yazılım ve simülasyon
aşamasını kayıt altına almaktadır.
