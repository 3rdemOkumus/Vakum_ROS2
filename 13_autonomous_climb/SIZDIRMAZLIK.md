# Rijit şasiyle 90° tırmanış ve hava kaçağı

**16 Aralık 2026 · Gazebo Jetty 10.7.0 · 15 fizik koşusu**

Depodaki iki vakum odası şasiye sabit. Bu geometri ve 38 mm palet temas yarıçapıyla düz yüzeyde bile conta yaklaşık **5 mm açık** kalıyor. Tam fan komutunda ön vakum oluşmadı. Doğrudan duvarda başlatılan robot da aşağı kaydı.

Aynı rijit şasi, contanın CAD alt yüzeyinden itibaren **12 mm ek mesafeyi yerel olarak kapatabildiği** varsayılınca 0°–90° parkurunu geçti. İki odaya ayrı ayrı 50 mm² açıklık verildiğinde de deneyi tamamladı. Bu, contanın karşılaması gereken geometrik hareketi gösteriyor. Gerçek conta malzemesinin bu hareketi sağlayabildiğini henüz bilmiyoruz.

![Kavislerdeki conta mesafesi ve üç farklı kaçakta dikey hareket](sonuclar/rijit_sasi.svg)

[15 koşunun sonuçları](sonuclar/deneyler.csv) · [Zaman serilerinden seçili örnekler](sonuclar/telemetri.csv)

## 0°’den 90°’ye tek komutla

Kumanda bağlı olmadan yataydan başlayan 0°, 30°, 60° ve 90° parkurunu otomatik denetleyiciyle çalıştır. Komutlar depo kökünden çalışır. Bilgisayarda Gazebo Jetty ve Python bağları yeterlidir.

```bash
bash kisayollar/gazebo_tools.sh course-auto
```

Grafik arayüzü açılmıyorsa arayüzsüz koşuyu başlat.

```bash
bash kisayollar/gazebo_tools.sh course-auto --headless
```

Varsayılan senaryo 12 mm ek conta hareketi kullanır. Duvarda her odaya 50 mm² ek açıklık vermek için sona `--leak-mm2 50 --leak-on-wall` ekle. Terminalde `SEAL RESULT` içindeki `status=DONE` ve `max_angle_deg=90.0` alanlarını kontrol et. `DONE` için robotun 90° bölümündeki hedefe ulaşması ve 5 s tutunması gerekir.

## Tekrar çalıştırma

Depo kökünde, mevcut E0 kurulumunda Fish kısayolları için bir kez `source kisayollar/setup_fish.fish` çalıştır. Gerekirse `rgz climb-deps` ile Jetty Python bağımlılıklarını kur. **Deney tek terminalden çalışır.** Denetleyici Gazebo içinde simülasyon saatine göre çalışır ve `/climb/state` yayınlar. Bu modda `climb-auto`, köprü ve harici sürüş komutu gerekmez.

```bash
# 1. Mevcut CAD ve sıfır ek conta hareketi
rgz climb-intel --seal-test --rtf 2

# 2. Tam parkur. 90° bölümünde her odaya 50 mm² kaçak açılır.
rgz climb-intel --seal-test --reach-mm 12 --leak-mm2 50 --leak-on-wall --rtf 2

# 3. Doğrudan 90° duvarda ön vakumlu başlangıç
rgz climb-intel --seal-test --wall-only --reach-mm 5.5 --leak-mm2 65 --leak-on-wall

# 4. Sadece ön odada 100 mm² ek açıklık
rgz climb-intel --seal-test --wall-only --reach-mm 5.5 --front-leak-mm2 100 --leak-on-wall
```

Tekli koşuda `SEAL RESULT` göründüğünde sonucu kaydeder. Bir sonraki koşudan önce Gazebo'yu kapat. Görüntüsüz tekli çalıştırmada `climb-intel` yerine `climb-server` kullanılabilir. `--seal-test` verilmediğinde önceki ROS 2 deneyi, 5 kPa komut üst sınırı ve geri iniş korunur.

```bash
rgz seal-check                         # durağan kuvvet ve debi tablosu
rgz seal-sweep                         # CAD ve 50, 65, 150 mm² duvar deneyleri
rgz seal-sweep wall-61 wall-62         # iki özel koşu
rgz seal-sweep all                     # 15 koşu, ayrı Gazebo dünyaları
```

Doğrudan Gazebo ve Python bağlarının kurulu olduğu ortamda `python 13_autonomous_climb/seal_sweep.py all` da kullanılabilir. Her koşunun CSV ve JSON dosyaları ile toplu CSV özeti `13_autonomous_climb/logs/` altında oluşur. Toplu çalıştırmada sunucu, sonucu kaydettikten sonra ilgili adım sınırına kadar açık kalabilir. Eksik kayıt çalışma hatası üretir. Bir senaryonun `FAIL` vermesi geçerli bir deney sonucudur.

## Logitech F310 ile elle sürüş

F310'u simülasyonun çalıştığı Linux bilgisayara bağla. D (DirectInput, 046d:c216) ve X (XInput, 046d:c21d) desteklenir. Program tuş eşlemesini kumandanın giriş aygıtına göre seçer. Sol çubuk yerine yön tuşları tepki verirse kumandanın MODE ışığını kapat. İki deney de tek terminalden açılır.

| Komut | Başlangıç | Ek conta hareketi |
|---|---|---:|
| `rgz f310-wall` | Yalnızca 1,45 m yüksekliğinde dik panel. Robot ön vakumla 90° pozunda, panelin altından 30 cm yukarıda başlar. | 5,5 mm |
| `rgz f310-course --rtf 2` | Yatay başlangıç, 30° ve 60° geçişleri ve 90° bölüm. | 12 mm |

İki komutun varsayılan ek açıklığı her oda için 50 mm². Başlangıçta ek açıklık kapalıdır. `--leak-mm2 65` ile eşik altına düşen koşuyu, `--reach-mm 0` ile eski CAD conta boyutunu deneyebilirsin. `--leak-on-wall` verilirse duvarda belirlenen noktada bir kez otomatik açılır. Kaçak açıkken X tuşuyla tekrar kapatabilirsin.

| Kumanda | İşlev |
|---|---|
| LB + sol çubuk yukarı | Tırman |
| LB + sol çubuk aşağı | Kontrollü geri sür |
| LB + sol çubuk sağa / sola | Hareket sırasında yönü hafifçe değiştir |
| LB'yi bırak | Hız talebini sıfırla. Vakumu açık tut. |
| X tuşu | Ayarlanan ek hava kaçağını aç veya kapat |

İlk bağlantıda sol çubuğu merkeze al ve LB'yi bırak. Sonra **önce LB'ye bas**, ardından sol çubuğu hareket ettir. Bağlantı kesilirse hız talebi sıfırlanır. Motorlar duruş torkuna geçer, fanlar tam komutta kalır. S<2 olduğunda kontrolcü ileri ve geri hareketi engeller. Dik panelde alt ve üst sınırda ilgili yöne komut kesilir. Dik yüzeyde yukarı ve aşağı gitmek için palet torku gerekir. Modelin pozunu kontrol eden bir servo kullanılmaz.

Terminalde `F310_DRIVE` ve `F310_HOLD` durumlarını, açıyı, konumu, hızı, oda basınçlarını ve S oranını izleyebilirsin. `LOW_GRIP` yetersiz çekişi, `NO_PAD` bağlantı kaybını, `WALL_LIMIT` ise sürüş sınırını gösterir. Gazebo CSV kaydına kumanda girişlerini ve verilen hız komutunu da yazar. Robot ilk görünümde küçük kalırsa Entity Tree'deki `vacuum_climb` modeline sağ tıklayıp **Move To** seç. Yeni deneye geçmeden önce açık dünyayı kapat.

F310 algılanmıyorsa Gazebo'yu açmadan bağlantıyı denetle. Bağlantı satırında D veya X modu görünür. USB algılanıp Linux giriş aygıtı oluşmazsa bunun için ayrı bir mesaj verilir.

```bash
bash kisayollar/gazebo_tools.sh f310-check
```

Sol çubuğu hareket ettirip LB ve X'e basınca ilgili değerlerin değiştiğini görebilirsin. Gazebo ile sürüş için önce çubuk merkezdeyken LB'ye bas. Denetim, Linux'ta önce `/dev/input/event*`, ardından `/dev/input/js*` üzerinden F310 arar. Uygun bir aygıt numarası biliniyorsa `f310-check --joystick /dev/input/eventN` ile seçebilirsin. Aynı `--joystick` seçeneği sürüş komutlarında da geçerli. İzin hatası görünüyorsa aygıtı E0'ın masaüstü oturumundaki terminalden sınamayı dene. `js*` aygıtı gerekiyorsa `sudo modprobe joydev` ile sürücüyü yükle ve kumandayı yeniden tak.

Elle sürüş komutlarını `rgz` kısayolu olmadan da kullanabilirsin.

```bash
bash kisayollar/gazebo_tools.sh f310-course --rtf 2
bash kisayollar/gazebo_tools.sh f310-wall
```

Görüntüsüz elle sürüş için komuta `--headless` ekle. `--f310`, sızdırmazlık modelini de etkinleştirir.

## Parkur sonuçları

| CAD altına ek takip mesafesi | Ek açıklık, her oda | En yüksek eğim | Sonuç |
|---:|---|---:|---|
| 0 mm | 0 | 0° | Düz zeminde yaklaşık 3 Pa. Ön vakum 12 s içinde oluşmadı. |
| 5,5 mm | 0 | 5,69° | İlk kaviste açıklık büyüdü. İki oda yaklaşık 7 Pa'ya düştü. |
| 11 mm | 0 | 26,11° | İlk kaviste yaklaşık 0,76 mm bölgesel açıklık kaldı. İlerleme durdu. |
| 12 mm | Duvarda 50 mm² | 90° | Dikeyde 0,903 m yükseldi. 5,05 s beklemede 9,86 mm kaydı. |
| 12 mm | Baştan itibaren 50 mm² | 90° | Dikeyde 0,903 m yükseldi. 5,05 s beklemede 9,86 mm kaydı. |

Son iki koşuda en yüksek örneklenmiş mil komut torku sırasıyla 1,487 ve 1,477 Nm oldu. Anma sınırı 3,332 Nm. Bu koşullarda motor torkundan önce conta açıklığı ve palet çekişi belirleyici oldu.

### Düz zemin ile kavis arasındaki fark

- [CAD modeli](../src/vacuum_cad_description/model.sdf) ön ve arka odaları `fixed` eklemlerle tutuyor. Oda merkezi taban koordinatından 34 mm yukarıda, conta altı oda merkezinden 67 mm aşağıda. Temas düzlemine mesafe `38 + 34 − 67 = 5 mm`. İlk bırakmada fazladan 1 mm var. `cad` satırındaki 6 mm tepe değeri buradan geliyor.
- Aks aralığı 460 mm, kavis yarıçapı 4 m. Dairesel bir yüzey için kiriş ortasındaki ek açıklık yaklaşık `4000 − √(4000² − 230²) = 6,62 mm`. Gazebo'nun kutularla oluşturulmuş parkurunda iki conta çevresinde kaydedilen en büyük CAD mesafesi 11,76 mm oldu.
- `--reach-mm` contanın her noktada bağımsız biçimde kapatabildiği ek mesafedir. 12 mm rijit bir parça eklemek düz zeminde yaklaşık 7 mm girişim yaratır. Gerçek bir çözüm bu farkı sıkışma veya mekanik hareketle karşılamalı ve palet temasını korumalı. 12 mm yalnızca denenmiş bir üst senaryodur. Akordeon bağlantı, gövde eğilmesi, conta yay katsayısı ve ön yük bu sürümün dışında kalır.

## Duvarda kaçak açılırsa

Aşağıdaki koşularda gövde merkezi dik bölümün 0,30 m içinden başlar. İlk basınç o konumdaki kaçakla dengededir. İlk motor torku ağırlığı dengeleyecek şekilde ayarlanır. Robotun konumu kilitlenmez. Hedef dik bölümde 0,90 m noktasına ulaşmaktır. Conta için 5,5 mm ek hareket kabul edilir. Ek açıklıklar gövde 0,52 m noktasını geçince açılır ve açık kalır.

| Ön / arka ek alan (mm²) | Ön / arka son vakum (Pa) | Etkin basma (N) | Son S | Gözlem |
|---|---:|---:|---:|---|
| 0 / 0 | 6.000 / 6.000 | 336,0 | 2,451 | Tırmanış ve bekleme tamamlandı. |
| 50 / 50 | 4.942 / 4.942 | 276,7 | 2,321 | Kaçak kaydından sonra net 37,2 cm ilerledi. |
| 60 / 60 | 4.358 / 4.358 | 244,0 | 2,047 | Tırmanış ve bekleme tamamlandı. |
| 61 / 61 | 4.304 / 4.304 | 241,0 | 2,022 | Emniyet payı az, deneyi tamamladı. |
| 62 / 62 | 4.251 / 4.251 | 238,0 | 1,997 | Denetleyici ilerlemeyi kesti. |
| 65 / 65 | 4.096 / 4.096 | 229,4 | 1,924 | İlerleme kesildi. En yüksek gerileme 3 mm. |
| 150 / 150 | 1.625 / 1.625 | 91,0 | 0,763 | Yaklaşık 1,01 s içinde 25,9 cm aşağı kaydı. |
| 100 / 0 | 2.718 / 6.000 | 244,1 | 2,047 | Arka odanın katkısıyla tamamladı. |
| 50 / 50, debi × 0,8 | 4.225 / 4.225 | 236,6 | 1,984 | İlerleme kesildi. |

Ek alanlar, her odaya açılan kısa bir deliğin alanını temsil eder. Aynı toplam alanı uzun bir conta aralığına yaymak farklı akış direnci oluşturur. 61 ve 62 mm² arasındaki sonuç değişimi deneyin varsayımlarına özgüdür. **Gerçek bir imalat toleransı çıkarılamaz.**

`--leak-mm2` her oda için ortak alandır. `--front-leak-mm2` ve `--rear-leak-mm2` ilgili odanın değerini değiştirir. `--leak-on-wall` kaldırılırsa ek kaçak başlangıçta açılır. Geometriden kaynaklanan kaçak her zaman aktiftir. `--flow-scale 0.8` fan eğrisindeki tüm debileri %20 azaltan bir duyarlılık deneyidir. Gerçek kanal kaybı ölçülmedi.

## Kuvvet ve hava modeli

1. Kütle 6,069 kg, her oda 0,04 m². Etkin normal kuvvet aktarımı 0,70 ve palet sürtünme katsayısı 0,60 eski deneyin varsayımlarıdır. Duvarda yerçekimi yüzeye bastırmaz. Hesaplanan basma kuvveti `0,70 × 0,04 × (P_ön + P_arka)` olur. Gazebo'da iki ayrı kuvvet ilgili oda merkezlerine uygulanır.
2. Duvarda ağırlık 59,54 N. Tırmanış hesabında azami 12 N conta direnci eklenir. `S = min(0,60 × N, 2 × 3,332 / 0,038) / 71,54`. Eşit basınçta yerinde tutunmanın ideal sürtünme sınırı yaklaşık 1,77 kPa/oda, 12 N dirençle tırmanışın S=1 sınırı 2,13 kPa/oda, proje ölçütü S≥2 için 4,26 kPa/oda. Duruşta palet motorunun tutma torku olduğu varsayılır. Dinamik conta direnci eski deneydeki gibi basınca ve harekete bağlıdır.
3. [Wonsmart WS7040AL-24-V200 teknik çizimindeki](https://www.wonsmartblower.com/uploads/32291/files/WS7040AL.pdf?rnd=138) 24 V nominal noktaları arasında doğrusal ara değer kullanılır. 0 Pa'da 21 m³/h, 5.000 Pa'da 10 m³/h, 6.000 Pa'da 0 m³/h. Tam fan komutu sabit basınç sağlamaz. 6 kPa kapalı akış değeridir. Üreticinin [ürün sayfasındaki](https://www.wonsmart.com.cn/products/27318.html) bazı debiler farklıdır. Bu sebeple tek bir veri seti ve ayrı debi duyarlılığı kullanıldı.
4. [Hesap kodu](seal.py) 200/220 mm kare contanın orta hattını 32 noktada örnekler. Her noktada Gazebo karolarına uzaklıktan kullanılabilir ek hareket çıkarılır. Pozitif kalan açıklık `h`, 10 mm genişliğindeki dudak boyunca kaçak üretir. Dar aralıkta viskoz terim ve giriş kaybı birlikte kullanılır. `Δp = 12 μ L u / h² + ρ u² / (2 Cd²)`. Her parçanın debisi `u h Δl`. Ek delikte `Q = Cd A √(2 Δp / ρ)`. Hava için ρ=1,20 kg/m³, μ=1,81×10⁻⁵ Pa·s ve Cd=0,62 varsayıldı. Büyük açıklıklardaki düşük basınçlar yaklaşık büyüklük olarak yorumlanmalı.
5. Her odada 2,2 L sabit hacim varsayımıyla 1 ms adımda yaklaşık izotermal kütle dengesi çözülür. Parkur başlangıcında fan hızının zaman sabiti 0,4 s. Duvar başlangıcında yalnız ilk durum denge basıncıyla kurulur. İki durumda da hareketi Gazebo çözer. Pil hesabı mevcut üst güç tahminini korur.
6. [Denetleyici](policy.py) ön vakum için her odada en az 4.250 Pa ve S≥2 bekler. Hareket sırasında S<2 olunca ilerleme kesilir. Yetersizlik 1 s sürerse `INSUFFICIENT_ADHESION` kaydedilir. Oran eşik çevresinde dalgalanırsa `NO_PROGRESS` görülebilir. `DONE` için duvar hedefi, gövde açısında ±4°, en az 5 s bekleme, en fazla 8 cm kayma ve son hızın 0,01 m/s altında ya da eşit olması gerekir. Bu deney duvarda biter. İniş ve uzun süre tutunma değerlendirilmedi.

### Kayıtların okunması

`deneyler.csv` her koşunun son durumunu verir. `wall_peak_m` duvarda ulaşılan en büyük yükselme, `max_rollback_mm` koşu boyunca en yüksek konumdan gerileme, `hold_shift_mm` bekleme başlangıcına göre en büyük kaymadır. `max_deg` duvarda başlayan başarısız senaryolarda da 90 olabilir. Sonuç için `status`, `reason` ve ilerleme birlikte okunmalı. `telemetri.csv` yaklaşık 10 Hz kaydın her onuncu örneğini, durum değişimlerini, tepe noktalarını ve üç kaçak deneyinde açılma çevresindeki yüksek sıklıklı örnekleri içerir. `t` saniye, `s` parkur koordinatı (m), `theta` yüzey eğimi (°), `v` teğetsel hız (m/s), `p_front` ve `p_rear` pozitif vakum farkıdır (Pa).

### Doğrulama kapsamı

Gazebo Sim 10.7.0, DART, Linux x86-64, Python 3.12 ile arayüzsüz fizik koşuları yapıldı. Çalışma ortamında ağ arayüzleri listelenemediğinden Gazebo taşımada yalnız yerel döngü arayüzünü gördü. E0 grafik arayüzü ve ROS 2 köprüsü bu koşularda kullanılmadı. `python -m unittest discover -s 13_autonomous_climb` ile 37 çevrimdışı test geçti.

İlk prototip doğrulaması için yük altında palet düzlemi ile conta arasındaki gerçek mesafe, conta kuvvet–sıkışma eğrisi, iki odanın basıncı ve kurulu fan–kanal debisi ölçülmeli. Conta basma tepkisi, gövde esnemesi, beton gözenekliliği ve gerçek palet sürtünmesi sonuca doğrudan etki eder. Fiziksel denemede bağımsız düşme emniyeti gerekir. Bu sonuçlar gerçek duvar için güvenlik onayı sağlamaz.

### Akış modeli için teknik dayanaklar

- [Sensors 2021, 21(4), 1117, bölüm 4.1.2](https://doi.org/10.3390/s21041117) dar sızdırmazlık aralığı ile kaçak ilişkisini ele alır. Kare çevre ve birleşik kayıp yaklaşımı bu deneyin tahminidir.
- [Vents, Ventilation Drying, and Pressure Moderation, bölüm 2.2](https://publications.gc.ca/collections/collection_2018/schl-cmhc/nh17/NH17-201-1995-eng.pdf#page=36) basınç farkına bağlı delik akışını açıklar.
