# V0.17 — Keskin geçiş deneyi (0→30°, 0→60°, 0→90°) ve F310 ile elle sürüş

**Durum: simülasyon altyapısı çalışıyor, ilk sonuçlar alındı (17 Aralık 2026).**

## Amacım

V0.16'da robot 4 m kavis yarıçaplı, 0°–30°–60°–90° kademeli bir parkurda otonom
olarak ilerliyordu. Orada her eğim değişimi birkaç metreye yayıldığı için gövde,
paletler ve iki vakum odası yüzeyi hiç kaybetmiyordu. Asıl merak ettiğim ise
**zeminle duvarın keskin birleştiği gerçek bir köşe**: robot yavaş yavaş değil,
tek bir kırıkta 30°, 60° veya 90°'ye geçmek zorunda kalırsa ne oluyor?

Bu yüzden V0.16 parkurunu bölmedim; ayrı bir deney kurdum:

- Her açı için **ayrı bir dünya**: düz zemin → tek kırık → eğimli yüzey.
  `ramp30`, `ramp60`, `ramp90`. Kademeli parkur yok, ara plato yok.
- Otonom durum makinesi yok. Robotu **Logitech F310 ile ben sürüyorum**;
  iki vakum odasını da ben açıp kapatıyorum. Böylece "algoritma mı beceremedi,
  mekanik mi yetmiyor" sorusu karışmıyor.
- İstersem köşeyi yuvarlatabiliyorum (`--radius`) ve sürtünme katsayısını
  değiştirebiliyorum (`--mu`); hangi varsayımın sonucu değiştirdiğini görmek için.

V0.13 CAD modeli, V0.16 parkuru ve otonom deneyi olduğu gibi duruyor; bu klasör
onların hiçbir dosyasını değiştirmez, `src/vacuum_cad_description/model.sdf`
dosyasını yalnızca okur.

## F310 kumanda eşlemesi

| Girdi | İşlev |
|---|---|
| **LB** | Emniyet (deadman). Basılı değilken paletler durur, oda düğmeleri işlenmez |
| **Sol kol, ileri/geri** | Sol palet ileri/geri |
| **Sağ kol, ileri/geri** | Sağ palet ileri/geri |
| **Sol kola basmak (L3)** | Ön vakum odasını aç/kapat |
| **Sağ kola basmak (R3)** | Arka vakum odasını aç/kapat |

Tank sürüş: iki kol da ileri → düz ileri; biri ileri biri geri → yerinde dönüş.
Tam kolda palet hızı seçilmiş motorun sınırıdır (0,0676 m/s); `--speed` ile
düşürülebilir. Ölü bölge 0,10'dur ve kalan aralık yeniden ölçeklenir.

**LB bırakılınca vakum kapanmaz, sadece paletler durur.** Duvarda asılı duran
robotun emniyet tuşu yüzünden düşmesini istemedim. Odayı kapatmak için ilgili
kola basmak gerekir. Joystick mesajı 0,5 s gelmezse (kablo çıkması, düğüm
kapanması) paletler durur, basınç korunur; Gazebo tarafında da ayrı bir 0,5 s
komut zaman aşımı vardır.

F310 Linux'te iki ayrı kimlikle görünür ve numaralar değişir; teleop bunu ilk `/joy`
mesajının boyundan anlayıp eşlemeyi kendi seçiyor ve hangi modu bulduğunu yazdırıyor:

| Mod | Kimlik | Eksen / düğme | Sağ kol dikey | LB | L3 | R3 |
|---|---|---|---|---|---|---|
| **X** (arkadaki anahtar X) | Logitech Gamepad F310 | 8 / 11 | eksen 4 | 4 | 9 | 10 |
| **D** (anahtar D) | Logitech Dual Action | 6 / 12 | eksen 3 | 4 | 10 | 11 |

D modunda eksen 4–5 D-pad'dir; X modunun eşlemesi kullanılırsa sağ palet sadece
D-pad'e basınca kıpırdar ve oda düğmeleri bir numara kayar. Otomatik seçim yanılırsa
`rgz ramp-teleop --mod x` veya `--mod d` ile sabitlenir. Başka bir kumandada
`rgz ramp-teleop --buttons` basılan düğme/eksen numaralarını yazdırır,
`--right-axis 3 --r3 11` gibi parametrelerle tek tek ezilebilir.

## Çalıştırma

Dört terminal. Gazebo ve ROS 2 ortamları V0.16'daki gibi ayrıdır.

```fish
rgz ramp-deps          # bir kere: gz-sim-python, gz-transport-python, sdformat-python, joy, ros_gz_bridge
rgz ramp-test          # Gazebo gerektirmeyen testler
```

```fish
# Terminal 1 — dünya (açıyı burada seçiyorum)
rgz ramp60-intel
# Terminal 2 — köprü
rgz ramp-bridge
# Terminal 3 — joystick sürücüsü
rgz ramp-joy
# Terminal 4 — teleop + telemetri + CSV
rgz ramp-teleop
```

`rgz ramp30`, `rgz ramp60`, `rgz ramp90`; CachyOS grafik sorununda `-intel`,
yalnız fizik için `-server` eki. Seçenekler dünyaya geçer:
`rgz ramp60-intel --burun kisa --radius 0.1 --mu 0.7`.

Joystick olmadan tekrarlanabilir deneme (iki palet tam ileri, odalar sabit):

```fish
rgz ramp-trial 60 --vakum arka      # ön oda kapalı, arka oda açık
rgz ramp-matrix --acilar 30 60 90   # bütün birleşimler
```

`.runtime/<deney>/` altında `ramp.sdf`, `history.jsonl` (10 Hz telemetri),
`summary.json` ve `gazebo.log` oluşur; elle sürüşte `logs/ramp_*.csv` yazılır.
Bu klasörler Git'e girmez.

## Deney kurulumu

- Yüzey: 2,0 m düz zemin + tek kırık + 1,5 m eğimli yüzey, genişlik 1,20 m.
  Çarpışma ve görsel geometri aynı kutulardır (DART uyumu için, V0.16'daki gibi).
- Robot köşenin 0,60 m gerisinde, paletler zeminde başlar. Önce 1,5 s durur
  (vakum otursun), sonra iki palet tam ileri.
- Sonuç ölçütü: gövde eğimi hedef açının ±5°'si içindeyken robot merkezi
  eğimli yüzey boyunca 0,32 m ilerlediyse **CIKTI**; yana yattıysa/ters
  döndüyse/düştüyse **DEVRILDI**; süre dolduysa **TAKILDI**.
- Vakum, conta ve sürtünme varsayımları V0.16 `physics.py` dosyasından gelir
  (oda başına 5.000 Pa, 0,04 m², normal kuvvet aktarım katsayısı 0,70,
  µ = 0,60 varsayım, 12 N conta direnci, mil başına 3,332 Nm, 6,069 kg CAD kütlesi).

V0.16'dan farklı olarak her oda için conta düzleminin **üç noktasına** bakıyorum
(arka kenar, orta, ön kenar). Köşenin üstüne binen bir oda, orta noktası yüzeye
yakın olsa bile kaçırır; tek noktalı model bunu göremiyordu.

## Sonuçlar — mevcut CAD gövdesi, keskin köşe

Palet hızı 0,0676 m/s, µ = 0,60, kavis yok.

| Geçiş | Vakum yok | Yalnız ön | Yalnız arka | İki oda |
|---|---|---|---|---|
| 0 → 30° | **ÇIKTI** | **ÇIKTI** | **ÇIKTI** | **ÇIKTI** |
| 0 → 60° | takıldı | takıldı | **ÇIKTI** | takıldı |
| 0 → 90° | takıldı | takıldı | takıldı | takıldı |

- **30°**: köşeyi her durumda aşıyor. Vakum hiç gerekmiyor; vakumsuz denemede
  azami mil torku 0,93 Nm (anma sınırı 3,332 Nm). Geçiş sırasında iki oda da
  yaklaşık 6 s boyunca yüzeyi kaybediyor (basınç 0 Pa), sonra rampada tekrar
  oturuyor. 30° eğimde sürtünme tek başına yettiği için bu kayıp sorun olmuyor.
- **60°**: yalnızca **ön oda kapalı, arka oda açık** iken çıkıyor. Ön oda açıkken
  burun zemine yapışık kaldığı için gövde yukarı dönemiyor ve robot köşeye
  dayanıp kalıyor (azami tork 3,33 Nm, yani motor doyumda). Çıkan denemede
  gövde 60°'ye ulaşıyor, rampada her iki oda tekrar oturuyor ve robot 0,082 m/s
  ile tırmanmaya devam ediyor.
- **90°**: hiçbir vakum birleşiminde, µ = 1,2'ye kadar hiçbir sürtünme değerinde
  çıkmıyor. Gövde eğimi 0,0°'de kalıyor: robot duvara dayanıyor, burnu hiç
  kalkmıyor. Bu bir çekiş veya tork sorunu değil, **geometri sorunu**: rijit
  gövdede paletin ön kasnağı duvara değdiği anda gövdeyi kaldıracak hiçbir
  mekanizma yok.

Kamera kulesini ve şasi burnunu paletin gerisine almayı denedim (`--burun kisa`);
sonucu değiştirmedi. İlk denemelerde 60°'de fark görünmüştü, ancak bunun nedeni
kaynak SDF'deki tek parça kamera çarpışma kutusunun mesh'ten 19 mm aşağıda
olmasıydı; kutuyu STL'den dilimleyerek gerçek profile oturttuktan sonra iki
gövde de aynı davrandı.

### Sürtünme katsayısının etkisi (60°, yalnız arka oda)

| µ | 0,50 | 0,60 | 0,70 | 0,80 | 1,00 |
|---|---|---|---|---|---|
| Sonuç | takıldı | **ÇIKTI** | **ÇIKTI** | **ÇIKTI** | **ÇIKTI** |

µ = 0,60 varsayımı sınıra yakın; gerçek palet-beton sürtünmesi ölçülmelidir.
60°'de **iki oda birden açıkken** µ = 0,80 ve 1,00'de de çıkamıyor: sorun
sürtünme değil, burnun zemine yapışık kalması. 90°'de ise µ = 1,2'ye kadar
hiçbir değer sonucu değiştirmiyor.

### Köşe yuvarlatılırsa

Kavis yarıçapını büyütmek **beklediğimin tersine** işe yaramadı.

| Yarıçap | 0 (keskin) | 0,10 m | 0,30 m | 0,60 m |
|---|---|---|---|---|
| 60°, iki oda | takıldı (0°'de) | **ÇIKTI** | takıldı (53°'de) | takıldı (42°'de) |
| 90°, iki oda | takıldı (0°'de) | takıldı (0°'de) | takıldı (30°'de) | takıldı (40°'de) |

Yarıçap büyüdükçe robot kavisin içinde daha yükseğe çıkıyor ama orada kalıyor.
Telemetriye göre nedeni net: kavisin üstünde **iki oda da yüzeyden 40 mm
uzaklaşıyor**, basınç sıfırlanıyor ve paletler boşa dönüyor (tekerlek hızı tam,
gövde hızı sıfır, tork 1,1 Nm ile doyumun çok altında). Vakumsuz sürtünmeyle
çıkılabilen azami eğim arctan(0,60) ≈ 31°'dir; robotlar da 35–41° civarında
duruyor. Odalar gövdeye ±125 mm'de rijit bağlı ve conta ağzı 220 mm olduğu için
birkaç metreden küçük yarıçaplı hiçbir kavise oturamıyorlar — V0.16'nın 4 m
yarıçaplı parkurunda sorun çıkmamasının sebebi de bu. Sürtünmeyi µ = 1,0'a
çıkarmak 0,60 m yarıçaplı 90° kavisinde robotu 53°'ye kadar taşıyor, yine
çıkaramıyor.

### Ön kasnağı büyütmek (denendi, çözmüyor)

Paletin ön yüzünü eğimli yapmak için ön kasnağı büyütebiliyorum:
`--on-kasnak 2` ön kasnak yarıçapını iki katına (38 → 76 mm) çıkarır, mili
aynı miktarda yükseltir ki paletin alt yüzü düz kalsın, kasnak görselini ve
dönme ataletini ölçekler, ön eklemin tork sınırını oranla büyütür. Pasif palet
aktarımı artık kasnak oranını hesaba katıyor: ön kasnak yarı hızda döner ve
torku yarıçapıyla ölçeklenir; ikinci motor yoktur. Kütleyi değiştirmedim
(gerçekte büyük kasnak daha ağır olur) ve palet görselini bu modda çizmiyorum.

| Deneme | Sonuç |
|---|---|
| 60°, yalnız arka oda, k=2 | **ÇIKTI** (k=1 ile de çıkıyordu; azami tork 1,94 → 1,83 Nm) |
| 60°, iki oda açık, k=2 | takıldı (k=1 ile de takılıyordu) |
| 60°, yalnız arka oda, k=2, µ=0,50 | takıldı (k=1 ile de takılıyordu) |
| 90°, her oda birleşimi, k=2 ve k=3 | takıldı, gövde eğimi 0,0° |
| 90°, kamera kulesi sökülü, k=2 / k=3 | takıldı, gövde eğimi 0,0° |
| 90°, 0,30 m kavisli köşe, k=2 | takıldı (27,9°'de) |

Yani büyük kasnak 60°'de tork payını biraz rahatlatıyor ama kazanılan bir
durum yok; 90°'de hiçbir şey değiştirmiyor. Telemetri sebebi net gösteriyor:
k=2'de robot x = −0,306 m'de duruyor, yani **büyük kasnak tam duvara değmiş**
(230 mm mil + 76 mm yarıçap), kasnak tam hızda dönüyor (2,15 rad/s), gövde
hızı sıfır. Kasnak duvara sürtüyor ama gövdeyi kaldıramıyor.

Bunun sebebi kasnak çapı değil: dik duvara tırmanmak için duvardaki temasta
yukarı yönlü sürtünme kuvveti gerekir, o da duvara bastıran kuvvetle orantılıdır;
duvara bastıran kuvvet ise zemindeki çekişle sınırlıdır. Zeminden alınabilen
azami itme µ·N_zemin, duvardan alınabilen azami kaldırma ise µ·(o itme) olur,
yani kabaca µ² · yük. Büyük kasnak bu zincirin hiçbir halkasını değiştirmiyor.
Değiştirecek tek şey, **ön gövdenin duvara dönüp ön vakum odasını duvara
yapıştırmasıdır** — rijit gövdede conta ağzı hep aşağı baktığı için bu mümkün değil
(model duvara 90° bakan contayı 15° hizalama sınırının dışında sayıp sıfır emiş veriyor).

### Hız ve oda yönetimi

Palet hızının 60° geçişine etkisi yok: 0,030 / 0,045 / 0,060 m/s'nin üçünde de
aynı şekilde çıkıyor (yalnız arka oda açıkken). Belirleyici olan **hangi odanın
açık olduğu**:

| 60° keskin köşe | Sonuç | Neden |
|---|---|---|
| İki oda da kapalı | takıldı | zeminde yeterli çekiş yok, burun kalkmıyor |
| İki oda da açık | takıldı | ön oda burnu zemine yapıştırıyor, motor doyuyor (3,33 Nm) |
| Yalnız ön oda | takıldı | hem burun yapışık hem arkada çekiş yok |
| **Yalnız arka oda** | **ÇIKTI** | arka basınç çekişi verir, burun serbest kalır |

Yani 60°'de elle sürerken köşeye **yalnız R3 açıkken** (arka oda) girmek gerekiyor;
gövde rampaya oturduktan sonra L3 ile ön oda da açılmalı.

### Yükseltilmiş burun (eğimli palet ön yüzü) — denendi, ters tepiyor

`--on-aci A` ön kasnağı yerinde bırakıp yukarı kaldırır, böylece paletin ön yüzü
yerle A açısı yapar; kasnak artık yere değmediği için alt koşuyu düz tutmak üzere
her tarafa x = +90 mm'de bir ara kasnak eklenir (kayışla sürülür).

Ön kasnak iki kat (76 mm) iken mil yüksekliği: 20° için 91 mm, 30° için 125 mm,
45° için 194 mm. **60° için 318 mm gerekiyor** (burun tepesi yerden 394 mm) —
bu açıklıkta kurulabilir değil, araç 200 mm'de hata veriyor.

| Deneme (ön kasnak 2×, yalnız arka oda) | Sonuç |
|---|---|
| 60° köşe, ön yüz 20° / 30° / 45° | üçü de takıldı, üçü de **aynı noktada** (x = −248 mm) |
| 90° duvar, ön yüz 30° / 45° | takıldı, gövde eğimi 0,0° |

Düz palette 60° köşeyi aşabilmesinin sebebi, x = +230 mm'deki ön kasnağın
(38 mm yarıçap) rampaya **ilk değen ve üstüne yuvarlanan** parça olmasıymış.
Kasnağı yukarı kaldırınca bu temas kayboluyor, yere değen en öndeki nokta
x = +90 mm'deki ara kasnak oluyor ve 180 mm ileride duran şasi alt plakası
(yerden 40 mm) rampaya saplanıyor. Üç açının da aynı yerde durması bunu
doğruluyor.

Yükseltilmiş burnun işe yaraması için rampaya ilk değen şeyin eğimli palet yüzü
olması gerekir. 30°'lik yüz için şasi x = +159 mm'den, ön odanın conta ağzı ise
x = +99 mm'den önce bitmeli; oda şu an x = +235 mm'de bitiyor, yani 136 mm geri
gelmeli — o zaman da arka odanın (x = −235…−15 mm) üstüne biniyor. Yani
**540 mm'lik şasiye 220 mm'lik iki oda ve yükseltilmiş bir burun aynı anda
sığmıyor**. Çözüm ya daha uzun şasi, ya daha küçük odalar, ya da mafsal.

Yükseltilmiş burun asıl **basamak** (sonlu yükseklikte engel) için işe yarar;
bu deneydeki gibi sonsuz duvarda veya sürekli rampada kazandırmıyor.

## Mafsallı gövde — 90° çıkıyor

`--mafsal` ile gövdeyi ortadan ikiye bölüyorum ve aralarına motorlu bir menteşe
koyuyorum (`waist.py`). CAD dosyalarına dokunmaz, yalnız üretilen dünya SDF'sini
yeniden kurar:

- **arka parça**: base_link'in arka yarısı + arka vakum odası + x = −0,09 (tahrikli)
  ve −0,23 (pasif) kasnakları
- **ön parça**: `front_body` + ön vakum odası + kamera + x = +0,09 (tahrikli) ve
  +0,23 (pasif) kasnakları
- **menteşe**: gövde merkezinde, kasnak mili yüksekliğinde (z = 0), −20°…+110°,
  tork sınırı `--mafsal-tork` (varsayılan 12 Nm)

Varsayımlar: dört motor (parça başına iki, mevcut NFP-36GP-3429-OEN ile aynı),
gövde kütlesi/ataleti iki parçaya eşit bölündü, dört yeni kasnakla toplam kütle
6,069 → **6,919 kg** oldu, menteşe konum kontrollü (60 Nm/rad, serbest modda 6 Nm/rad).
Körüğün kendisi (TPU kılıf) modellenmedi; menteşe ve conta yükü taşıyor.

### Geçiş manevrası

Sıra kritik. İlk denememde robotu düz gövdeyle duvara yanaştırıp orada büktüm:
olmadı, çünkü duvara dayanan robotun menteşesi duvardan 316 mm uzakta kalıyor ve
ön parça yukarı bükülünce oda duvara değil havaya bakıyor. Doğru sıra şu:

| Faz | Yapılan | Kayıttan |
|---|---|---|
| **BUK** | Arka oda açık, paletler durur, ön parça yüzey açısına kaldırılır | 1,5 → 4,9 s, ön parça 90,9° |
| **YANAS** | Bükülü halde duvara yanaşılır, ön oda açık (değdiği an tutsun) | 11,1 s'te conta 1,00, basınç yükselmeye başlar |
| **TIRMAN** | Ön oda duvarda tutarken menteşe yavaşça düzeltilir, paletler ilerler | 14,1 s'te arka oda zemini bırakır, gövde 8° → 88° |
| | Her iki parça duvarda | 25 s'te gövde 90°, iki oda 5.000 Pa, düşey ilerleme 0,082 m/s |

Ön parça duvara bükülünce conta ağzı duvara dik bakıyor ve hizalama tam oluyor;
rijit gövdede imkânsız olan tek şey buydu.

### Sonuçlar

| Deneme | Sonuç |
|---|---|
| 90°, iki oda, menteşe 12 Nm | **ÇIKTI** — gövde 90°, duvarda 0,32 m, 24,6 s |
| 90°, iki oda, menteşe 16 Nm | **ÇIKTI** (tepe tork 12,98 Nm) |
| 90°, iki oda, menteşe 10 Nm | takıldı |
| 90°, iki oda, menteşe 8 / 6 Nm | takıldı |
| 90°, **yalnız arka oda** (ön oda duvarı tutmuyor) | takıldı |
| 90°, **vakum yok** | devrildi — menteşe kalkarken robot geriye yattı |
| 90°, iki oda, menteşe 12 Nm, **µ = 0,50** | takıldı |
| 60°, iki oda, menteşe 12 Nm | **ÇIKTI** (tepe menteşe torku 4,87 Nm) |
| 30°, iki oda, menteşe 12 Nm | **ÇIKTI** (4,87 Nm) |

Tasarım için çıkan sayılar: **menteşe servosu 10–12 Nm arasında bir eşikte**
(12 Nm çalışıyor, 10 Nm yetmiyor; tepe ihtiyaç ~13 Nm), palet motorları sınır
içinde kalıyor (bir taraftaki iki motorun toplamı en çok 5,24 Nm, motor başına
anma 3,332 Nm), sürtünme yine kritik (µ = 0,50'de 90° gitmiyor) ve **menteşeyi
kaldırmadan önce arka oda mutlaka açık olmalı**, yoksa robot geriye devriliyor.

### Elle sürüş

Mafsallı dünyada F310'a iki kontrol daha eklendi:

| Girdi | İşlev |
|---|---|
| **D-pad yukarı / aşağı** | Menteşe hedefini ±0,5 rad/s değiştirir (−20°…+110°) |
| **RB** | Serbest mafsal (yumuşak mod): menteşe yüzeyi takip eder |

```fish
rgz ramp90-intel --mafsal          # ya da --mafsal-tork 16
rgz ramp-trial 90 --mafsal         # joystick'siz otomatik manevra
```

Elle sürerken sıra aynı: R3 ile arka odayı aç → D-pad yukarı ile ön parçayı
duvar açısına kaldır → L3 ile ön odayı aç → iki kolu ileri it → ön oda duvarda
tutunca RB ile mafsalı serbest bırak ya da D-pad aşağı ile düzelt.

## Bu deneyin söylediği

1. **30° keskin geçiş mevcut tasarımla sorunsuz.** Vakum bile gerekmiyor.
2. **60° keskin geçiş sınırda ve oda yönetimine bağlı.** Geçişe girerken öndeki
   odanın kapatılması, rampaya oturunca tekrar açılması gerekiyor. Otonom
   kontrolcüde (V0.16) böyle bir "geçiş manevrası" yok; eklenmeli.
3. **90° keskin geçiş rijit gövdeyle mümkün değil, mafsallı gövdeyle mümkün.** Daha güçlü motor, daha
   yüksek vakum, daha yapışkan palet, büyütülmüş ön kasnak (2× ve 3×),
   kısaltılmış burun ve yuvarlatılmış köşe — hiçbiri çözmüyor. Gövdeyi ikiye
   bölüp 12 Nm'lik bir menteşe koyunca ve ön odayı duvara yapıştırınca çıkıyor
   (yukarıdaki mafsal bölümü). Gövdenin köşede
   bükülmesi gerekiyor — yani konuştuğumuz **mafsallı/körüklü alt şasi** bu
   deneyde doğrudan gerekçelendi. Aynı şekilde kavisli yüzeylerde de odaların
   yüzeyi takip edebilmesi için gövdenin bölünmesi gerekiyor.

Bunlar tek bir deney düzeninin, tek bir fizik motorunun ve ölçülmemiş sürtünme/
conta varsayımlarının sonucudur. Palet pabuçlarının gerçek teması yoktur
(her tarafta iki silindir yuvarlanma teması kullanılır), conta modeli geometriktir,
CFD değildir. "90° çıkamaz" sonucu bu modelde kesindir; gerçek robot için
kesinlik iddiası değil, güçlü bir uyarıdır.

## Doğrulama durumu

```bash
python 14_sharp_transition/test_ramp.py     # 13 çevrimdışı test
```

Testler (13 adet): keskin ve yuvarlatılmış profil geometrisi, köşede conta kaybı, üç açı
için dünya üretimi (link/joint sayısı, mimic yok, dört palet zarfı), `--burun kisa`
kamera farkı, X ve D modlarının bulunması ve elle ezilmesi, LB emniyeti (paletleri durdurur, vakumu korur), kol basışlarının
oda aç/kapat davranışı, eksik joystick mesajı, motorun takıldığında anma torkuna
çıkması, büyütülmüş ön kasnağın geometrisi (yarıçap, mil yüksekliği, tork sınırı)
ve kasnak oranlı palet kuvveti, D-pad ile menteşe hedefi ve RB ile serbest mafsal,
yükseltilmiş burnun mil yüksekliği ve kurulabilirlik sınırı.

Mafsallı gövdede ayrıca: dünya kurulumu (17 link, 16 eklem, 6,919 kg), dört
motorlu sürüş, menteşe servosu, otomatik geçiş manevrasının dört fazı ve
D-pad/RB ile elle menteşe kontrolü canlı Gazebo'da denendi.

Canlı Gazebo tarafında ayrıca doğruladıklarım: dünyanın üç açıda da açılması,
komut/telemetri yolunun çalışması, yerinde dönüş, komut kesilince paletlerin
durması, 60° rampada vakumla asılı kalma ve geri inme, sahte `/joy` mesajlarıyla
`joy → teleop → ros_gz_bridge → Gazebo` zincirinin uçtan uca çalışması.

Bu doğrulamalar E0 üzerinde değil, ayrı bir Linux ortamında (Gazebo Sim 10.7,
gz-transport 15, ROS 2 Lyrical, GUI'siz) yapılmıştır. **E0 üzerinde GUI ile
çalıştırma ve F310'un fiziksel olarak denenmesi henüz yapılmadı.**
