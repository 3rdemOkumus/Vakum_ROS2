# FAX tasarımı — Gazebo aktarımı

Eski modelle (`14_sharp_transition`) **aynı simülasyon kodu**; değişen yalnızca model ve
geometriye bağlı sabitler. Fanlı iki oda, GT2 18T→36T (2:1) redüktör, 35 mm tamburlar ve
4 mm palet var.

## Çalıştırma

```fish
rgz ramp-deps            # bir kez (Python API + joy + bridge)
rgz fax30                # ya da fax60 / fax90   (Gazebo penceresi)
rgz ramp-bridge          # ayrı terminal
rgz ramp-joy             # ayrı terminal
rgz ramp-teleop          # ayrı terminal (14'teki aynı kumanda: LB emniyet, L3/R3 odalar)
rgz fax-trial 60 --vakum arka     # ekransız tekrarlanabilir deneme
rgz fax-test                      # çevrimdışı testler
```

Modeli yeniden üretmek (STEP güncellenince): `pip install cadquery trimesh numpy`, sonra
`python 15_fax_tasarim/build_fax.py --step yeni_montaj_duz.step`. STEP'te parça adları
`montaj_makro.py`'deki gibi kalmalı (`Alt_sasi`, `Oda_A`, `Tambur_tahrik_SAG`, ...).
Parçalar adına göre bağlantılara dağıtılır, konumlar STEP'in kendisinden okunur.

## Ne değişti

| | eski | FAX |
|---|---|---|
| yuvarlanma yarıçapı | 38 mm | 39 mm (tambur 35 + palet 4) |
| palet hızı hesabındaki yarıçap | 31,5 mm | 37 mm (varsayım: palet orta çizgisi) |
| azami palet hızı | 0,0676 m/s | 0,0794 m/s (aynı motor, 41 dev/dk, 2:1) |
| palet genişliği | 55 mm | 45 mm |
| tambur aralığı / palet aralığı | 460 / 347 mm | 440 / 329 mm |
| oda merkezleri | ±125 mm | ±115 mm, conta 220×220 |
| conta iç alanı | 0,040 m² | 0,0425 m² (CAD'den) |
| şasi taban yüksekliği | ~40 mm | **9 mm** |
| kütle | 6,07 kg | **3,74 kg** (varsayım, aşağıda) |

Motor torku, redüktör oranı, vakum basıncı (5000 Pa), sürtünme (0,6) ve conta kaçak
modeli **aynı**; bunların hiçbiri bu tasarım için ölçülmedi.

## Sonuçlar (µ=0,6 varsayım, başsız Gazebo, tam hız)

CAD'deki haliyle, 12 kombinasyonun (30/60/90° × yok/ikisi/ön/arka) **hiçbiri çıkamıyor**.
Neden: şasi plakası x=±260 mm'de, tambur önü ise 259 mm; plaka yerden 9 mm yüksekte.
Rampa köşesine yaklaşınca tambur değmeden şasi burnu rampaya giriyor (30°'de köşe 17 mm,
60°'de 30 mm yükseklikte olmalı).

Teşhis için şasi çarpışma kutusunun tabanını yükselttim (CAD'e yazılmadı, kalıcı değil):

| burun boşluğu | 30° | 60° |
|---|---|---|
| 9 mm (CAD) | takıldı | takıldı |
| 15 mm | takıldı | – |
| 20–25 mm | çıktı | – |
| 30 mm | – | takıldı |
| 35 mm | – | çıktı (yalnız arka oda açık) |
| 40 mm | 30°: dört vakum durumunun hepsi çıktı | 60°: yalnız **arka oda** çıktı; 90°: hiçbiri çıktı |

Yani burun yükseltilince eski tasarımla aynı tablo çıkıyor: 30° her durumda, 60° yalnız arka oda
açıkken, 90° rijit gövdeyle hiçbir durumda aşılamıyor.

## CAD'de bulduklarım (simden bağımsız)

* **Conta pabuçtan 5 mm aşağıda.** Conta alt yüzü z=−14 mm, palet yere değen nokta −9 mm.
  Sert conta olsa robot contaya oturur, paletler yere değmez. Simde contayı sıkışmış
  kabul edip yerden 2 mm yukarıya koydum (`CONTA_PAYI`).
* **İki motor çakışıyor:** `Motor_36GP_SAG` ile `_SOL` y=−4…+4 mm arasında iç içe (≈5,7 cm³).
* **`Oda_A` iki 36T kasnakla çakışıyor** (her biri ≈0,5 cm³); `Alt_sasi` ile GT2 kayışlar
  ≈0,06 cm³ ve `Oda_A` ile tahrik milleri ≈0,05 cm³.
* **SAĞ/SOL adları ters.** CAD'de `*_SAG` parçalar +Y tarafında; ROS'ta +Y soldur. Simde
  konuma göre adlandırdım: `*_SAG` → sol palet. Joystick sol kol → +Y tarafındaki palet.

## Varsayımlar ve sınırlar

* **Kütle ölçülmedi.** Baskı parçaları 1000 kg/m³ etkin yoğunluk, motor 0,25 kg, fan 0,20 kg,
  kamera 0,045 kg (`tasarim.py`). Eski modelin 6,07 kg'ı daha ağırdı; kütle tırmanışı etkiler.
* Fan basıncı 5000 Pa olarak aynı bırakıldı; yeni fanın eğrisi bilinmiyor.
* Palet etkin yarıçapı 37 mm varsayım; hız oranını değiştirir, çekişi değiştirmez.
* Çarpışmalar sadeleştirildi: şasi+kapak tek kutu, oda gövdesi kutu, kamera 8 dilimli kutular,
  paletler uçlarda yuvarlanan silindir (eski yaklaşımın aynısı).
* Mafsallı gövde bu tasarımda yok; `--mafsal` desteklenmiyor.
* Gerçek F310 ile bu tasarımda denenmedi.

## Dosyalar

`build_fax.py` (STEP→SDF/URDF/mesh) · `stepoku.py` · `tasarim.py` (ölçüler, malzeme) ·
`fax_physics.py` (13'ün sabitleri + yeni geometri) · `world.py`, `course.py`, `drive.py`,
`ramp_system.py`, `trial.py`, `matrix.py` (14'ün kopyaları, yalnız model yolu/sabitler farklı) ·
`cad/` (STEP ve montaj makrosu) · `../src/vacuum_fax_description/` (üretilen paket).
