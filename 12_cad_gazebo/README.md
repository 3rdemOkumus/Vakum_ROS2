# V0.13 — CAD tabanlı paletli robot ve vakum kuvveti deneyi

Bu çalışmada CATIA'da oluşturduğum yapı bakım ve denetim robotunun mekanik montajını
ROS 2 ve Gazebo Sim ortamına aktardım. Amacım, gerçek geometriden uzaklaşmadan
robotun hareketini, güç aktarımını ve vakum kuvvetinin zemin temasına etkisini
deneysel olarak incelemek.

## Mekanik model

- Montaj kaynağı: `ROS2_Montaj_Deney/Montaj_V1.step.stp`.
- 91 katı gövdeyi CAD koordinatları korunarak 25 adet STL mesh dosyasına dönüştürdüm.
- URDF'de 10 link, 4 döner ve 5 sabit joint tanımladım.
- Robotun ön yönünü kamera kulesinin bulunduğu taraf (+X) olarak kabul ettim.
  Tahrikli kasnaklar karşı tarafta (arka, −X); ön kasnaklar motora bağlı değildir.
- Ön/arka kasnak merkezleri X = ±230 mm, sol/sağ merkezleri Y = ±173,5 mm.
- Montaj görsel boyutu yaklaşık 580 × 416 × 177 mm. Varsayılan malzeme
  yoğunluklarına göre hesapladığım tahmini kütle 6,07 kg'dır.

## Paletli hareket sistemi

İlk sürümde dört kasnak üzerinden yaptığım diferansiyel sürüş yaklaşımını
değiştirdim. Gazebo'nun `TrackedVehicle` ve `TrackController` sistemlerini kullanarak
palet-zemin temasını hareketli yüzey olarak modelledim.

```mermaid
flowchart TD
    A["Hız komutu (Twist)"] --> B["TrackedVehicle: sol/sağ hedef"]
    B --> C["Arka kasnak motor kontrolü"]
    C --> D["Ölçülen arka kasnak açısal hızı"]
    D --> E["Palet hızı: v = ωr"]
    E --> F["TrackController: zemin teması"]
    C --> G["Ön kasnak: pasif takipçi (mimic)"]
    F --> H["Palet odometrisi ve görsel pabuçlar"]
```

Yalnızca iki arka joint'e motor hız komutu gönderilir. Ön kasnaklar 1:1
mimic kısıtıyla arka kasnak hareketini takip eder. Arka kasnak hızı
Gazebo'nun joint state mesajından okunur ve CAD'deki 31,5 mm kasnak
yarıçapı kullanılarak palet yüzey hızına dönüştürülür (v = ωr).
Gövdeyi hareket ettiren temas kuvvetleri, tekerlek çarpışmaları yerine
Gazebo'nun gerçek fizik motorunda palet temas yüzeyleri üzerinden hesaplanır.
Her palet için 44 görsel pabuç; palet odometrisinin konumuna göre kapalı yörüngede
hareket eder. Orijinal CAD palet mesh'i ve diğer parçaların geometrisi korunmuştur.

Bu aşamada güç aktarımı kinematik olarak modellenmiştir; her pabuç ayrı fiziksel
gövde değildir. Palet gerilmesi, dişli teması, kayış deformasyonu, gerçek motor
torku ve verimi doğrulanmış değildir. CAD içindeki motor konumlarını değiştirmedim.
Yerleşim ve tahrik yönü değişikliği simülasyon bağlantılarında tanımlanmıştır.

## Vakum kuvveti

İki bağımsız vakum odasının etkisini basınç farkından kaynaklanan eşdeğer normal
kuvvet olarak modelledim. Her bir odanın etkin yüzey alanı 200 × 200 mm olarak kabul
edilmiştir:

**F = ΔP × A**, A = 0,04 m².

| Basınç farkı | Bir oda | İki oda |
|---:|---:|---:|
| 0 Pa | 0 N | 0 N |
| 1000 Pa | 40 N | 80 N |
| 2500 Pa | 100 N | 200 N |
| 5000 Pa | 200 N | 400 N |
| 6000 Pa | 240 N | 480 N |

`ApplyLinkWrench` sistemi sayesinde ön ve arka odalara ayrı ayrı, dünya
koordinatında aşağı yönde (−Z) sürekli kuvvet uygulanır. Yeni değer, önceki
kuvveti kaldırarak onun yerine geçer. Yatay zemin deneyidir; gerçek vakum
kaçakları, fan akışı, yüzey sızdırmazlığı veya duvara tutunma henüz modellenmemiştir.

## Çalıştırma

Mevcut CachyOS / Gazebo Jetty Pixi ortamı kullanılır. Önce eski Gazebo'yu kapat.
Repo kökünde:

```bash
git pull --ff-only
rgz cad
```

Python transport bağımlılığı eksikse yalnızca bir kez:

```bash
rgz cad-deps
rgz cad
```

`rgz` yoksa repo kökünde `bash kisayollar/gazebo_tools.sh cad` çalıştırılabilir.
Grafik hatasında `rgz cad-software`, GUI olmadan `rgz cad-server`.
Normal başlatmada arka motor/palet senkronizasyon yardımcısı otomatik açılır.

İkinci terminal:

```bash
rgz native-drive 0.1 0.0
rgz native-drive 0.0 0.6
rgz native-stop
```

Vakum deneyi için simülasyon çalışırken:

```bash
rgz vacuum front 2500
rgz vacuum rear 5000
rgz vacuum both 5000
rgz vacuum both 0
```

Komutlar Pa cinsinden 0–6000 aralığındadır; 0 uygulanan kuvveti temizler.
Önce düşük kuvvetlerle çalışıp hareketi gözlemle, ardından karşılaştırma yap.
Son komut vakumu kapatır; motor komutu ayrıca durdurulmalıdır.

ROS 2 ile kullanım: ayrı terminalde `rgz bridge`, diğerinde
`rgz drive 0.1 0.0 3`, `rgz odom` ve `rgz joints`.
İki Gazebo dünyası aynı eğitim topic'lerini kullandığı için eşzamanlı açılmamalıdır.
`TrackedVehicle` odometrisi hedef hız temellidir; bağımsız gerçek konum ölçümü
olarak değerlendirilmemelidir. Kamera kulesi sabit; eski `rgz camera` bu model için geçerli değildir.

## Dosyalar ve doğrulama

- [URDF](../src/vacuum_cad_description/urdf/vacuum_cad_v1.urdf)
- [SDF modeli](../src/vacuum_cad_description/model.sdf)
- [Gazebo dünyası](cad_lab.sdf)
- [Arka motor ve palet kontrolü](track_motion.py)
- [CAD dönüştürücü](generate_model.py)
- [Çevrimdışı kontrol](check_model.py)

```bash
python3 12_cad_gazebo/check_model.py
```

Mesh boyutları, eklem eksenleri, arka motor ve ön takipçi eşlemesi,
palet kapalı yörüngesi, kuvvet komutları ve yapısal XML kontrolleri geçti.
Gazebo çalışma zamanı testi E0 / CachyOS üzerinde yapılacaktır.

### Teknik referanslar

- [Gazebo Sim 10 — TrackedVehicle](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1TrackedVehicle.html)
- [Gazebo Sim 10 — TrackController](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1TrackController.html)
- [Gazebo Sim 10 — ApplyLinkWrench](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1ApplyLinkWrench.html)
- [Gazebo Transport 15 — Python interface](https://gazebosim.org/api/transport/15/python.html)
