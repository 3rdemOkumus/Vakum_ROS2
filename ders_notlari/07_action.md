# Yan ders 07 — Action

Ana teori ayrı ilerler; sıradaki ana konu 12 — Launch ve Parameters.

Action uzun süren görevlerde Goal (istek), Feedback (ilerleme), Result (sonuç) ve Cancel (iptal isteği) sağlar. Goal kabul veya ret edilebilir. İptal isteği, görevin anında durduğu anlamına gelmez. Action altyapısı servisler ve topic'ler kullanır.

## Özel Action arayüzü

src/vacuum_interfaces/action/MoveDistance.action:
```
float32 distance_m
---
float32 traveled_m
string message
---
float32 traveled_m
float32 progress_percent
```
Dosyada sıra Goal, Result, Feedback şeklindedir. ROSIDL arayüz kodlarını üretir. Action adı /move_distance; tipi vacuum_interfaces/action/MoveDistance.

## Çalıştırma

Eski Node'ları durdur. Herhangi bir dizinde:
```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
rbuild
```
Python kullanılmasına rağmen yeni .action tanımı nedeniyle derleme gerekir. ROSIDL ve action_msgs bağımlılıkları gereklidir.

Terminal 1: raction server
Terminal 2: raction move 20
Beklenen: Goal kabulü, ilerleme mesajları, yaklaşık 10 saniye sonra SUCCEEDED ve 20 m.
Sonra aynı terminalde raction move 20 --cancel-at 50: %50 civarında Cancel isteği, kabul edilirse CANCELED sonucu. İptal işlenene kadar sanal ilerleme biraz artabilir.
Terminal 3: raction list, raction info, raction show.

## Kod mantığı

Server: ActionServer; goal_callback geçerli mesafe ve meşgul durumunu kontrol eder; execute_callback görevi yürütür; publish_feedback ilerleme yayınlar; cancel_callback iptal isteğini kabul eder; is_cancel_requested kontrol edilir; succeed/canceled/abort son durumu belirler. ReentrantCallbackGroup ve MultiThreadedExecutor uzun görev sürerken iptal isteğinin de işlenmesine imkân verir. Lock aynı anda ikinci görevin kabulünü önler.

Client: ActionClient, wait_for_server, send_goal_async, feedback_callback, get_result_async. Goal handle kabul durumunu ve ilgili görevi temsil eder. cancel_goal_async iptal isteği gönderir; nihai durumu Result ile kontrol et. Ctrl+C ile Client'ı kapatmak görevi kendiliğinden iptal etmez. Zaman aşımı görevin durduğunu göstermez.

## Sınırlar

Yalnızca sanal sayaç: her 250 ms'de 0.5 m, yaklaşık 2 m/s; 0-100 m aralığında pozitif hedef. Gerçek motor, /cmd_vel, odometri, vakum güvenliği veya acil durdurma yok. İşletim sistemi zamanlaması kesin değildir. Bir görev sırasında ikinci görev reddedilir. Gerçek donanım için ayrı güvenlik ve kontrol tasarımı gerekir.
