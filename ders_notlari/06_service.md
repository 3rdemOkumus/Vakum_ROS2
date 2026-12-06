# Yan ders 06 — Service ve Client

Ana teori ayrı ilerler: sıradaki ana konu 12 — Launch ve Parameters.

## Amaç

Bir Python Service Server ve Python Client ile sanal fan durumunu değiştirmek. Önceki dersler korunur. Bu deney basınç Node'larından bağımsızdır; gerçek donanımı sürmez.

Topic sürekli/asenkron veri akışı içindir. Service istek-cevap mekanizmasıdır. Client isteği gönderir, Server callback içinde işler ve cevap döndürür. Uzun görevler için Action daha uygundur.

## Arayüz

Service adı: /fan_enable. Tipi: std_srvs/srv/SetBool (hazır ROS 2 arayüzü).

```
bool data
---
bool success
string message
```

--- işareti Request ve Response alanlarını ayırır. data=True açma, data=False kapama isteğidir. success işlemin uygulama düzeyindeki sonucunu, message açıklamayı taşır. success=True bu deneyde yalnızca sanal değişkenin güncellendiği anlamına gelir; fiziksel fanın çalıştığını kanıtlamaz.

## Kurulum ve deney

Herhangi bir dizinden:
```fish
rpull
source ~/Vakum_ROS2/kisayollar/setup_fish.fish
```

Yeni C++ veya özel arayüz yok; yalnızca bu ders için rbuild gerekmez. Pixi ortamında std_srvs gerekir. Kontrol: cd ~/ROS2_Robot; pixi run ros2 interface show std_srvs/srv/SetBool. Eksikse hata çıktısını incele.

Terminal 1: rservice. Server başlar, sanal fan başlangıçta kapalıdır.
Terminal 2: rfan on; sonra rfan off. Her komut bir Client Node oluşturur, istek gönderir, cevabı bekler ve kapanır. Server çalışmaya devam eder.
Terminal 3 (isteğe bağlı): rservicetool list, rservicetool show, rservicetool type.

Beklenen: on -> success=True, message=Sanal fan: ACIK; off -> success=True, message=Sanal fan: KAPALI. Aynı komut tekrar gönderilirse durum aynı kalır.

Server'ı Ctrl+C ile kapat, rfan on çalıştır. Client yaklaşık 3 saniye Service arar ve bulamazsa hata verir. Server'ı yeniden başlat; sanal durum yeniden kapalıdır.

## Kod mantığı

Server: create_service(SetBool, "/fan_enable", self.handle_fan). Callback request ve response alır; request.data değerini saklar; response.success ve response.message doldurur; response döndürür.

Client: create_client(SetBool, "/fan_enable"); wait_for_service(timeout_sec=3.0); SetBool.Request(); request.data; call_async(request); spin_until_future_complete(..., timeout_sec=5.0); future.result().

call_async hemen bir Future döndürür. Future ileride gelecek cevabı temsil eder. Bu tek seferlik Client programı spin ile en fazla yaklaşık 5 saniye cevabı bekler. Zaman aşımı, komutun uygulanmadığını kanıtlamaz; yalnızca cevabın süresinde alınmadığını gösterir.

Uygulamaya ait iki Node (Client çalışırken), bir Service, bir Server, bir Client. ROS 2'nin otomatik parametre servisleri dahil değildir. Uygulamaya ait özel Topic yoktur.

## Güvenlik sınırı

Gerçek vakum fanını açma/kapama komutuna bağlamadık. Gerçek robotta duvarda tutunma, basınç ölçümleri, donanım kilitlemeleri, hata durumları ve güvenli geçişler ayrıca tasarlanmalıdır. Bu Service acil durdurma sistemi değildir. Önceki dersin sensör zaman aşımı eksikliği de bu dersle çözülmez.
