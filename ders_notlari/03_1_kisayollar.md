# 03.1 — Kısayollar ve GitHub

Shell script, terminal komutlarını dosyada toplar. Bash scriptleri .sh uzantılıdır. Fish alias kısa komut oluşturur; --save ile kalıcıdır. chmod +x çalıştırma izni verir. exec kabuk sürecini programla değiştirir. source dosyayı mevcut kabukta çalıştırır.

Kısayollar: rnode, rpub, rsub, rstatus, rbuild, rpull. Scriptler kendi depo konumunu bulur; Pixi ortamı varsayılan ~/ROS2_Robot. Herhangi bir dizinden çağrılabilir.

GitHub iş akışı: ChatGPT kodu depoya commit eder; E0 rpull ile indirir, gerekiyorsa rbuild çalıştırır, Node'ları başlatır ve sonuçları sohbetten bildirir. git pull --ff-only yalnızca fast-forward güncelleme yapar; ayrışmış geçmişi zorla değiştirmez. git status yerel değişiklikleri, git diff farkları gösterir. .gitignore takip dışı dosyaları belirler; önceden takip edilen dosyaları veya geçmişi temizlemez.

Sunumdan önce derle ve test et. Sunum sırasında rpub, rsub, rstatus. Ctrl+C ön plandaki programı durdurur. Gerçek donanım bağlanmadan önce güvenlik tasarımı ayrıca yapılmalıdır.
