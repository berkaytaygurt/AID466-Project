# Doğrulama kaydı

## 30 Kasım 2026 — yayımlanan fork düzeni

Depo kökünden `./aid466 build` ile yeni Docker imajı ve boş `.workspace/` üzerinde ROS paketi derlendi. Ana ortam Linux x86_64; konteyner Ubuntu 22.04.5, ROS Humble ve Gazebo Classic 11.10.2. Temel imaj digest ile sabittir. Yazılımsal Mesa çizimi ve Xvfb kullanıldı.

Yeni kök dizin / kaynak bağlama düzeninden üç tam hastane rotası çalıştırıldı. World içindeki son kullanıcı ayarı olan **0.6 m/s** hız korundu.

| Hedef | Tam rota | Düz bölüm maksimum hata | Dönüş maksimum hata | İkinci koridor maksimum hata | Son ölçüm |
|---|---|---|---|---|---|
| 0.6 m | Geçti | 2.10 cm | 2.48 cm | 1.92 cm | 0.581 m |
| 1.2 m | Geçti | 2.09 cm | 2.78 cm | 7.64 cm | 1.181 m |
| 2.0 m | Geçti | 2.07 cm | 3.87 cm | 1.92 cm | 1.981 m |

1.2 m koşusunda arka ve genel görünüş kamera akışları da tüketildi. Kişinin (24,20) konumuna ulaşması, robotun dönüşü tamamlaması, yaklaşma sonrası mesafe hatası, yanal rota sapması ve son mesafe kontrol edildi. Makinece okunabilir özetler bu dizinin `validation/` alt klasöründedir; ham kayıtlar yerel `results/` altında kalır.

### Mesaj eşleştirme sınırı

Bağımsız mesafe hesabında kişi ve robot odometrilerinin zaman damgaları en çok 25 ms farklı olabilir. `/follower/gap` ise zaman damgasız `Float64` mesajıdır. Kamera yükünde son alınan raporun, son odometriyle aynı ana ait olmaması nedeniyle anlık fark oluşabilir. İlk 1.2 m çalışması bu tanılama karşılaştırmasından başarısız sayıldı; fiziksel rota ve bağımsız hata ölçümü başarılıydı.

Doğrulama betiği bu karşılaştırmayı `reported_gap_agrees` alanında tanılama olarak korur. Kabul ölçütü; zaman eşleşmeli konumlardan ölçülen hata, rotanın tamamlanması, son mesafe, metrik yayınının gelmesi ve istenen kamera akışlarıdır. Bu değişiklik hareket kontrolcüsünü değiştirmez. 1.2 m kamera koşusu güncellenmiş doğrulayıcıyla tekrar çalıştırıldı.

### Diğer kontroller

- Docker Compose yapılandırması ve Bash söz dizimi kontrol edildi.
- Yerel Fuel `model://` kaynaklarının bulunduğu doğrulandı.
- Yalnızca bir ROS paketi keşfedildi; makineye özel dış kaynak klasörüne bağımlılık kaldırıldı.
- Git içeriğinde runtime/derleme klasörleri ve kişisel video kayıtları bulunmadığı kontrol edildi.
- Kaynak kodu, metin belgeleri ve satır sonu kontrolleri yapıldı; indirilen model varlıklarının özgün baytları korundu.

## Önceki işlevsel kontroller

18 Kasım 2026 geliştirmesinde 0.7 m/s hızla üç mesafede rota, canlı mesafe değişimi, yürüyüş durdur/devam et, kontrolcü etkinleştirme/kapatma, Tk panelinde üç mesafe düğmesi ve tek kontrolcü kullanımı kontrol edildi. Eski düz koridor için kamera, LiDAR, odometri ve kararlı mesafe testi de geçti. Bunlar bu yayın hazırlığında tekrar çalıştırılmadı.

Baş kamerası ayrı simülasyon örneğinde `Head` referansından 0.12 m yukarıda (yaklaşık 1.66 m), 10° aşağı bakışta ve yaklaşık 110° yatay görüş açısında ölçüldü. Kaydedilmiş bir klipten alınan kare README’ye eklendi.

Video zamanlaması, eski fotoğraf/değerlendirme akışlarının hastaneye uyarlanması, görüntüden kişi tespiti ve gerçek robot kabulü tamamlanmış değildir. README bu sınırları ayrıca açıklar.
