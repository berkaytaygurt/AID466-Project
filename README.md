# AID466 — Hastane Koridorunda İnsan Takip Simülasyonu

ROS 2 Humble ve Gazebo Classic 11 üzerinde, yürüyen bir insanı farklı mesafelerden takip eden MARBLE HD2 robot simülasyonu. Bu depo, [Kaan0116/AID466-Project](https://github.com/Kaan0116/AID466-Project) projesinin hastane ortamı, dönüşlü rota ve Docker kurulumu eklenmiş fork'udur.

Araştırma amacı: **takip mesafesinin insanın konfor ve algılanan güvenliği üzerindeki etkisini incelemek için tutarlı görüntüler üretmek.** Takip hedefleri **0,6 / 1,2 / 2,0 m** olarak seçilebilir.

![L biçimindeki hastane ortamı](docs/images/hospital-overview.png)

## Bu fork'ta neler var?

- Resepsiyon, bekleme alanı, hasta odaları ve tıbbi ekipmanlar içeren, üstü açık hastane katı.
- Koridor sonunda 90° sola dönüp ikinci koridor boyunca ilerleyen animasyonlu insan.
- MARBLE görsellerine eklenmiş hareketli 2B taban, çarpışma geometrileri ve odometri.
- İnsanın geçtiği konum izini izleyen yön kontrolü ve mesafe kontrolü.
- Baş referansını takip eden, göz hizasında ve hafif aşağı bakan arka kamera.
- Üç mesafe düğmesi, kamera görünümü ve yürüt/durdur kontrolleri bulunan panel.
- Kaynak koduna bağlanan, sonuçları bilgisayarda tutan Docker kurulumu.
- Orijinal düz koridor sahnesi ve yardımcı betikler.

## Hızlı başlangıç

Gereksinimler: **Linux, Docker Engine, Docker Compose v2 veya sonrası**. Grafik arayüz için çalışan X11/XWayland oturumu ve ana sistemde `xauth` gerekir. Kurulum Linux x86_64 üzerinde denenmiştir. ROS ve Gazebo konteyner içine kurulur.

```bash
git clone https://github.com/EfeDogan/AID466-Project.git
cd AID466-Project
./aid466 build
./aid466 sim world:=hospital_world.world target_gap:=1.2
```

İlk derlemede birkaç GB'lık temel imaj ve bağımlılıklar indirilir. Docker'ın mevcut kullanıcınızla çalışabildiğini `docker info` ve `docker compose version` ile kontrol edebilirsiniz. `xauth` eksikse Ubuntu'da `sudo apt-get install xauth` ile kurulur.

İnsan başlangıçta 3 simülasyon saniyesi bekler, ardından yürür. Köşede **sola döner**, ikinci koridorun sonuna ulaşınca durur. Rota döngü yapmaz. Robot seçili mesafeye yaklaşarak insanı takip eder.

Kapatmak için simülasyon terminalinde **Ctrl+C** kullanın. Konteyneri tamamen kapatmak için:

```bash
./aid466 stop
```

Kaynak kodu ve sonuçlar korunur. Yeni koşu için aynı `sim` komutunu yeniden çalıştırın. Açık simülasyon varken ikinci bir kopya başlatılmaz.

### Ekransız kullanım

```bash
./aid466 headless world:=hospital_world.world target_gap:=1.2
```

Bu komut, kamera sensörleri için konteyner içinde Xvfb kullanır. Grafik pencere açılmaz. Docker ayarları varsayılan olarak Mesa yazılımsal çizimini kullanır; GPU erişimi gerektirmez. NVIDIA hızlandırması bu depoda yapılandırılmamıştır.

## Mesafe, yürüyüş ve panel

Simülasyon açıkken ikinci terminalde, depo kökünde çalıştırın:

```bash
./aid466 gap 0.6
./aid466 gap 1.2
./aid466 gap 2.0
./aid466 pause
./aid466 walk
./aid466 panel
```

Her `gap` komutu kontrolcünün hedefini anında değiştirir. `pause` / `walk` insanı durdurur ve devam ettirir. İnsan dururken daha büyük bir mesafe seçildiğinde robot yavaşça geri giderek aralığı açabilir.

Panel açıldığında insan durur. Bir mesafe seçip **Follower** ve **Yürüt** düğmelerini kullanın. Follower düğmesi var olan hastane kontrolcüsünü kullanır; ikinci kontrolcü oluşturmaz. Panel kapanırken insan ve hastane kontrolcüsü durdurulur. Tekrar kullanmak için paneli açıp bu düğmelerle etkinleştirin.

`walk`, bitmiş rotayı başa sarmaz. Rotayı tekrar yürütmek için simülasyonu kapatıp yeniden başlatın.

**Takip için `preview:=true` vermeyin.** Bu seçenek yalnızca ortamı göstermek içindir ve kontrolcüyü kapatır.

## Kamera ve hız ayarları

Ayarlar [worlds/hospital_world.world](worlds/hospital_world.world) içindeki `hospital_actor` eklentisinde bulunur:

```xml
<speed>.6</speed>
<start_delay>3</start_delay>
<camera_eye_offset>.12</camera_eye_offset>
<camera_back_offset>.10</camera_back_offset>
<camera_pitch>0.17453292519943295</camera_pitch>
```

| Parametre | Anlamı |
|---|---|
| `speed` | Varsayılan yürüyüş hızı, m/s. Bu kopyada kullanıcının son ayarı **0,6 m/s** korunmuştur. |
| `start_delay` | Yürüyüş öncesi bekleme, simülasyon saniyesi. |
| `camera_eye_offset` | `Head` iskelet referansından yukarı göz seviyesi ofseti, metre. |
| `camera_back_offset` | Başın arkasına doğru kamera ofseti, metre. |
| `camera_pitch` | Aşağı bakış açısı, radyan. `0` yatay, `0.1745` yaklaşık 10°. |

Kamera bu modelde yaklaşık **1,66 m** yüksektedir. `person_camera_rig` sensörünün `horizontal_fov` alanı **1.92 radyan**, yaklaşık **110°** görüş açısıdır. Kamera pozu her karede eklenti tarafından güncellendiğinden açı ayarı için eklentinin `camera_pitch` değerini kullanın.

**Panel kendi hızını gönderir:** [scripts/demo_panel.py](scripts/demo_panel.py) içindeki `PERSON_SPEED = 0.8`, panelde Yürüt seçiliyken world dosyasındaki başlangıç hızının yerine geçer. Panel ile farklı hız istiyorsanız bu değeri değiştirip paneli yeniden açın.

World ayarları için sahneyi yeniden başlatmak yeterlidir. C++ eklentisi veya yeni dosyalar değiştiğinde:

```bash
./aid466 stop
./aid466 build
./aid466 sim world:=hospital_world.world target_gap:=1.2
```

![Baş hizasındaki kameradan kayıt örneği](docs/images/head-camera.png)

## Video ve diğer çıktılar

Simülasyon açıkken ikinci terminalde:

```bash
./aid466 video --gap 1.2
```

Çıktı: **`results/videos/clip_gap_1.2m.mp4`**. Betik `/person/rear_cam/image_raw` akışını kaydeder. **Aynı isimli dosyanın üzerine yazar.** `--gap` yalnızca dosya adını ve görüntü etiketini belirler; robotun hedefini değiştirmez. Önce `./aid466 gap 1.2` ile hedefi ayarlayın.

Kayıt süresi [scripts/record_clip.py](scripts/record_clip.py) içindeki `DURATION = 30.0` değeridir. Mevcut betik kareleri sabit **30 FPS** ile kodlar; hastane kamerası **10 Hz** yayınlar. Bu nedenle video, toplanan duvar saati süresinden kısa ve hızlı oynayabilir. Kare zamanlaması henüz düzeltilmemiştir; araştırma verisi üretmeden önce bu farkı hesaba katın. Veri akışı kesildiğinde başarı raporunun dosya içeriğini doğrulaması da geliştirmeye açıktır.

Fotoğraf serisi `capture_stills.py` ve araştırma değerlendirmesi `evaluate_system.py` orijinal projeden gelir. **Hastane actor/robot akışına uçtan uca uyarlanmış değillerdir.** Fotoğraf betiği kendi follower sürecini başlattığından açık kontrolcüyle doğrudan beraber kullanmayın.

## Diğer world dosyaları

```bash
# Orijinal düz koridor
./aid466 sim world:=corridor.world target_gap:=1.2

# Kaydedilmiş alternatif koridor
./aid466 sim world:=new_corridor.world
```

Yeni `.world` dosyasını `worlds/` içine koyup `world:=dosya.world` ile seçebilirsiniz. Yeni world için tekrar derleme gerekmez; başlatıcı kaynak klasörüne doğrudan erişir. Kayıtlı world içinde `study_robot` veya `person` varsa aynı varlık yeniden eklenmez. Gerekirse `spawn_robot:=false` / `spawn_person:=false` ile elle kontrol edin.

Hastane eklentisini içeren world otomatik olarak yeni 2B kontrolcüyü seçer. Orijinal world eski kontrolcüyü kullanır. `v_person` argümanı eski kontrolcüye aittir; hastane actor hızı yukarıdaki `speed` ayarı veya panelden yönetilir.

## Kod yapısı ve geliştirmeye devam etme

```text
.
├── aid466 / compose.yaml / Dockerfile   # Docker kurulumu ve günlük komutlar
├── worlds/hospital_world.world          # Hastane, rota ve kamera parametreleri
├── src/hospital_actor_plugin.cpp        # Actor animasyonu, odometri, baş kamerası
├── following_study/hospital_follower.py # 2B rota/mesafe kontrolcüsü
├── following_study/follower_node.py     # Orijinal düz koridor kontrolcüsü
├── models/hospital_*/                   # Yerel Fuel modelleri ve kaynak bilgileri
├── scripts/demo_panel.py                # Üç mesafeli arayüz
├── scripts/record_clip.py               # MP4 kayıt betiği
├── scripts/verify_hospital_tracking.py  # Bir tam rotanın bağımsız ölçümü
├── tools/                              # Sahne üretimi ve koridor doğrulaması
├── HOSPITAL_ASSETS.md                   # Model kaynakları/lisanslar/uyarlamalar
└── docs/                               # Görseller, doğrulama notu ve eski README
```

Depo kökü aynı zamanda `following_study` ROS paketidir. Docker, depoyu `/home/ros/ros2_ws/src/following_study` içine bağlar. Derlemeler `.workspace/`, sonuçlar `results/`, geçici ekran yetkisi `.runtime/` içinde kalır; bunlar Git'e alınmaz.

```bash
./aid466 shell
# Konteyner içinde ROS ve paket ortamı hazırdır:
ros2 node list
ros2 topic echo /follower/gap
```

Tek komut için `./aid466 exec ros2 topic list` kullanın. Kaynakları kendi editörünüzle düzenleyin; Python modülleri symlink kurulumu ile kaynaktan okunur. C++ ve CMake değişikliklerinde `./aid466 build` gerekir.

`tools/generate_hospital_world.py` mevcut world'ü ezmeyi reddeder; temel sahneyi yeniden üretmek içindir. `tools/update_hospital_tracking.py` mevcut hastane world'ünü ve MARBLE modelini düzenler. Elle yaptığınız sahne değişikliklerini commit etmeden bu üretim araçlarını çalıştırmayın.

Katkı için yeni bir Git branch açın, değişikliği aşağıdaki testlerle doğrulayın ve fork üzerinden pull request hazırlayın. Orijinal projenin eski yönergeleri [docs/UPSTREAM_README.md](docs/UPSTREAM_README.md) içinde korunmuştur; bu README güncel Docker/hastane akışıdır.

## Konular ve mesafenin anlamı

| Konu | İçerik |
|---|---|
| `/person/odom` | İnsanın dünya koordinatı, yönü ve hızı |
| `/robot/odom` | MARBLE planar taban odometrisi |
| `/cmd_vel` | Robotun hız komutu |
| `/person/cmd_vel` | Actor hızını değiştirir; negatif hız 0'a, 1.2 m/s üstü 1.2'ye sınırlanır |
| `/follower/gap`, `/follower/gap_error`, `/follower/steady` | Takip mesafesi, hata ve kararlılık |
| `/person/rear_cam/image_raw` | Baş hizasındaki arka kamera, 1280×720, 10 Hz |
| `/overview_cam/image_raw` | Genel görünüş, 1 Hz |
| `/hospital/corridor/image_raw` | Sabit koridor kamerası, 1 Hz |

```text
gap = yatay merkezler arası uzaklık − 0.70 m robot ileri referansı − 0.225 m kişi referansı
```

Bu, gövde referans mesafesidir; animasyonlu ağların en yakın yüzey noktaları hesaplanmaz. Takip simülasyonun ground-truth odometrisini kullanır. Görüntüden kişi algılama, genel engelden kaçınma ve fiziksel palet/süspansiyon modeli bu kapsamda yoktur. Robot, yerçekimi kapalı 2B planar hız tabanı ile modellenir.

## Doğrulama

İmaj ve kaynakları derledikten sonra, açık simülasyon yokken:

```bash
./aid466 verify-hospital --gap 0.6
./aid466 verify-hospital --gap 1.2 --camera-traffic
./aid466 verify-hospital --gap 2.0
```

Her komut kendi koşusunu başlatıp bitirir; `results/hospital_tracking/gap_*/` içine CSV, metrikler ve launch logu yazar. Başlangıçtaki yaklaşma evresi sonrası düz koridor, dönüş ve ikinci koridor hataları ayrı değerlendirilir. Mesafe ölçümünde farklı zamanlara ait odometri örneklerinin karışması önlenir. `/follower/gap` zaman damgasız `Float64` olduğundan bu yayınla anlık eşitlik karşılaştırması yalnızca tanılama bilgisidir; kabul ölçütü zaman eşleşmeli konumlardan hesaplanan hatadır. Daha kesin telemetri eşleştirmesi için zaman damgalı bir metrik mesajı eklenebilir.

Eski koridoru `target_gap:=1.2` ile açık tutup ayrı terminalde `./aid466 verify` çalıştırabilirsiniz.

Önceki tam rota ve kamera kontrollerinin kapsamı ile bu fork'un temiz kurulum kontrolü [docs/VALIDATION.md](docs/VALIDATION.md) içinde kayıtlıdır. Bir simülasyon testinin geçmesi gerçek robot üzerinde doğrulama anlamına gelmez.

## Model kaynakları ve lisanslar

Proje kodu upstream `package.xml` ve README'de MIT olarak belirtilmiştir. Fuel modelleri kendi lisanslarını korur: Walking actor CC0; OpenRobotics modelleri CC BY 4.0. Kaynak, sürüm, indirme hash'i ve yerel uyarlamalar [HOSPITAL_ASSETS.md](HOSPITAL_ASSETS.md), [config/hospital_assets.json](config/hospital_assets.json) ve modellerin `FUEL_SOURCE.json` dosyalarındadır. Model dosyaları depoda bulunduğundan sahneyi açarken Fuel'den yeniden indirme gerekmez.
