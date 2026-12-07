# AID466 — Hastane Koridorunda İnsan Takip Simülasyonu

ROS 2 Humble ve Gazebo Classic 11 üzerinde, yürüyen bir insanı farklı mesafelerden takip eden MARBLE HD2 robot simülasyonu. Bu depo [EfeDogan/AID466-Project](https://github.com/EfeDogan/AID466-Project) üzerine kuruludur. O depo da [Kaan0116/AID466-Project](https://github.com/Kaan0116/AID466-Project) projesinin hastane ortamı, dönüşlü rota ve Docker kurulumu eklenmiş fork'udur.

Araştırma amacı: **takip mesafesinin insanın konfor ve algılanan güvenliği üzerindeki etkisini incelemek için tutarlı görüntüler üretmek.** Takip hedefleri **0,6 / 1,2 / 2,0 m** olarak seçilebilir.

Projede ne yaptığımız, neyi karşılaştırdığımız ve neyi ölçeceğimiz: [Proje açıklaması (PDF)](Proje_Aciklamasi.pdf)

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
git clone https://github.com/berkaytaygurt/AID466-Project.git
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
<camera_pitch>0.5235987755982988</camera_pitch>
```

| Parametre | Anlamı |
|---|---|
| `speed` | Varsayılan yürüyüş hızı, m/s. Bu kopyada kullanıcının son ayarı **0,6 m/s** korunmuştur. |
| `start_delay` | Yürüyüş öncesi bekleme, simülasyon saniyesi. |
| `camera_eye_offset` | `Head` iskelet referansından yukarı göz seviyesi ofseti, metre. |
| `camera_back_offset` | Başın arkasına doğru kamera ofseti, metre. |
| `camera_pitch` | Aşağı bakış açısı, radyan. `0` yatay, `0.5236` yaklaşık 30° (0,6 m'de robotun önü de görünür). |

Kamera bu modelde yaklaşık **1,66 m** yüksektedir. `person_camera_rig` sensörünün `horizontal_fov` alanı **1.92 radyan**, yaklaşık **110°** görüş açısıdır. Hikâye sahnelerinde (`hospital_story.world`, `hospital_lidar.world`) ise **90°** ve **34°** aşağı eğim kullanılır (`tools/make_people_world.py` içindeki `STORY_CAMERA`). 110° robotu olduğundan uzak gösterdiği için daraltıldı; 75°'de robot, hemşireye yol verip geride kalınca görüntüden çıkıyordu. Kamera pozu her karede eklenti tarafından güncellendiğinden açı ayarı için eklentinin `camera_pitch` değerini kullanın.

**Panel kendi hızını gönderir:** [scripts/demo_panel.py](scripts/demo_panel.py) içindeki `PERSON_SPEED = 0.8`, panelde Yürüt seçiliyken world dosyasındaki başlangıç hızının yerine geçer. Panel ile farklı hız istiyorsanız bu değeri değiştirip paneli yeniden açın.

World ayarları için sahneyi yeniden başlatmak yeterlidir. C++ eklentisi veya yeni dosyalar değiştiğinde:

```bash
./aid466 stop
./aid466 build
./aid466 sim world:=hospital_world.world target_gap:=1.2
```

![Baş hizasındaki kameradan kayıt örneği](docs/images/head-camera.png)

## Video ve diğer çıktılar

Simülasyonu kayıt için `lockstep:=true` ile açın (kamera kare atlamaz):

```bash
./aid466 sim world:=hospital_world.world target_gap:=1.2 lockstep:=true
```

Kişi ikinci koridora girmeden ikinci terminalde:

```bash
./aid466 video --gap 1.2
```

Çıktılar: **`results/videos/clip_gap_1.2m.mp4`** ve kare başına mesafeyi içeren `clip_gap_1.2m_frames.csv`. **Aynı isimli dosyaların üzerine yazılır.** Video 20 saniye, 25 FPS, sessiz ve yazısızdır. Kayıt bütün mesafelerde kişinin ikinci düz koridordaki aynı konumunda (`START_Y`) başlar. Kareler simülasyon zaman damgasına göre seçildiği için video gerçek hızda oynar. `--gap` hedefi değiştirmez; gerçek mesafeyle karşılaştırılır.

Yanlış mesafe, eksik kare, duran kişi, bitmemiş dönüş veya `/cmd_vel` konusuna birden fazla düğümün yayın yapması durumunda kayıt geçersiz sayılır: komut hata koduyla biter. O ana kadar video oluştuysa dosya adına `_HATALI` eklenir. Süre ve hız koridora sığmıyorsa (1,0 m/s × 20 s gibi) kayıt başlamaz.

Fotoğraf serisi `capture_stills.py` ve araştırma değerlendirmesi `evaluate_system.py` orijinal projeden gelir. **Hastane actor/robot akışına uçtan uca uyarlanmış değillerdir.** Fotoğraf betiği kendi follower sürecini başlattığından açık kontrolcüyle doğrudan beraber kullanmayın.

## Yaşayan hastane ve karşılaştırma videoları

`tools/make_people_world.py`, ana sahneden iki "yaşayan hastane" sahnesi ve `models/hospital_life` modelini (renkleri değiştirilmiş insanlar ve tabelalar) üretir. Üretilen dosyaları elle değiştirmeyin; betiği düzenleyip çalıştırın ve `./aid466 build` ile yeniden derleyin.

- `hospital_cameras.world`: Koridorda doktor, hasta, hemşire ve ziyaretçi yürür; hiç kimse kişi ile robotun arasına girmez.
- `hospital_people.world`: Aynı hastane; ayrıca bir hemşire kişi ile robotun arasından geçer.

Yayalar, kişi belirli noktalara gelince yürümeye başlar; her koşuda aynı hareketi yaparlar. Kişi, rota üzerinde sabit yerlerde omzunun üstünden arkaya bakar (`GLANCES_*`). `--camera rear` kişinin gözünden, `--camera third` dışarıdan çeker. Her kayıt için simülasyonu `lockstep:=true` ile yeniden başlatın.

| Karşılaştırma | Simülasyon | Kayıt |
|---|---|---|
| Mesafe | `world:=hospital_cameras.world target_gap:=0.6`, `1.2` veya `2.0` | `--gap <aynı mesafe>` |
| Yol verme | `world:=hospital_people.world target_gap:=1.2 yield_style:=smooth` veya `late` | `--gap 1.2 --segment scene` |
| Takip yolu | `world:=hospital_cameras.world target_gap:=1.2 follow_mode:=path` veya `direct` | `--gap 1.2 --segment turn` |

```bash
./aid466 sim world:=hospital_people.world target_gap:=1.2 yield_style:=late lockstep:=true
./aid466 video --gap 1.2 --segment scene --camera third
```

**Takip yolu:** `path` (varsayılan) kişinin geçtiği yolu izler, `direct` kişinin o anki konumuna yönelir. Mesafe ve hız kuralları aynıdır. Test: `./aid466 verify-hospital --gap 1.2 --mode direct`

**Yol verme:** `smooth` yayanın yoluna 0,5 m kala durur ve en fazla 0,6 m/s² ile hızlanır. `late` geç ve sert durur (0,2 m, 2,5 m/s²), aniden hızlanır. `yield_enabled:=false` yol vermeyi kapatır. Yaya konumları simülasyondan hatasız alınır (`/pedestrians/odom`); yol verme kamera veya LiDAR kullanmaz. Yol verirken mesafe bilerek arttığı için `--segment scene` kaydında mesafe RMSE sınırı uygulanmaz. Yaya yoksa davranış değişmez.

## Hikâye videoları (40 s)

`hospital_story.world` üç olayı tek rotada birleştirir:

1. Bir hemşire önünde yatak iterek kişinin önünden geçer. Kişi yaklaşık 3,2 s durup yol verir, robot da arkasında durur.
2. Karşıdan bir doktor gelir. Kişi 1 m sağa geçer, robot onun izini takip eder.
3. Köşe dönülür. Son koridorda bir ziyaretçi ve serum askısıyla yürüyen bir hasta vardır.

Ankette üç mesafe gösterilir: 0,6 / 1,2 / 2,0 m. Her mesafe üç görünümle çekilir:

| Klasör (`videolar/`) | Sahne | Kamera |
|---|---|---|
| `1_surekli_arkaya_bakan/` | `hospital_story_surekli.world` | Kişinin gözü, hep arkaya bakar (önerideki tasarım) |
| `2_ara_ara_arkaya_bakan/` | `hospital_story.world` | Kişinin gözü, belli anlarda arkaya bakar (önerideki yedek plan) |
| `3_disaridan/` | `hospital_story.world` | Dışarıdan (sunum için) |
| `4_radarli/` | `hospital_lidar.world` + 1 numaralı video | LiDAR ve harita solda (sunum için) |
| `5_hastane_muze/` | Ayrı sahneler (hastane, müze) | İki örnek, etiketli: `1_bekleme_*` (kişi durunca robot nerede bekliyor, 5 s), `2_saga_sola_*` (kişi sağa sola gidince robot nerede kalıyor, 6,5 s); `_tr` ve `_en`, `*_yan_yana_*` ikisi yan yana. `neden_hastanede_calisir_muzede_calismaz_*` ikisini toplayan 33 s'lik anlatım (sunum için, ankette yok) |

`videolar/demo.mp4` hocanın istediği 71 saniyelik demo videosudur (İngilizce). Hangi kişi kamerasının ankette kullanılacağına pilotta karar verilir. Sürekli arkaya bakan görünümde yatak iten hemşire görünmez.

```bash
./aid466 sim world:=hospital_story.world target_gap:=1.2 v_max:=2.0 lockstep:=true
./aid466 video --gap 1.2 --segment story                  # kişinin gözünden
./aid466 video --gap 1.2 --segment story --camera third   # dışarıdan
# Sürekli arkaya bakan görünüm için world:=hospital_story_surekli.world
```

Robot bir çanta ve küçük bir kutu taşır (`models/hospital_marble_hd2_cargo`, yalnız görüntü; çarpışma ve ağırlık yoktur). Kişinin gözündeki kamera 90° geniştir ve 34° aşağı bakar. Kişi 0,8 m/s yürür. Robot geride kalınca yetişebilsin diye `v_max:=2.0` gerekir; kayıt kodu bunu kontrol eder. Her kayıt için simülasyonu yeniden başlatın. Yatak ve serum askısı `src/attach_plugin.cpp` ile sahiplerine bağlı hareket eder. Rota, duraklama, arkaya bakış, insanlar ve eşyalar `tools/make_people_world.py` içindeki `STORY_*`, `SHIFT_*`, `PAUSE_*` ve `CARRIED` değerlerinden gelir.

**Ölçülen mesafe (her mesafe birer kez, 40 s, dış kamera kaydının her karesi):** RMSE 0,6 / 1,2 / 2,0 m için 1,7 / 1,8 / 2,0 cm. En büyük sapma 4,8 cm; robot sürenin tamamında hedefin ±10 cm içindeydi. Bir mesafenin üç kaydı (iki kişi kamerası, bir dış kamera) karşılaştırıldı; robot yolu birbirinden en fazla 2 cm farklı olan kayıtlar kullanıldı. Bilgisayar yüklüyken bir kayıtta takip anlık bozulabildiği için bu kontrol önemlidir.

**10 tekrar (video kaydı yok, normal hız, mesafeler karışık sırayla, toplam 30 çalıştırma):** RMSE 0,6 / 1,2 / 2,0 m için 1,7 / 1,8 / 2,0 cm; çalıştırmalar arasında yalnızca 0,01 cm değişti. En büyük sapma 4,8 cm; robot her çalıştırmada sürenin tamamında hedefin ±10 cm içindeydi ve ortalama 1,2 cm geride durdu. Robot hiçbir şeye çarpmadı: yürüyen insanlara en az 0,44 m, itilen yatağa en az 1,57 m, serum askısına en az 1,77 m yaklaştı (robot gövdesinden ölçüldü). Herhangi bir anda çalıştırmalar arasındaki mesafe farkı en fazla 0,8 cm oldu. Simülasyonda insanlar her seferinde aynı yolu yürüdüğü ve konumlar gürültüsüz olduğu için bu beklenen bir sonuçtur. Yani test, robotun her seferinde aynı davrandığını gösterir; gerçek dünyadaki değişkenliği göstermez.

**Kodda kalan ek seçenekler (ankette yok):** `yield_style:=late` robotun önüne çıkana geç ve ani yol vermesini, `avoid_style:=late` (`avoid_distance`, varsayılan 1,8 m) karşıdan gelene son anda yol vermesini sağlar. Bunlar önceki, hemşirenin araya girdiği sahnede denendi; bu sahnede denenmedi.

## LiDAR, fren ve harita

`hospital_lidar.world`, hikâye sahnesinin LiDAR'lı kopyasıdır. Robotun önünde 2B LiDAR vardır (`/scan`, 10 Hz, 720 ışın, 360°, 12 m, 1 cm gürültü). Anket videoları LiDAR'sız sahnelerle çekilir.

```bash
./aid466 sim world:=hospital_lidar.world target_gap:=1.2 v_max:=2.0 lidar_brake:=true lidar_view:=true
```

- **İnsanlar:** Gazebo'da yürüyen insanların çarpışma gövdesi yoktur, bu yüzden LiDAR onları göremez. Bu sahnede her insanı görünmez bir silindir (yarıçap 0,225 m) izler. Silindir robotu itmez. İtilen yatak ve serum askısı ise gerçek nesnedir ve LiDAR'da görünür.
- **Fren (`lidar_brake`, varsayılan `false`):** Yalnız `/scan` kullanır. Robotun önündeki 0,8 m genişliğindeki şeritte engel varsa robot 0,25 m kala durmayı hedefler. 0,5 s tarama gelmezse ileri gitmez. Engelin etrafından dolaşmaz ve costmap kullanmaz.
- **Görüntü (`lidar_view`, varsayılan `false`):** Solda o anki tarama, sağda boş/dolu alan haritası görünür. Harita `/map` (`nav_msgs/OccupancyGrid`, 5 cm) olarak da yayınlanır. Robotun kendi konumu simülasyondan alınır; bu yüzden SLAM değildir. `lidar_view.py --lang en` yazıları İngilizce yapar, `--save KLASÖR` kapanırken haritayı kaydeder.
- Kişi takibi ve yol verme simülasyondaki konumlarla çalışır.

**Fren testi (her durum bir kez, önceki sahnede):** Robotun yoluna sabit bir kutu konunca, fren kapalıyken (1,2 m) robot kutuya çarptı. Fren açıkken 0,6 / 1,2 / 2,0 m takipte kutuya 25,3 / 26,4 / 26,5 cm kala durdu; en sert fren 3,5–5,2 m/s² oldu. Anket videolarında fren kullanılmaz. LiDAR sahnesi Docker'da denenmedi.

### Radarlı videolar

`videolar/4_radarli/` klasöründeki videolar 1600×720, 25 fps ve 40 saniyedir. Soldaki 320 piksellik şeritte LiDAR (üstte) ve harita (altta) vardır. Sağda sürekli arkaya bakan video kırpılmadan görünür. Radar, LiDAR'lı sahnede fren kapalıyken ayrıca kaydedilir; robotun konumu ana videodan en fazla 0,6 cm farklıdır. **Radarlı videoları katılımcılara göstermeyin:** mesafe ekranda yazar.

```bash
./aid466 headless world:=hospital_lidar.world target_gap:=1.2 v_max:=2.0 lockstep:=true
./aid466 exec ros2 run following_study lidar_view.py --lang en
./aid466 exec ros2 run following_study record_lidar.py
```

Sonra radar küçültülüp ana videonun soluna konur. Ana video yaklaşık bir kare geç başladığı için radarın ilk karesi atlanır:

```bash
ffmpeg -i ana_video.mp4 -i radar_harita.mp4 -filter_complex \
  "[0:v]pad=1600:720:320:0:black[a];[1:v]trim=start_frame=1,setpts=PTS-STARTPTS,tpad=stop_mode=clone:stop=1,crop=360:720:0:0,scale=320:640[r];[a][r]overlay=0:0" \
  -frames:v 1000 -c:v libx264 -pix_fmt yuv420p -crf 18 radarli.mp4
```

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
├── scripts/lidar_view.py                # LiDAR görüntüsü ve boş/dolu alan haritası
├── scripts/record_lidar.py              # Ayrı radar ve harita videosu
├── src/lidar_body_plugin.cpp            # LiDAR'ın insanları görmesi için görünmez gövde
├── src/attach_plugin.cpp                # Yatağı ve serum askısını insanla birlikte taşır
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
| `/person/rear_cam/image_raw` | Baş hizasındaki arka kamera, 1280×720, 25 Hz |
| `/overview_cam/image_raw` | Genel görünüş, 1 Hz |
| `/hospital/corridor/image_raw` | Sabit koridor kamerası, 1 Hz |
| `/scan` | Robotun LiDAR taraması, 10 Hz (`hospital_lidar.world`) |
| `/map`, `/lidar/view` | Boş/dolu alan haritası, LiDAR ve harita görüntüsü (`lidar_view.py`) |
| `/follower/lidar_distance`, `/follower/lidar_braking` | LiDAR'a göre öndeki boş mesafe, frenin çalışıp çalışmadığı |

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
