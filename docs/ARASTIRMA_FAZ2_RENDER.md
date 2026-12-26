# Faz 2 araştırması — render motoru değerlendirmesi

Tarama 2026-12-24'te yapıldı. **Hiçbir motor kurulmadı**, hiç kod
yazılmadı; bu belge yalnız değerlendirme ve tek bir öneridir.

## 0. Mimarî kural (tartışmaya kapalı, görevde verildi)

Render motoru `uwsim`in **kölesi** olacak, paralel bir fizik
simülasyonu DEĞİL. Durumu `uwsim` tutar (doğrulanmış olan o); motora
yalnız **poz + ortam** gider, geriye **kare** döner.

Gerekçe iki katmanlı ve ikisi de bu belgenin elemelerini belirliyor:

1. **Determinizm.** SIM_SPEC 2.3 her rastgelelik kaynağının tohumdan
   türemesini ve aynı tohumun bayt-özdeş sonuç vermesini şart koşuyor.
   Kendi saatinde koşan ikinci bir fizik motoru bunu kıramadan
   yaşayamaz.
2. **"Hangisi haklı" problemi.** İkinci bir fizik simülasyonu **fizik
   doğrulaması vermez**: iki uygulamanın anlaşması gerçeği değil, aynı
   varsayımı paylaştıklarını gösterir.

Buna, ana oturumun eklediği **ağırlıklı** ölçüt bindi:

3. **ArduSub SITL'e bağlanabilirlik.** `docs/HANDOVER.md` §6 madde 8:
   donanım-yazılım etkileşimi modellenmiyor (saat kayması, veri yolu
   doygunluğu, yazılım çökmesi). M13 köprü **arayüzünü** kapattı
   (`uwsim/io/bridge.py`: ROS 2 topic adları + ArduSub MAVLink
   eşlemesi) ama HIL yapmıyor. Faz 2'den sonraki iş **ArduSub SITL +
   ekibin gerçek görev kodu + uwsim fiziği + render** zincirini uçtan
   uca koşturmak. Dört alt soru:

   - (a) Belgelenmiş ArduSub/ArduPilot SITL entegrasyonu var mı?
   - (b) MAVLink akışını taşıyabiliyor mu
     (`VISION_POSITION_ESTIMATE`, `VISION_SPEED_ESTIMATE`, `GPS_INPUT`,
     `HIL_*`); yoksa köprü ne kadar iş?
   - (c) **Dış saate köle olabiliyor mu ve kendi fiziğini kapatıp
     yalnız görüntüleyici olarak koşabiliyor mu?**
   - (d) Headless koşuyor mu; CI'da ve Jetson'da koşar mı?

   (c) elemelidir: kendi fiziğini kapatamayan motor, ne kadar güzel
   render ederse etsin, mimarî kuralı ihlal eder ve önerilmez.

## 1. Üç kullanım amacımız

| # | Amaç | Ne gerektirir |
|---|------|---------------|
| i | **Kamera açısı / fener yerleşimini gözle görmek** | Parametrik kamera (FOV, eğim), parametrik ışık (konum, açı, hüzme), su altı sönümü. Fizik gerekmez. |
| ii | **Tespit ağına eğitim verisi üretmek** | Toplu, **deterministik**, etiketli kare üretimi (sınırlayıcı kutu dahil), alan randomizasyonu, headless. |
| iii | **Jetson'da koşacak gerçek tespit kodunu görev döngüsü içinde sınamak** | Gerçek zamanlı kare akışı + geri kontrol/poz kanalı, dış saate kölelik, ArduSub SITL ile yan yana koşabilme. |

Dikkat: üçü de **fizik istemiyor**. Üçü de piksel istiyor. Bu, aday
listesinin yarısının neden fazla ağır olduğunu baştan söylüyor.

---

## 2. Karşılaştırma tablosu

Sütunlar: L = lisans · K = kurulum · B = uwsim'e bağlanma ·
O = su altı optiği · E = eğitim verisi · T = topluluk/güncellik ·
**S = ArduSub SITL (ağırlıklı)** · i/ii/iii = üç amaç.

| Aday | L | K (Win + Jetson) | B | O | E | T | **S (a/b/c/d)** | i | ii | iii |
|------|---|------------------|---|---|---|---|---|---|----|-----|
| **Stonefish** | GPL-3.0 | Zor: C++/CMake, OpenGL 4.3+, Linux odaklı; Windows'ta resmî yol yok. Jetson'da OpenGL 4.3 yok (GLES) → **çalışmaz** | `stonefish_ros2` 1.6 var; uwsim'de ROS 2 bağımlılığı yok, köprü yazılır | **Yerleşik**: ışık emilimi, saçılma, deniz karı | İyi (kamera + sonar) | Aktif; 2025 ICRA bildirisi | (a) **Yok** — literatür "Stonefish ArduPilot'u yerel olarak desteklemiyor" diyor (b) köprü sıfırdan (c) **kendi fiziği var ve kapatılamıyor**; motor fizik kütüphanesinin kendisi (d) console kipi var ama **"görüş sensörü, ışık ve dalga simüle edemiyor"** → headless'ta kamera YOK | ✓ | ✓ | ✗ |
| **HoloOcean** | Unreal EULA (PyPI'dan kaldırıldı; GitHub + EULA kabulü) | Zor: UE 5.3, ~100 GB; **Jetson'da koşmaz** | Python API var; uwsim'le aynı süreçte konuşulabilir | Yerleşik (UE su + 29 parametreli RGB kamera, 2.0 önizlemesi) | Çok iyi (semantik etiket, 2.0'da geliştiriliyor) | Aktif ama 2.0 hâlâ "geliştirilmekte" (Ekim 2025 önizleme) | (a) **Yok** (b) köprü sıfırdan (c) UE'nin kendi fiziği; `tick()` ile dışarıdan adımlanıyor — kısmen köle olabilir ama fizik kapatılması belgelenmemiş (d) UE headless ağır; **Jetson yok** | ✓ | ✓ | ✗ |
| **Gazebo / DAVE** | Apache-2.0 | Orta: ROS 2 Jazzy + Gazebo Harmonic, Ubuntu 24.04. Windows'ta pratikte WSL. Jetson'da ağır | ROS 2 yerleşik; `uwsim/io/bridge.py` eşlemesi hazır | Eklentilerle (optik + sonar), hazır değil | Orta | DAVE 4.0.0; ROS 2 göçü 2024-2025 GSoC'la sürüyor | (a) **EN GÜÇLÜ**: `ardupilot_gazebo` resmî eklenti, Harmonic destekli, **gerçek lockstep**; `ardupilot_gz` ROS 2 köprüsü; Angler/tethered-multi-robot bildirileri ArduSub SITL + Gazebo'yu birlikte koşuyor (b) UDP 9002/9003 JSON + MAVLink; hazır (c) **kendi fiziği var**; kapatılabilir (`kinematic`/statik model) ama o zaman Gazebo yalnız sahne grafiğine düşer ve bu kullanım desteklenen yol değil (d) headless ✓, CI ✓, Jetson ağır | ✓ | ~ | ✓ |
| **Unity (UWSim/URSim türevleri)** | Tescilli; gelir eşiğine kadar ücretsiz | Orta (Win kolay); **Jetson'da editör yok, Linux build mümkün** | ROS-TCP-Connector var | **Yok** — kendin yazarsın | Çok iyi (Perception paketi) | Dağınık; türevler bakımsız | (a) Yok (b) köprü sıfırdan (c) PhysX kapatılabilir, dış saate kölelik elle kurulur (d) `-batchmode -nographics` **render'ı da kapatır**; offscreen için ayrı iş | ✓ | ✓ | ~ |
| **raylib — ekibin kendi projesi** | **zlib/libpng** (raylib 5.5, FetchContent) | **Kolay**: `cmake -B build` yeter, vcpkg yok. Jetson: raylib GLES2/EGL/DRM destekli | Yok — **yazılacak** (hâlihazırda TCP var) | Ekip **yazdı**: `shaders/water.fs` → `col *= exp(-uAtten*dist)` (RGB başına Beer-Lambert) + sis + kostik + UV titreşim + lens distorsiyonu; `CameraProfile.h` suda kırılmayla FOV daralması | **Kanıtlanmış**: `dataset` kipi + `gen_dataset.ps1` tohum başına N kare, eğitim/değerlendirme ayrı tohumlar; `python/train_cnn.py` zinciri çalışıyor | Ekip = topluluk; raylib 5.5 aktif | (a) Yok — **ve gerek yok** (b) **motor MAVLink görmez**: ArduSub SITL ile uwsim konuşur, render poz tüketir (c) **Kendi fiziği YOK** — ekibin yazdığı bir çizim döngüsü; dış saate kölelik varsayılan hal (d) `RenderTexture2D` (FBO) ile offscreen; `dataset` kipi zaten pencereyi kullanmadan kare yazıyor | ✓ | ✓ | ✓ |
| **Blender** | GPL-3.0 (çıktılar serbest) | Kolay (`blender -b --python`) | Yok (çevrimdışı) | Yazılacak (Cycles hacimsel saçılma var) | **En iyi görsel kalite**; ~1-3 s/kare, 10 örnekle paralel | Çok güçlü | (a)-(d) **ilgisiz**: gerçek zamanlı değil | ✗ | ✓ | ✗ |

### Tablonun okunuşu

**(c) ölçütü üç adayı eliyor.** Stonefish bir **fizik kütüphanesidir**;
fiziğini kapatmak onu yok etmek demek. HoloOcean Unreal'ın fiziğini
taşıyor ve kapatma yolu belgelenmemiş. Gazebo'nun fiziği kapatılabilir
ama o zaman geriye desteklenmeyen bir sahne grafiği kalır — ve
Gazebo'nun asıl değeri (`ardupilot_gazebo` lockstep) tam da fiziğinden
geliyor, yani fiziği kapatınca o değer de gidiyor.

**(d) ölçütü Stonefish'i ikinci kez eliyor** ve bu en sert bulgu:
Stonefish'in headless (console) kipi **görüş sensörü, ışık ve dalga
simüle edemiyor**. Yani bizim üç amacımızın hepsinin ihtiyaç duyduğu
tek şeyi — pikseli — headless kipte vermiyor. CI'da tespit ağını
sınamak imkânsız hale geliyor.

**(a) ölçütünde Gazebo açık ara önde** ve bu belgenin tek gerçek
gerilimi burada: ArduSub SITL entegrasyonu en iyi olan aday, mimarî
kuralı en açık ihlal eden aday. Çözüm ikisini **ayırmak**: ArduSub
SITL bağlantısı `uwsim/io/bridge.py`in işidir, render motorunun işi
değil. Bu ayrım yapıldığında (a) ölçütü render motoru için anlamını
yitirir ve yerini (b)+(c)+(d)'ye bırakır.

---

## 3. Öneri

> **Ekibin kendi `raylib_line_detection_sim` projesini uwsim'in render
> kölesine dönüştürün.** Yeni motor kurmayın.

### Neden (tek paragraf)

Çünkü dört ölçütün üçünü bugün karşılayan tek aday o: kendi fiziği hiç
olmadığı için dış saate kölelik bir uyarlama değil **varsayılan hali**
(ölçüt c), offscreen kare üretimi `RenderTexture2D` ve `dataset` kipiyle
zaten çalışıyor (ölçüt d), ve ArduSub SITL'i hiç görmediği için MAVLink
köprüsünün `uwsim/io/bridge.py`de kalmasına izin veriyor — yani (a)'nın
eksikliği bir kusur değil, mimarî kuralın ta kendisi (ölçüt b). Üstüne,
ihtiyacımız olan su altı optiği **zaten yazılmış** ve tam da 2a'nın
ürettiği biçimde: `shaders/water.fs` kanal başına `exp(-uAtten·dist)`
uyguluyor, yani `uAtten` doğrudan `uwsim.perception.optics`in `c`
katsayısıdır ve `CameraProfile.h` suda kırılmayla FOV daralmasını
hesaplıyor; `tilt` argümanı kamera açısı A/B'si için komut satırında
hazır duruyor. Alternatifler bu üç amaca ya pikseli headless veremedikleri
için (Stonefish), ya Jetson'da koşamadıkları için (HoloOcean, Unity
editörü), ya da fiziklerini kapatınca değerlerini yitirdikleri için
(Gazebo) uymuyor — ve hiçbiri ekibin **zaten koşturduğu, tohumla
yeniden üretilebilir, eğitim verisi üretip CNN eğitmiş** bir hattın
yerini tutmuyor.

### Önerinin kabul ettiği kayıplar

Dürüst olmak gerekirse bu seçim şunları **kaybediyor** ve hiçbiri
küçük değil:

1. **Sonar yok.** Stonefish ve HoloOcean'da hazır. 2027 şartnamesi
   sonar istemiyor, ama bir gün isterse bu seçim geri alınır.
2. **Fiziksel tabanlı render yok.** Kostik ve saçılma "ikna edici",
   radyometrik olarak doğru değil. Sim-to-real boşluğu **ölçülmedi**
   (ekibin kendi deposu bunu zaten yazıyor).
3. **Bakım ekibin üstünde.** Stonefish'in arkasında bir akademik grup
   var, bunun arkasında biz varız.
4. **Sahne elle yazılacak.** 4 m'lik kare, şamandıralar, deniz dibi ve
   tespit objesi modellenecek — ama obje **duyurulmadığı** için zaten
   parametrik olmak zorunda, hazır varlık kütüphanesi de işe yaramazdı.

### Yedek plan

Eğitim verisinin **görsel kalitesi** sim-to-real'de yetmezse ikinci
hat **Blender**'dır (yalnız çevrimdışı veri üretimi için; gerçek zamanlı
yolda hiç yer almaz). Bu iki aday birbirini dışlamıyor: raylib görev
döngüsünü, Blender veri setini besler.

Sonar bir gün gerekirse yol **Gazebo + DAVE**'dir, çünkü (a) ölçütünü
zaten karşılıyor; o zaman karar "Gazebo'yu uwsim'in yanına değil,
**yerine** koymak" tartışması olur ve bu belgenin kapsamı dışındadır.

---

## 4. Kurulumun ne kadar iş olduğu (tahmin)

Mevcut depodan hareketle. Adam-gün, bir kişi, ekibin raylib deneyimiyle.

| İş | Tahmin | Neden bu kadar |
|----|--------|----------------|
| **Protokol tersine çevirme**: `Net.h` bugün `kare -> istemci`, `8×PWM -> sim` taşıyor. Köle kipte `poz+ortam -> render`, `kare -> uwsim` gerekiyor | **1 gün** | Başlık yapısı ve soket kodu duruyor; yalnız yön ve yük değişiyor. Protokol zaten little-endian ve sabit boyutlu. |
| **Saha sahnesi**: 4 m×4 m kare, köşe şamandıraları, deniz dibi, parametrik tespit objesi (şekil/boyut/renk **argüman**) | **1,5 gün** | `InfiniteRibbon` yerine düz zemin + kutu daha basit; `Obstacles` (kaya, yosun) yeniden kullanılır. |
| **Optik parametre bağlama**: `uwsim.perception.optics`in `c`, `kd_ratio`, fener konumu/lümeni → `water.fs` uniformları | **0,5 gün** | `uAtten`, `uFogDensity` zaten uniform; eşleme bir dönüşüm işlevi. |
| **Fener nesnesi**: konum + açı + hüzme + geri saçılma perdesi (shader'a ek terim) | **1,5 gün** | Geri saçılma `water.fs`te yok; eklenmesi gereken tek **yeni** optik etki. 2a'nın `separation_gain_max`ı doğrulanacak yer burası. |
| **uwsim tarafı**: yeni `uwsim/io/render.py` kanal eşlemesi (poz, ortam, kamera/fener yerleşimi) + `source: sim` etiketi | **1 gün** | `bridge.py` kalıbı aynen izlenir; ROS/MAVLink gibi bu da yalnız **ad eşlemesi** olur, paket bağımlılığı getirmez. |
| **Etiketli veri seti kipi**: mevcut `dataset` kipine sınırlayıcı kutu çıktısı (YOLO biçimi) | **1 gün** | `dataset` kipi var, obje pozu bilinen; izdüşüm + kutu yazımı. |
| **Belirleyicilik sınaması**: aynı tohum → bayt-özdeş kare (SIM_SPEC 2.3) | **0,5 gün** | Depo zaten "aynı tohum → byte-özdeş sonuç" iddiasını taşıyor; test yazılır. |
| **Jetson'da koşturma** (EGL/DRM, GLES2 backend) | **1,5 gün** | raylib destekliyor ama shader'lar GLSL 330 → GLSL ES 100/300 çevrimi gerekebilir. **En belirsiz kalem.** |
| **Toplam** | **~9,5 adam-günü** | |

Kıyas: Stonefish'i Windows'ta kurmak tek başına belgelenmiş bir yol
değil; HoloOcean ~100 GB Unreal kurulumu ve Jetson'da hiç koşmuyor.
Yani "sıfırdan kurulum" alternatiflerinin **ilk gününden** önce bu
liste bitmiş olur.

---

## 5. Kaynaklar

- [ArduPilot/ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo) — resmî SITL eklentisi; Harmonic, gerçek lockstep, ROS bağımsız
- [ArduPilot/ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz) — ROS 2 köprüsü (Humble hedefli)
- [ROS 2 with Gazebo — ArduPilot dev docs](https://ardupilot.org/dev/docs/ros2-gazebo.html)
- [patrykcieslak/stonefish](https://github.com/patrykcieslak/stonefish) — GPL-3.0; console kipinde görüş sensörü/ışık/dalga yok
- [Stonefish ROS2 1.6 docs](https://stonefish-ros2.readthedocs.io/)
- [Stonefish: Supporting ML Research in Marine Robotics (arXiv 2502.11887)](https://arxiv.org/html/2502.11887v1)
- [Tethered Multi-Robot Systems in Marine Environments (arXiv 2508.02264)](https://arxiv.org/html/2508.02264v1) — "Stonefish ArduPilot'u yerel olarak desteklemiyor"; ArduSub SITL + Gazebo + MAVLink→ROS 2 köprüsü
- [Underwater Multi-Robot Simulation and Motion Planning in Angler (arXiv 2506.06612)](https://arxiv.org/pdf/2506.06612)
- [A Preview of HoloOcean 2.0 (arXiv 2510.06160)](https://arxiv.org/html/2510.06160v1)
- [holoocean · PyPI](https://pypi.org/project/holoocean/) — 0.5.8 (Nisan 2024), Unreal EULA nedeniyle PyPI'dan kaldırıldı
- [Project DAVE 4.0.0 duyurusu](https://discourse.openrobotics.org/t/announcing-release-4-0-0-of-project-dave-underwater-robotics-simulation/21682)
- [Underwater Robotic Simulators Review (arXiv 2504.06245)](https://arxiv.org/pdf/2504.06245)
- [raysan5/raylib](https://github.com/raysan5/raylib) — zlib/libpng lisansı, 5.5
- [Domain Randomization for Object Detection using Synthetic Data (arXiv 2506.07539)](https://arxiv.org/html/2506.07539v1) — Blender/bpy + YOLO etiket, 1-3 s/kare
- Ekibin kendi deposu: `C:\Users\yasin\OneDrive\Desktop\AUV_2026\raylib_line_detection_sim` (`shaders/water.fs`, `src/CameraProfile.h`, `src/Net.h`, `gen_dataset.ps1`)
