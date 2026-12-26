# Faz 1 Araştırma — DVL'siz Su Altı Navigasyonu

**Tarih:** 2026-12-24 · **Kapsam:** literatür + ürün taraması, salt belgeleme (kod/konfig değiştirilmedi)
**Bağlam:** TEKNOFEST 2027 İnsansız Su Altı, İleri Kategori. Ölçülen durum: DVL'siz tam görev
koşusu 600 s'de ~10 km sürüklenip **sıfır** puan veriyor. 100 görev puanının tamamı araca
kareyi buldurmaya bağlı. DVL satın alınmayacak kararı var (`dvl-satin-alinmayacak`).

> **Fiyat uyarısı.** Bütün fiyatlar üreticinin kendi sayfasından, 2026-12-24 tarihinde
> okundu ve o tarihe aittir. TL karşılıkları **1 USD ≈ 48,9 TL** varsayımıyla hesaplandı;
> bu kur birkaç kaynakta tarihsiz görüldüğü için **doğrulanmadı** (exchange-rates.org
> 2026-10-02'de 49,128 ve önceki 30 günde ~48,7 ortalama veriyor). Sipariş öncesi kuru ve
> fiyatı yeniden teyit et.

---

## 1. Yönetici özeti

**Önerilen yol: yüzeyde GPS taşıyan şamandıra + Water Linked Underwater GPS G2 (SBL) +
Cerulean Tracker 650 DVL.** Gerekçe üç cümlede:

1. **Sürüklenme bir hız sorunu değil, bir mutlak-konum sorunudur.** Ölü hesabın hatası yol
   uzunluğuyla büyür; en iyi ucuz DVL bile (Tracker 650, <1 m/dk uzun dönem sürüklenme;
   DVL-75, kat edilen yolun %5'i CEP) 600 s'lik ~300 m'lik bir görevde 4 m'lik varış
   yarıçapını aşmaya adaydır. Şartname Madde 7.3.1 GPS'in **şamandıra üzerinde** olmasına
   açıkça izin veriyor ve kablo zaten zorunlu (Madde 7.2.2) — yani sürüklenmeyi **sıfırlayan**
   bir ölçüm hattı bedavaya veriliyor, kullanılmaması israf.
2. **Kamera tabanlı hız yardımı liman suyunda güvenilmez.** İki bağımsız hakemli çalışma,
   düşük dokulu su altı ortamında ORB-SLAM3 ve SVIn2'nin **hiç çalışmadığını** (ilklendirmeyi
   geçemiyor / yörünge patlıyor) ölçmüş; liman/koy suyunda tipik görüş 0,5–1 m, bizim
   varsaydığımız 4 m değil. Yani `max_altitude = 4 m` iyimser, gerçekçi değer 1–2 m.
3. **DVL'nin alınamaz olduğu varsayımı artık yanlış.** Cerulean **Tracker 650 = 2.990 USD**
   (≈146.000 TL), 550 g havada / 135 g suda, 2,5 W ortalama, ArduSub/BlueOS ile
   konum-tut desteği belgeli. Bu, Water Linked A50'nin (≈7.900–8.700 USD) üçte biri ve
   "DVL alınamaz" kararının dayanağı olan fiyat aralığının altında.

**Maliyet:** asgari yol (şamandıra + UGPS G2 Standard Kit + Locator-A1) ≈ 11.100 USD
(≈543.000 TL). Önerilen tam yol (UGPS G2 + Tracker 650) ≈ 14.100 USD (≈690.000 TL).
Yalnız DVL yolu (Tracker 650 + kendi yaptığımız şamandıra) ≈ 3.200 USD (≈157.000 TL) —
**en iyi puan/TL oranı budur** ve bütçe 11.000 USD'yi kaldırmıyorsa seçilmesi gereken yol.

**Üç cümlede neden bu sıralama:** mutlak konum olmadan hiçbir hız sensörü 4 m'yi tutturmaz;
mutlak konum en ucuz haliyle (kendi şamandıramız + kablo geometrisi) ±1–2,5 m verir ve
zamanla büyümez; DVL bu iki düzeltme arasındaki 60–120 s'lik boşluğu kapatan tek ucuz
bileşendir.

---

## 2. Aday çözümler tablosu

Varsayımlar: görev 600 s, ortalama hız ~0,5 m/s → kat edilen yol ~300 m; dip 10 m,
seyir derinliği 5 m (yani irtifa ~5 m); liman suyu görüş 0,5–2 m; varış yarıçapı 4 m.

| # | Aday | Beklenen hız hatası | Beklenen 600 s sürüklenmesi | Maliyet (2026-12-24) | Ağırlık | Güç | Risk | Eldeki donanımla? |
|---|------|--------------------|------------------------------|----------------------|---------|-----|------|-------------------|
| A | Salt ataletsel ölü hesap | — (hız gözlenmiyor) | **~10 km (ölçüldü)** → 0 puan | 0 | 0 | 0 | Kesin başarısızlık | Evet |
| B | Stereo VO (ZED 2i, aşağı bakan) | 0,02–0,05 m/s (kilitliyken) | **3–6 m kilitliyse; sınırsız kilit kopunca** | ~0 (eldeki kamera) + muhafaza 300–600 USD | ~0,2 kg + muhafaza | 8–15 W (Orin) | **Çok yüksek**: ORB-SLAM3/SVIn2 düşük dokulu suda ölçülmüş biçimde başarısız | Evet, ama kubbe pencere + su altı kalibrasyon şart |
| C | Optik akış + Ping irtifası | σ ≈ 0,01·h (m/s), h = irtifa; +%0,5 ölçek (Ping çözünürlüğü) | 2–8 m kilitliyse; 1,5–2 m'nin üstünde kilit yok | ~0 (eldeki donanım) | 0 | ~5 W | Yüksek: görüş penceresi 0,5–2 m, görev profili buna sıkışır | Evet |
| D | Şamandıra GPS + kablo geometrisi | — (konum ölçümü) | **1–2,5 m, zamanla büyümez** (kablo boyunun %2–5'i) | 150–400 USD (şamandıra + RTK anteni zaten var) | 1–3 kg (yüzeyde) | ~2 W | Orta: kablo açısı ölçülmüyorsa hata üst sınırı kablo boyu | Evet (F9P + Bar30 + kablo) |
| E | Şamandıradan akustik menzil (UGPS G2 SBL) | — | **~0,9 m @50 m eğik menzil** (%0,2 menzil + 1° açı), büyümez | **10.520 USD** kit / 5.030 USD topside + **580 USD** Locator-A1 | topside 4–6 kg yüzeyde; locator 30 g | ~10 W topside | Orta: "Satışta değil" işaretli; çok yollu yansıma liman için üretici tarafından "dayanıklı" deniyor | Hayır, satın alınmalı |
| F1 | Düşük maliyetli DVL — **Cerulean Tracker 650** | üretici σ vermiyor; konum-tut <1 m kısa dönem CEP | **<1 m/dk → 600 s'de ≤10 m** (435 m'lik testte GPS ile "tam uyum") | **2.990 USD** (+35 USD braket) | 550 g / 135 g | 2,5 W ort, 5 W tepe | Düşük–orta: eğim zarfı yalnız **0–10°** dikeyden | Hayır, satın alınmalı |
| F2 | Düşük maliyetli DVL — Cerulean DVL-75 | — | **kat edilen yolun %5'i CEP → ~15 m** | ~1.999–3.197 EUR (dağıtıcı, eski liste); Cerulean 2026 broşüründe **yok** | 730 g (hepsi bir arada) | 8 W ort, 1,2 A tepe | Orta: ürün güncelliği şüpheli (doküman "4 yıl önce güncellendi") | Hayır |
| F3 | Düşük maliyetli DVL — Water Linked A50 | uzun dönem **±%1,01** (ihracat kontrolü için kasten); çözünürlük 0,1 mm/s | ~3 m (yalnız hız hatası), gerçekte başlık hatası baskın | 6.900–8.710 USD (üretici), 7.940–8.354 USD (bayi) | 170 g / 105 g | 4 W ort, 35 W tepe | Düşük: ArduSub'un **tek** desteklenen DVL'si | Hayır |
| F4 | Nortek Nucleus1000 | ±%0,3 (ihracat kontrollü) / ±%1,01 (lisanssız) | ~1–3 m | fiyat yayınlanmıyor | 535 g / 295 g | 4 W | Orta: 2 Hz ping, AHRS dahil | Hayır |
| F5 | Teledyne Wayfinder | ±%1,15 uzun dönem | ~3,5 m | fiyat yayınlanmıyor | 0,85 kg / 0,51 kg | yayınlanmıyor | Yüksek: min irtifa 0,5 m, maks 60 m, 200 m derinlik | Hayır |

**Tablodan çıkan tek cümle:** A ölü; B ve C bedava ama liman suyunda ölçülmüş biçimde
kırılgan; D en ucuz gerçek çözüm; E en kesin ama en pahalı; F1 fiyat/performansın tepesi.

### 2.1 Tabloda görünmeyen, hepsini ezen hata kalemi: **başlık (heading)**

Ölü hesapta yanal hata ≈ *yol × sin(başlık hatası)*:

| Başlık hatası | 300 m sonunda yanal hata |
|---------------|--------------------------|
| 0,5° | 2,6 m |
| 1° | 5,2 m |
| 2° | 10,5 m |
| 3° | 15,7 m |
| 5° | 26,2 m |

Yani **±%0,1 doğruluklu bir DVL bile 1°'lik başlık yanlılığıyla 4 m'lik varış yarıçapını
kaçırır.** 8 iticili, Li-ion bataryalı 14 kg'lık bir araçta manyetometrenin sert-demir
(hard-iron) ve yumuşak-demir hatası 2–5° mertebesindedir. Bu, araştırmanın en önemli
sonucudur: **para hıza değil, başlığa harcanmalı.** Repo'da T46 hard-iron kestirimi
zaten var (commit 42f98c2); doğrulanması gereken, itici akımına bağlı **dinamik** sapmadır.

---

## 3. Eksen eksen bulgular

### Eksen 1 — DVL'siz AUV navigasyonu, niceliksel

**1.1 Düşük dokulu su altında görsel SLAM ölçülmüş biçimde başarısız.**
TURTLMap (arXiv 2408.01569v2): BlueROV2 + ZED mini + Water Linked A50 + Bar30 +
MicroStrain 3DM-GX5-25, Iowa Üniversitesi çekme havuzu (17 m × 10 m), dipten ~1,75 m
irtifa, Log 1 = 352 s, Log 2 = 280 s (0,1 m yükseklik / 1 Hz dalga).
Tablo II (ATE, konum m / dönüş °):

| Yöntem | Log 1 konum | Log 1 dönüş | Log 2 konum | Log 2 dönüş |
|--------|-------------|-------------|-------------|-------------|
| DVL Odom. (DVL+IMU+barometre ölü hesap) | **1,84 m** | 7,52° | **0,99 m** | 6,52° |
| UKF | 0,48 m | 11,86° | 0,36 m | 15,8° |
| TURTLMap (faktör grafı) | 0,18 m | 3,72° | 0,26 m | 4,22° |
| **ORB-SLAM3** | **BAŞARISIZ** — stereo ve stereo-ataletsel modda ilklendirmeyi geçemiyor; CLAHE ön işleme ve parametre ayarına rağmen yörünge hızla ıraksıyor, harita sıfırlanıyor | | | |
| **SVIn2** | **BAŞARISIZ** — "hızla patlayan yörünge" | | | |

Yazarların kendi cümlesi: *"SOTA görsel SLAM sistemleri düşük dokulu su altı ortamlarında
navigasyon için güvenilir değildir."* Harita hatası: DVL ölü hesap girdisiyle 1,733 m /
0,806 m; TURTLMap girdisiyle 0,019 m / 0,040 m.
→ **Çıkan sayı:** 352 s'de DVL+IMU+barometre ölü hesabı 1,84 m. Bizim 600 s / 300 m
senaryomuza ölçeklenince ~3–6 m. Aynı koşulda salt görsel çözüm **sıfır**.

**1.2 Aktif akustik eklenince hata 10 kat düşüyor.**
AQUA-SLAM (Imperial College, arXiv 2503.11420): BlueROV2 + Water Linked A50 (5 Hz) +
MicroStrain 3DM-GX5-AHRS (330 Hz) + özel stereo kamera (20 Hz), 9 m × 12 m dalga havuzu.
Odometri öteleme RMSE (m), 10 koşu ortalaması:

| Dizi | AQUA-SLAM | SVIn2 | ORB-SLAM3 | VINS | Basalt |
|------|-----------|-------|-----------|------|--------|
| Structure Easy | 0,07 | 0,09 | 0,28 | 0,13 | 0,12 |
| Structure Medium | 0,18 | 2,94 | 3,30 | **ıraksadı** | 3,66 |
| Structure Hard | 0,50 | 3,26 | 2,73 | **ıraksadı** | 4,48 |
| HalfTank Easy | 0,28 | 6,01 | 2,69 | 29,83 | 3,12 |
| HalfTank Hard | 0,36 | **77,60** | 1,10 | **ıraksadı** | 5,14 |
| WholeTank Medium | 0,52 | 0,72 | 1,18 | 13,08 | 2,18 |

Kalibrasyon ablasyonu (Tablo V, öteleme hatası m): hepsi kalibreli 0,039–0,308;
dış parametreler kalibresiz 0,167–1,421; DVL hizalaması kalibresiz 0,300–2,187.
→ **Çıkan sayı:** DVL hizalama kalibrasyonunu atlamak hatayı **3–30 kat** büyütüyor.
Bu, bizim `position` ve montaj açısı alanlarımızın "YER TUTUCU" kalmasının bedelidir.

**1.3 Ucuz, salt pasif platformun gerçek tavanı.**
Schwidder, Widhalm, Sattar (Minnesota, arXiv 2609.21015, 17 Eyl 2026): sub-10.000 USD AUV,
ZED Mini (63 mm taban, 15 m derinlik kestirimi), MicroStrain 3DM-CV7, MS5837, Jetson Orin
NX 16 GB. ZED SDK GEN 1 (yoğun) odometri + RTAB-Map + robot_localization EKF.
Tablo II, nokta-yüzey RMSE: koridor yavaş dönüş **0,56 m**, koridor hızlı dönüş **0,71 m**,
havuz çevrim kapanışlı **1,04 m**, çevrim kapanışsız **1,14 m**. Derinlik haritası tek
başına Orin NX'in kaynaklarının **%77**'sini yiyor. Yazarlar: görsel odometri *"sudaki
ortamda karadakine göre belirgin biçimde daha yüksek sürüklenme yaşadı"*; havuzda *"zeminde
sürekli kayan dinamik ışık kırılmaları"* parlaklık sabitliği varsayımını bozuyor.
→ **Çıkan sayı:** havuz/koridor oranı ~1,5–2,0× (0,56–0,71 m → 1,04–1,14 m). Kontrollü bir
karşılaştırma değil ama su altı cezasının mertebesini veriyor. GEN 1'in GEN 3'ü "bütün
deneylerimizde geçtiği" de not edilmiş.

**1.4 Bulanık suda monoküler VO'nun sürüklenmesi.**
Ferrera, Moras, Trouvé-Peloux, Creuze, *Sensors* 2019 (arXiv 1806.05842): UW-VO, KLT optik
akış + pencereli demet düzeltme. Benzetim, öteleme sürüklenmesi (%, 5 koşu ortalaması):

| Bulanıklık | ORB-SLAM | V.O. ORB-SLAM | UW-VO |
|-----------|----------|----------------|-------|
| Yok | %0,18 | %0,97 | %0,78 |
| Düşük | %0,18 | %0,93 | %0,81 |
| Orta | %0,17* | %1,21* | %0,85 |
| Yüksek | **başarısız** | **başarısız** | %0,89 |

(*) "algoritmanın çok sık başarısızlığı". Gerçek dizilerde mutlak öteleme hatası RMSE
%1,04–2,08; LSD-SLAM beş dizinin beşinde de başarısız. Çalışma süresi kare başına 25 ms
(250 öznitelik), yeni anahtar kare gerekince 35 ms, Intel i5-5200 üzerinde 30 Hz'e kadar
gerçek zamanlı. Veri: ROV üzerinde 640×480 gri, 16 Hz, Korsika, 500 m derinlik.
Bulanıklık **NTU ile ölçülmemiş**, "iki çekim arasına kontrollü miktarda süt eklenerek"
üretilmiş. Öznitelik takibi: KLT ilk 15 karede **%80'den fazla**, ilk-son kare arasında
**~%60**; diğer yöntemler **ancak %20**, Harris+betimleyici **~%35**.
→ **Çıkan sayı:** iyi şartlarda su altı monoküler VO %0,8–2,1 sürüklenme. 300 m'de 2,4–6,3 m.
Bulanıklık arttıkça ORB tabanlı yöntemler tamamen düşüyor, akış tabanlı olan ayakta kalıyor.
**Tasarım sonucu: özniteliğe değil, akışa yaslan.**

**1.5 Kurumsal referans: IFREMER yerleşik AUV (OCEANS 2025 Brest).**
Blandin ve ark., `archimer.ifremer.fr/doc/00971/108319/`: aşağı bakan stereo kamera
**birincil** navigasyon sensörü, IMU + DVL + basınç + USBL ile EKF'te birleştiriliyor; EKF
**IMU yanlılıklarını kestiriyor** ve stereo VO *"kısa süreli bozulmuş görsel koşullarda"*
navigasyonu ayakta tutuyor. Uçuş irtifası aralığı [1–1000] m, maks yer hızı 1 knot.
Niceliksel navigasyon hatası **verilmemiş** (kavram/ön tasarım makalesi). İlginç olan
yerleştirme kararı: USBL'de **ters yapılandırma** (alıcı-verici araçta, sabit transponder
istasyonda) ve sığ suda çok yolluyu azaltmak için **transponder direğe kaldırılmış**.
Optik yanaşmada 10 m derinlikte 220 deneme, **%97 başarı**; altıgen çok-etiketli AprilTag
dizilişi, mat yüzey için çift renkli PLA FDM baskı.
→ **Çıkan sayı (bizim için kullanışlı olan):** sığ suda akustik açısal çözünürlüğün düşmanı
çok yollu yansımadır ve çaresi alıcıyı yansıtıcı yüzeyden **uzaklaştırmaktır** — bizim
durumumuzda şamandıra anteninin en az 1 m derine indirilmesi (Water Linked'in de şartı).

### Eksen 2 — Su altında stereo kalibrasyon ve kırılma

**2.1 Düz pencerede perspektif (pinhole) modelin bedeli — asıl sayı.**
Jordt-Sedlazeck & Koch, *Refractive Calibration of Underwater Cameras* (ECCV; GEOMAR
kopyası `finalEccv.pdf`). Sentetik stereo rig, dama tahtası karesi 100 mm, 10×8 kare,
800×600 piksel, f = 800 piksel, kamera-hedef mesafesi **1500–4000 mm**:

* Kırılma modeliyle ortalama kamera öteleme hatası: **(0,25, 0,45, 0,48) mm**
* Perspektif kalibrasyonla: **(8,08, 10,96, 22,46) mm**
* Kalibre edilmiş rig'le üçgenleme: kırılma modeli mesafeyi **hatasız** hesaplıyor;
  perspektif modelle **300 mm'ye varan hata** (4000 mm'ye kadar olan düzlemde)
* Ve kilit cümle: su altı görüntüleriyle perspektif kalibrasyon yapılırsa *"odak uzaklığı ve
  radyal bozulma kırılma etkisini yaklaşıklar; bu yüzden farklı radyal bozulma parametreleri
  elde ederiz ve **gerçek odak uzaklığı suyun kırılma indisiyle çarpılır**"*

→ **Çıkan üç kademeli ölçek hatası (doğrudan `scale_error`'a yazılır):**

| Kalibrasyon durumu | Beklenen sistematik ölçek hatası | Kaynak |
|--------------------|----------------------------------|--------|
| Havada kalibre, suda kullanılıyor | **≈ +0,33** (f_etkin = n·f, n ≈ 1,33–1,34) | Jordt-Sedlazeck & Koch, ECCV |
| Suda kalibre, **perspektif** model | **≈ 0,075** (4 m'de 300 mm) | aynı, Şekil 7 |
| Suda kalibre, **kırılma** modeli (calibmar) | **< 0,002** (0,25–0,48 mm artık) | aynı + arXiv 2405.18018 |

Küçük ölçekli gerçek deney (Tablo 1): arayüz mesafesi monoküler 88,86 / 89,87 mm,
stereo 88,09 / 87,63 mm; rig 10 mm adımlarla geri çekilince 99,53/102,96 ve 122,56/115,82 mm
okunuyor — yani **mutlak mesafe ±10–20 mm belirsiz**, bağıl değişim doğru. Optik eksen ile
arayüz normali arasındaki açı 0,59–2,56° kestirilmiş; laboratuvar denemesinde arayüz mesafesi
74 mm, açı 1,39°. Perspektif pinhole'ün sistematik hatası Kunz & Singh'e (2008) dayandırılıyor.

**2.2 Açık kaynak kalibrasyon aracı: calibmar.**
Seegräber, She, Woelk, Köser (Kiel), arXiv 2405.18018v1, 28 Mayıs 2024.
`https://cau-git.rz.uni-kiel.de/inf-ag-koeser/calibmar` — **düz ve kubbe pencere için ilk
açık kaynak kırılma kalibrasyon kutusu**; kamera + stereo + muhafaza kalibrasyonu, SIFT ile
oto-kalibrasyon, Calibration Wizard, C++/Ceres/COLMAP.
Doğrulama (Tablo I, sentetik; gerçek değer biliniyor):

* Düz pencere, gerçek normal (0,08715, 0, 0,99619), r_flat 0,02 m (5° y-dönmesi):
  dama tahtasıyla mesafe hatası ‖Er‖ = **0,0004 m (0,4 mm)**, açı hatası ε = **0,15°**;
  oto-kalibrasyonla ‖Er‖ = 0,0114 m (11,4 mm), ε = 0,005°
* Kubbe pencere, gerçek merkez kaçıklığı (0,01, 0,006, 0,002) m: dama tahtası ‖Ec‖ =
  **0,0009 m (0,9 mm)**, oto 0,0024 m (2,4 mm)
* Stereo (yalnız dama tahtası): ε = 0,04, ‖Et‖ = 0,0014
* Gerçek tank: kubbe 10 mm kaydırıldığında ‖Ec‖ = 0,0013 m; düz pencere 5° eğildiğinde
  ε = 0,23°
* Kullanılan malzeme: sentetik — kubbe yarıçap 5 cm / kalınlık 6 mm, düz pencere mesafe
  2 cm / kalınlık 14 mm, (μ_hava, μ_cam, μ_su) = (1, 1,473, **1,334**); gerçek tank —
  kubbe 7 mm Vitrovex (μ 1,473), düz pencere 10 mm PMMA (μ 1,49), Basler acA1920-50gm,
  1480×1200, ~92° FOV

Önemli kısıt: **oto-kalibrasyon mutlak mesafe veremez** (sahne ölçeği bilinmiyor).
Yani dama tahtasıyla, suda, elle kalibrasyon kaçınılmaz.

**2.3 Kubbe mi düz mü.**
Kubbe pencerede merkezlenmiş pinhole kırılma **görmez**; hata merkez kaçıklığıyla doğar ve
sahne mesafesine bağlıdır. Düz pencere ise geniş açı merceklerde belirgin bozulma yaratır
ve suyun kırılma indisi derinlik, sıcaklık ve tuzlulukla değiştiği için **çalışma
koşullarında** kalibre edilmesi öneriliyor (Nocerino & Menna; Polimi *Sensors* 16(1):48;
arXiv 2108.06575). Blue Robotics forumundan saha yorumu: *"kameranın kalibrasyonu su altında
gereklidir ve bu eğri yüzeyin getirdiği bozulmalarla neredeyse imkânsızdır"* → *"her kamera
için bir kubbe en iyi çözümdür"*.
→ **Karar girdisi:** ZED 2i'nin **tek bir geniş** penceresi iki objektifi birden görür;
tek bir kubbe iki objektifi birden merkezleyemez. **İki ayrı kubbe** ya da düz pencere +
calibmar kırılma kalibrasyonu gerekir. Bu mekanik bir kısıt ve Faz 1 kapsamı dışındaki
yerleşim tasarımına doğrudan girdi.

### Eksen 3 — ZED 2i su altında gerçekten çalışıyor mu

* **Üreticiden su altı verisi yok.** Stereolabs'ın pozisyon takibi karşılaştırmaları **ZED X**
  içindir (GEN_3 boru hattı, kapalı alan ortalama APE 0,56 m, açık alan 0,29 m) ve havadadır.
  ZED 2i için yayınlanmış su altı rakamı bulunamadı. Forumda açık alanda *"takip sık sık
  zıplıyor"* bildirimleri var.
* **Sahada kullanılıyor ama kalibrasyon şartıyla.** Blue Robotics forumu: ZED + Jetson TX2,
  4 inç silindirik muhafaza, *"düzgün bir kamera kalibrasyonuyla görsel SLAM yapmaya yetecek
  kadar iyiydi"*; başka bir kullanıcı ZED mini + TX1 + değiştirilmiş ORB-SLAM2 ile VGA'da
  **~10 fps**. Akademik kullanım: TURTLMap ZED mini + **Jetson Orin Nano** (maliyet ve
  boyut gerekçesiyle); ZED mini'nin **kendi IMU'su kullanılmamış** ("veri kalitesi ve düşük
  kare hızı" gerekçesiyle) — bizim de ZED IMU'suna güvenmememiz gerektiğinin işareti.
* **Jetson Orin NX üzerinde iki ZED 2i gerçekliği.** Stereolabs forumu: her ZED 2i
  sıkıştırılmamış stereo video için **tam bir USB 3.0 (5 Gbps)** tahsisi istiyor; Jetson Orin
  modülünde tek USB3 kanalı var ve *"yerel yapılandırmada 2'den fazla USB3 kamera
  önerilmiyor"*. Ölçülen: iki ZED'le **azami 30 fps**; HD720@60'ta kare düşüyor. Orin NX 16
  ile ROS 2'de bir kullanıcı VGA'da birinden 30 Hz, diğerinden 15 Hz derinlik alabilmiş.
  ZED Box 2 (Orin NX tabanlı) resmî olarak 2× USB 3.1 Gen 1 Type-A listeliyor. GPU: iki
  kamera 30 fps'te NEURAL_LIGHT ile ~%23, NEURAL ile ~%50.
  → **Çıkan sayı:** iki ZED 2i mümkün ama **≤30 fps, VGA/HD720, her biri kendi kök portunda,
  hub yok.** Üstüne nesne tespiti de koşacaksa (Faz 2) tek kamerayla kalmak daha sağlıklı.
  Karşılaştırma: arXiv 2609.38511 (KTH, BlueROV2 Heavy, Eylül 2026) Orin NX 8 GB + **Intel
  RealSense D435i** seçmiş, akrilik arayüz arkasına koymuş ve **kurulumdan sonra stereo
  parametrelerini yeniden kalibre etmiş**.

### Eksen 4 — Şamandıra tabanlı konumlandırma (en umut verici ucuz yol)

**4.1 Şartname ne diyor.** Madde 7.3.1: GPS alıcısı **su yüzeyinde duran bir şamandıranın
üzerinde** olabilir; bu durumda araç yalnız Kare 1, Kare 2 ve varışta yüzeye çıkar.
Madde 7.2.2 kabloyu zaten **zorunlu** kılıyor (en az 50 m, yalnız telemetri).
→ Yani şamandıra ile araç arasında **fiziksel bir hat zaten var** ve bu hat üzerinden hem
güç hem veri hem de akustik locator sinyali taşınabilir.

**4.2 Kablo geometrisiyle konum — ölçülmüş doğruluk.**
US8437979B2 (*Smart tether system for underwater navigation and cable shape measurement*):
konum, **kablo boyu L, kablo açısı α ve derinlik h** ile hesaplanıyor; bildirilen doğruluk
**0,5–1,5 m, ya da kablo boyunun %2–5'i**; *"daha gergin bir kablonun daha yüksek doğruluk
vermesi bekleniyor"*.
US5379034 (Donanma, bağlı GPS şamandırası): araç kendi ofsetini hesaplayıp şamandıranın
bilinen konumundan kendi konumunu üretiyor; uyarı — **GPS doğruluğu 1 m'nin altındayken
10 m'lik bir kablo konum hatasını yaklaşık bir büyüklük mertebesi büyütüyor**.
URI yüksek lisans tezi (2019): şamandıradaki GPS yüzücünün *"yaklaşık"* konumunu verir ve
ondan **bir kablo boyuna kadar** ayrı olabilir; pratikte *"rüzgâr, akıntı ve derinliğin
belirlediği, görece tutarlı bir kablo ofseti"* ile sürüklenir.
→ **Çıkan sayı (bizim 50 m kablomuz için):** salt kablo boyuyla üst sınır 50 m — işe yaramaz.
**Açı + derinlik ölçülürse** %2–5 → **1–2,5 m**, ve bu hata **zamanla büyümez**. Varış
yarıçapı 4 m olduğuna göre bu tek başına yeterlidir.
Pratik sonuç: kablo açısını ölçmek gerekiyor. En ucuz yol araç tarafında kablo çıkışına
iki eksenli bir açı sensörü (ya da kablo gerginliğinden açı kestirimi) koymak; derinlik
zaten Bar30'dan geliyor, kablo boyu makaradan sayılabiliyor.

**4.3 Hazır ürün: Water Linked Underwater GPS G2 (SBL).**
Üretici dokümanı ve mağazası, 2026-12-24'te okundu:

| Kalem | Değer |
|-------|-------|
| Tip | **Short Baseline (SBL)**, USBL değil |
| Alıcı | 4 alıcı; ya tek antende (taban **98 × 53,5 cm**) ya da 4 ayrı alıcı (topside'dan 100 m'ye kadar, önerilen 2×2 m ızgara) |
| Montaj | Anten **en az 1 m derinde** olmalı ("akustik bozulmayı önlemek için"), kablosu 10 m, topside'ın ileri yönüyle hizalı; anten *"sığ su, tekne gövdesi civarı, balık kafesi, liman yapıları"* gibi yansımalı ortamlar için "son derece dayanıklı" deniyor |
| Topside | Pelican tipi su geçirmez kutu, IP67, 29,6 × 21,2 × 9,6 cm, 10–30 V DC, **dahili GPS (u-blox NEO-M8T)** — gökyüzü görüşü olan bir yere konmalı |
| Pusula | Durağan kurulumda elle başlık girilebilir; *"daha dinamik/zorlu ortamlarda harici bir pusuladan başlık sağlamak gereklidir"* |
| Doğruluk | yatay menzil **< %0,2**, yatay açı **< 1°**, düşey (derinlik) **< %1** |
| Uzun dönem sürüklenme | Locator **A1 ve D1: yok**; U1: ~1 m / 6 saat |
| Menzil | 100 m veya 300 m sürüm |
| Ping oranı | kit sayfası 2 Hz, topside sayfası 2–4 Hz (çelişkili) |
| **Locator-A1** | **Kabloyla** topside'a bağlanmak zorunda (doğrudan ya da tam sistem entegrasyonuyla); 1 m açık uçlu kablo (ø6,3 mm), **2 tel analog sinyal**; Ø20 × 41 mm, **30 g** havada; 300 m derinlik; **kendi derinlik sensörü yok** (derinlik API'den verilmeli) |
| Transdüser frekansı | 31,25–250 kHz (tipik 200 kHz) |
| Fiyat (2026-12-24) | Standard Kit **10.520 USD**, Topside **5.030 USD**, Locator-A1 **580 USD**, Locator-U1 **2.670 USD** — **dördü de "Not Available For Sale" işaretli**, "REQUEST A QUOTE" var |

**Hata bütçesi, bizim geometrimizde.** Araç yüzeydeki antenden 50 m eğik menzilde:
menzil hatası %0,2 × 50 = **0,10 m**; açı hatası 1° × 50 m = **0,87 m**; toplam yatay
~**0,9 m**. Üstüne topside GPS'inin kendi hatası (NEO-M8T, tek başına ~1,5–2,5 m CEP) biner
→ toplam **2–3,5 m**. Eğer topside'a **harici RTK (eldeki Holybro H-RTK F9P)** API üzerinden
beslenirse GPS payı ~0,02 m'ye iner ve toplam **~1 m** olur. **Bu zamanla büyümez.**
→ **Çıkan karar:** UGPS G2 alınırsa eldeki F9P boşa atılmamalı, topside'a harici GPS olarak
verilmelidir (üretici "daha yüksek kesinlik için" bu yolu belgeliyor).

**4.4 Daha ucuz akustik alternatif.** Cerulean **ROV Locator MK V**: 4.790 USD, maks derinlik
300 m, maks menzil 300 m, "ağ senkronize, gerçek zamanlı su altı konumlandırma"
(Cerulean 2026 broşürü). UGPS G2'nin yarısından ucuz. Teknik veri sayfası bu taramada
açılamadı — **cevapsız soru**.

**4.5 Tek şamandıra = tek beacon: gözlenebilirlik şartı.**
Tek beacon'dan yalnız menzil ölçmek konumu tek başına gözlenebilir yapmaz; yörünge koşulu
gerekir. Yu (2018, *Complexity* 2018:4056870): kovaryans özdeğerlerinden "gözlenebilirlik
derecesi" tanımlıyor; *"araç ile beacon arasındaki bağıl enlem büyüdükçe doğrusal mesafe
hatasının gözlenebilirlik derecesi güçlenir"*. Sensors 13:16191 (2013): *"araç ile transponder
arasındaki mesafe büyüdükçe gözlenebilirlik ve beklenen kestirim başarımı bozulur"*.
Olson (2004, AUV): beacon konum hataları **1,85–2,89 m**, ve *"bir beacon'ı konumlandırma
yeteneği, aracın izlediği yola sıkı sıkıya bağlıdır"*.
→ **Çıkan tasarım kuralı:** düz çizgide beacon'a doğru/beacon'dan uzağa giderken menzil-tek
çözüm **gözlenemez**; görev planına kasıtlı yanal manevra (ya da ikinci bir ölçüm) girmeli.
**UGPS G2 bu sorunu 4 alıcıyla (SBL) baştan çözüyor** — açı da ölçüldüğü için tek atışta
konum var. Kendi yaptığımız tek-hidrofonlu çözümde bu sorun geri gelir.

### Eksen 5 — Akustik alternatifler (düşük maliyetli DVL'ler)

Hepsi üreticinin kendi sayfasından, 2026-12-24.

| Ürün | Fiyat (USD) | Ağırlık hava/su | Güç | Min / maks irtifa | Doğruluk | Arayüz | Diğer |
|------|-------------|------------------|-----|--------------------|----------|--------|-------|
| **Cerulean Tracker 650** | **2.990** (+35 braket) | **550 g / 135 g** | **2,5 W ort / 5 W tepe**, 10–30 V | **0,5 m / 25–50 m** | konum-tut <1 m kısa dönem CEP, **<1 m/dk** uzun dönem | Ethernet 10/100 (önerilen) veya 3,3/5 V TTL | 675 kHz, 5–20 Hz, **3 hız sensörü, yataydan 70° aşağı**, eğim zarfı **0–10°**, maks 5 knot, 300 m, Ø108 × 48 mm |
| Cerulean DVL-75 | 1.999–3.197 EUR (bayi, eski) | 730 g (hepsi bir arada) | 8 W ort, 1,2 A tepe, 12–28 V | **0,30 m / 40 m** | **kat edilen yolun %5'i CEP** | Ethernet + TTL | 675 kHz, 5–20 Hz, maks 8 knot, eğim zarfı 0–20°, 300 m. **Cerulean'ın 2026 broşüründe yok**, dokümanı "4 yıl önce güncellendi" → üretimden kalkmış olabilir |
| Water Linked A50 | 6.900–8.710 (üretici), 7.940–8.354 (bayi) | **170 g / 105 g** | 4 W ort, **35 W tepe** | **0,05 m / 50 m** (>35 m dip/tuzluluğa bağlı) | **±%1,01** standart, ±%0,1 performans; çözünürlük 0,1 mm/s, maks 3,75 m/s | Ethernet | **ArduSub'un tek desteklenen DVL'si**; %1,01 rakamı ihracat kontrolünden kaçmak için kasten (≤%1,0 ihracat kontrollü) |
| Nortek Nucleus1000 | yayınlanmıyor | 535 g / 295 g | 4 W, 10–32 V (24 V önerilir) | **0,1 m / 50 m** | ±%0,3 (ihracat kontrollü) / ±%1,01 (lisanssız); çözünürlük 0,01 mm/s | — | 2 Hz ping, maks 5 m/s, AHRS dahil (yunuslama/yalpa 0,35°), Ø90 × 42 mm, 300 m |
| Teledyne Wayfinder | yayınlanmıyor | 0,85 kg / 0,51 kg | yayınlanmıyor | **0,5 m / 60 m** | ±%1,15 | — | 16 Hz ping, maks 10 m/s, 200 m, 10×10×7 cm |
| Water Linked A100 | — | — | — | / 100 m | — | — | Dokümanda "2026 Ç4" olarak listeli |

**Tracker 650'nin saha verisi (üreticinin kendi "Expectations" sayfası):** 435 m'lik göl
parkuru, BlueROV2 yön-tut modunda, yüzeyin 0,5 m altında, tekneyle çekilerek, kablo arkadan
bağlı olduğu için ~20° açısal ofsetle. X ekseninde toplam yer değiştirme **398 m** (fark
dönmeden Y'ye kaçan bileşen), *"aracın ölü hesap işlevi bu testte GPS referansıyla tam
olarak uyuştu"*. Güven (confidence) değeri 50–99 arasında; düşük güven **bitki örtüsü**
olan bölgelerde. 6,5 m'nin altındaki irtifalar bitki örtüsüne, üstü çamur dibe karşılık
geliyor; aynı gün ~22 m derinliğe kadar benzer sonuç alınmış.
→ **Çıkan sayı:** 2.990 USD'lik bir DVL, 435 m'lik bir parkurda GPS'le uyumlu ölü hesap
veriyor. Bu, A50'nin ±%1,01'inden kötü olmayan bir pratik sonuç, 1/3 fiyatına.

**Ping360 ile terrain-relative / sonar destekli odometri.** Ping360: 2.850 USD, 50 m menzil,
300 m derinlik. Literatür tek huzmeli iskandil + parçacık filtresiyle terrain-aided
navigasyonun **çalıştığını ama arazi bağımlı olduğunu** söylüyor: NERC Arktik çalışması
*"yörünge yeterince çeşitli arazi kestiğinde sağlam ve doğru"* diyor; Southampton grubu
*"morfolojik olarak bilgilendirici arazi"* üzerinde doğruluğun çok daha yüksek olduğunu
bildiriyor. Niceliksel hata rakamı bu taramada çıkarılamadı.
→ **Karar:** liman dibi **düz ve özelliksiz** olma ihtimali yüksek; terrain-aided
navigasyon bizim senaryomuzda gözlenemez. **Önerilmez.**

**Türkiye'den tedarik.** Türkiye'de yetkili bir Blue Robotics / Water Linked / Cerulean
dağıtıcısı bu taramada **bulunamadı**. Bulunan en yakın bayiler: iMachines (Yunanistan,
hem Blue Robotics hem Cerulean dağıtıcısı), Sepcotech (Blue Robotics + Water Linked A50/A125,
"fiyat teklifi iste"), Seascape Subsea, RobotShop EU, Ocean-Tech (Polonya).
Gümrük/ithalat süresi ve DVL'lerin ihracat kontrol durumu (A50 ve Nucleus1000'in
yüksek doğruluk sürümleri **ihracat kontrollü**) **cevapsız sorular** olarak kaldı.
Pratik not: **standart sürümler (±%1,01) kasten kontrol dışıdır**, yani ithalat engeli
beklenmemeli; "performance" yazılım yükseltmesi evrak ister.

### Eksen 6 — ArduSub / Pixhawk entegrasyonu

**6.1 ArduSub DVL'yi hangi mesajla alıyor.** `ardusub.com/developers/dvl-integration.html`
(artık arşiv, BlueOS'a devredildi): veri **`VISION_POSITION_DELTA`** MAVLink mesajıyla
gönderiliyor, ArduSub 4.1-beta ve sonrası destekliyor. **Water Linked A50 tek desteklenen
DVL**. Gereken parametreler:

```
SERIAL0_PROTOCOL 2      # MAVLink2
EK3_ENABLE 1
AHRS_EKF_TYPE 3
EK2_ENABLE 0
VISO_TYPE 1             # odometri desteği
EK3_SRC1_POSXY 6        # ExternalNav
EK3_SRC1_VELXY 6
# önerilen kazançlar
PSC_POSXY_P 2.0 / PSC_POSZ_P 1.0
PSC_VELXY_P 5.0 / PSC_VELXY_I 0.5 / PSC_VELXY_D 0.8 / PSC_VELZ_P 5.0
```

Doğrulama: QGC önce `EKF3 IMU0 STARTED RELATIVE AIDING`, sonra **`EKF3 IMU0 FUSING ODOMETRY`**
yazmalı; ikincisi gelmeden POSHOLD'a geçilmez. Resmî uyarı: *"DVL entegrasyonu BETA
aşamasındadır ve normal kullanım için desteklenmemektedir."*

→ **Dikkat, bizim simülasyonumuz için doğrudan sonuç:** ArduSub **`VISION_SPEED_ESTIMATE`**
değil **`VISION_POSITION_DELTA`** bekliyor. Copter tarafında `VISION_SPEED_ESTIMATE` ve
`VISION_POSITION_ESTIMATE` var ve `VISO_TYPE 2` + `EK3_SRC1_* = 6` ile kullanılıyor, ama
ArduSub'un DVL yolu delta-konum yoludur. `uwsim/io/mavlink_message` tarafında hangi
mesajın üretileceği buna göre seçilmeli.

**6.2 EKF3 kaynak seçimi (ArduPilot wiki).** `EK3_SRCx_POSXY/VELXY/POSZ/VELZ/YAW`;
değer **6 = ExternalNav**. `EK3_SRC_OPTIONS` bit 0 "FuseAllVelocities" — tek temiz kaynak
isteniyorsa **kapalı tutulmalı (0)**; bit 1 harici navigasyonu optik akışla hizalı tutup
kaynak değişiminde sıçramayı engelliyor; bit 3 her EKF çekirdeğine ayrı kaynak kümesi veriyor.
Dikkat: `arduconfigurator.com` tablosu ArduCopter 4.7'ye ait ve *"diğer araçlar her zaman
aynı değerleri paylaşmaz"* diyor; ArduSub'un kendi parametre listesinden teyit şart.

**6.3 Sahadan bilinen tuzaklar (Blue Robotics forumları).**
* Harici GPS'i EKF3'te **devre dışı bırak**, `FUSING ODOMETRY` mesajını bekle, sonra POSHOLD'a geç.
* UGPS2 + DVL birlikteyken bir kullanıcı `MAV_CMD_DP_SET_MODE command failed` hatası almış;
  GPS kapatılıp yalnız DVL kullanılınca auto modu normal çalışmış. Aynı kullanıcı bilinen
  bir noktada **~4 m salınım** bildirmiş.
* Water Linked dokümanı: DVL'nin **kendi iç ölü hesap çıktısı BlueROV'da kullanılmıyor**;
  ve UGPS, DVL'nin zamanla biriken konum sürüklenmesini telafi etmek için öneriliyor
  (UGPS anteninden ~3 m uzakta ve görüş içinde POSHOLD testi öneriliyor).
* QGC'deki konum **otopilotun kendi kestirimidir**, DVL'nin web arayüzündeki konum ayrı
  hesaplanır; ikisi birbirini tutmayabilir.
* Özel mod (ör. mesafe-tut) yok; Lua betiği öneriliyor.
* ArduSub **RC alıcı desteklemiyor**.

**6.4 Cerulean tarafı.** Tracker 650 için `Using MAVLink and BlueOS for Position Hold on a
BlueROV2` başlığı altında ArduPilot parametreleri, "Global Origin" ve MAVLink2Rest kurulum
sayfaları var; `$DVPDL`/`$DVPDX` (DVL konum ve açı deltaları) mesajları,
`SEND-MAVLINK-DISTANCE`, `MAVLINK-ORIGIN`, `SET-POSITION`, `SET-SENSOR-ORIENTATION`,
`SET-VELOCITY-ADJUSTMENT` komutları belgeli; `$DVKFC` ham Kalman destek mesajı da var
(kendi filtremize ham veri verebiliriz). Seri arayüzde **mavlink2rest iletişimi kayboluyor**
— Ethernet kullanılmalı.

### Eksen 7 — Açık kaynak simülasyon ve yığınlar (kıyas)

Kaynak: *Underwater Robotic Simulators Review for Autonomous System Development*,
arXiv 2504.06245v1, 8 Nisan 2025 (UCL/TII) + ikincil taramalar.

| Simülatör | Yıl | Fizik | Görüntüleme | ROS | Not |
|-----------|-----|-------|-------------|-----|-----|
| **Stonefish** | 2019 | Bullet | OpenGL | ROS 1 ve 2 (C++ kütüphane + ROS arayüzü) | Hidrodinamik yükleri **ayrık fiziksel geometriden** hesaplıyor (Fossen tipi parametrik modelden farkı bu). İncelemede **en çok benimsenen** simülatör. Sonar yetenekleri "kapsamlı ve gerçekçi"; olay kamerası, termal kamera, optik sensörlerle genişletilmiş |
| DAVE (Project DAVE) | 2022 | Gazebo Physics | OGRE | ROS 1 | UUV Simulator + WHOI `ds_sim` üzerine kurulu; Fossen tipi 6-DOF (ek kütle, sönümleme, geri getirici, itici modeli). İncelemede **ikinci en çok atıf**; UVMS/manipülatör işleri için |
| HoloOcean | 2022 | PhysX | Unreal Engine | ROS 1 | `pip install` ile kuruluyor; çok ajan, akustik haberleşme simülasyonu, yüksek doğrulukta görüntüleme sonarı |
| MARUS | — | Unity Physics | Unity3D | ROS 2 köprüsü (gRPC) | Sonar simülatörü büyük veri kümesi üretmek için kullanılmış; bir çalışmada **0,2 m RMSE'nin altında** konumlandırma doğruluğu bildiriliyor |
| UNav-Sim | 2023 | PhysX | Unity3D | ROS 1 ve 2 | Görsel yerelleştirme odaklı; **ORB-SLAM3 ve TartanVO** ile kıyas çerçevesi içeriyor; BlueROV Heavy ve davranış ağaçları |
| OceanSim | 2025 | — | GPU hızlandırmalı fizik tabanlı | — | Kamera ve sonar için GPU hızlandırmalı gerçekçi görüntü üretimi |
| UUV Simulator | 2016 | Gazebo/ODE | OGRE | ROS 1 | Fossen tipi; çoğunlukla kamera + ileri bakan sonar |
| Angler | — | Gazebo | — | ArduPilot SITL + Docker | Aynı kodun hem simülasyonda hem araçta koşması; **metre altı istasyon tutma** doğruluğu |
| orca4 / ArduSub-SITL | — | Gazebo | — | ROS 2 | ArduSub SITL ile uçtan uca otonomi denemesi |

**İncelemenin kendi itirafı (bizim için en değerli kısım):** *"ayrıntılı sanal ortamlar hâlâ
gerçek su altı dünyasının bütün nüanslarını yakalamakta yetersiz kalıyor. Gerçekçi sensör
hatasızlıkları, değişken engel yapılandırmaları ve dalgalanan akıntılar gibi kasıtlı
bozucuların dahil edilmesi, kalan boşluğu kapatmak için zorunlu."* Ayrıca akustik tarafta
*"geri saçılma (backscatter), çok yollu girişim ve ortam bağımlı zayıflama (ör. bulanıklık
veya tuzluluk gradyanları)"* hata kaynakları olarak sayılıyor.
→ **Bizim konumumuz:** `uwsim` tam da bu incelemenin eksik dediği yeri doldurmaya çalışıyor
(ilintili sensör hatası, kilit kaybı, menzil kapısı, dalga yüzeyi, TTFF). Hiçbir URS bizim
`velocity_aid`'deki *ölçek hatası + Gauss-Markov yanlılık + görüş penceresi* üçlüsünü bu
açıklıkta modellemiyor. Bizim eksiğimiz fizik değil, **sayıların kaynağı**.
Karşılaştırma için bakılması gereken tek şey: **UNav-Sim'in ORB-SLAM3/TartanVO kıyas
çerçevesi** — bizim VO adayımızı aynı yöntemle sınamak için hazır bir ölçüt.

### Eksen 8 — Su altı görüş mesafesi ve bulanıklık (en sert sürpriz)

| Ortam | Bulanıklık | Secchi derinliği | Kamera menzili | Kaynak |
|-------|-----------|-------------------|----------------|--------|
| Liman / nehir / haliç | **4–8 NTU** | — | **~0,5 m** ("görüş sıklıkla 50 cm'e düşer") | i2s (ticari, ihtiyatla) |
| Kanal | 16 NTU | 0,5 m | **~1 m** klasik aktif sistem; 2 m genişletilmiş menzil | *Sensors* 18(12):4476 |
| Nehir | — | 2 m | 3 m klasik; 8 m genişletilmiş | aynı |
| Deniz (açık) | — | 10 m | 15 m klasik; 40 m genişletilmiş | aynı |
| Naknek nehri | 0–78,9 NTU | — | 2,5 → 1,7 m; **246,7 NTU'da sıfır** | ResearchGate saha ölçümü |
| AprilTag tespiti | 0,12–2,58 NTU güvenilir; **3,74 NTU'da belirgin düşüş** (özellikle ~1,9 m mesafede) | — | — | arXiv 2510.27151 |
| Lazer tarayıcı (lab) | 0,9 / 2,4 / 4,6 NTU | — | 18 m / 5 m / **1,4 m** | ISPRS XLVIII-2-W10-2025:123 |

→ **Çıkan sayı:** liman sınıfı suda (4–8 NTU, Secchi 0,5–1 m) **klasik kameranın kullanılabilir
menzili ~1 m**, iyi günde birkaç metre. Bizim `max_altitude = 4 m` **"TAHMİN"** etiketli
değeri yaklaşık **4 kat iyimser**. Standart bir kamera güvenli muayene için ~8 NTU'ya kadar
kullanılabiliyor; bunun üstünde özel kamera gerekiyor.

**Aydınlatmanın geri saçılma (backscatter) sorunu** nitel olarak her kaynakta geçiyor ama
niceliksel bir "ışık açınca menzil şu kadar düşer" rakamı bu taramada **bulunamadı** —
cevapsız soru. Yapısal sonuç biliniyor: ışığı kameradan **uzağa ve yana** koymak, eş
eksenli koymaktan iyidir.

---

## 4. Simülasyona işlenecekler

Her madde reponun kalıbıyla. "Şu an" sütunu dosyadaki mevcut etiketli değerdir.

### 4.1 `uwsim/sensors/velocity_aid.py` ve VIO konfigürasyonları

| Alan | Şu an | Olması gereken | Dayanak |
|------|-------|----------------|---------|
| `max_altitude` | 4.0 m ("TAHMİN ... liman suyu için 4 m") | **1.0 m** (kötü gün) / **2.0 m** (iyi gün); senaryo olarak ikisi de koşulmalı | *Sensors* 18:4476 kanal satırı (16 NTU, Secchi 0,5 m → ~1 m); i2s liman 4–8 NTU → ~0,5 m |
| `min_altitude` | 0.3 m | 0.3 m **değişmiyor** (odak sınırı, ölçülmedi) | — |
| `scale_error` (kalibresiz) | 0.33 | **0.33 doğrulandı**, kaynak değişmeli: artık "TAHMİN" değil | Jordt-Sedlazeck & Koch, ECCV: *"gerçek odak uzaklığı suyun kırılma indisiyle çarpılır"*, n = 1,334 |
| `scale_error` (suda perspektif kalibre) | yok (bu senaryo eksik) | **yeni dosya: 0.075** | aynı: 4000 mm'de 300 mm üçgenleme hatası |
| `scale_error` (kırılma modeli / calibmar) | 0.0 ("yeniden kalibre edildiği varsayımı") | **0.002** (sıfır değil) | arXiv 2405.18018: dama tahtasıyla ‖Er‖ 0,4 mm; ECCV: artık öteleme 0,25–0,48 mm |
| `sigma_v` (stereo VO) | [0.05, 0.02, 0.02] "TAHMİN" | ölçülmedi; ama **ATE'den geri çıkarılabilir**: 352 s'de 0,18 m ATE (TURTLMap, DVL destekli) ve 0,28–3,30 m (ORB3, AQUA-SLAM havuzu) | TURTLMap Tablo II, AQUA-SLAM Tablo III |
| `bias_sigma` | 0.010 m/s "TAHMİN" | **0,02–0,03 m/s**'ye çıkarılmalı: UW-VO'nun %0,8–2,1 sürüklenmesi 0,5 m/s hızda 0,004–0,010 m/s'lik ilintili bir yanlılığa karşılık gelir; ama bu **en iyi hal** (temiz su, 500 m derinlik, iyi doku) | arXiv 1806.05842 Tablo 1–2 |
| `bias_tau` | 60.0 s "TAHMİN" | sahne değişim ölçeği; ölçülmedi. AQUA-SLAM anahtar kare penceresi 10 kare → 20 Hz'de 0,5 s; TURTLMap DVL 4–15 Hz | — |
| `dropout` | 0.05 "TAHMİN" | **0,15–0,40**: TURTLMap'te MoCap kapsaması %18,97–99,67 arasında değişiyor; AQUA-SLAM Tablo I ışık kapalı dizilerde %18,97 kapsama. Düşük dokulu zeminde kilit kaybı %5 değil, onlarca | AQUA-SLAM Tablo I |
| `rate_hz` | 15.0 "TAHMİN" | **10–20 Hz gerçekçi**: UW-VO 25 ms/kare i5'te; iki ZED 2i Orin NX'te ≤30 fps; ZED mini + TX1 + ORB-SLAM2 VGA'da ~10 fps | Stereolabs forumu, Blue Robotics forumu, arXiv 1806.05842 |
| `latency` | 0.10 s "TAHMİN" | 25–35 ms çözüm + yakalama/rektifikasyon → **0,06–0,10 s** makul, değişmesine gerek yok | arXiv 1806.05842 |
| **yeni alan öner** | — | `scale_error_per_meter`: kırılma bozulması **sahne mesafesine bağlı** (perspektif modelde). 4 m'de 300 mm → ~%7,5; 1,5 m'de daha az | ECCV Şekil 7, arXiv 2405.18018 giriş |

Değiştirir: `configs/sensors/auv_2027_vio.yaml` -> `max_altitude`, `scale_error`, `dropout`, `bias_sigma`, `rate_hz`
Değiştirir: `configs/sensors/auv_2027_vio_kalibresiz.yaml` -> `scale_error` (source alanı), `max_altitude`, `dropout`
Değiştirir: `configs/sensors/auv_2027_akis.yaml` -> `max_altitude`, `sigma_v_per_meter`, `dropout`
Değiştirir: `uwsim/sensors/velocity_aid.py` -> `max_altitude` varsayılanı (4.0 -> 2.0), docstring'deki "2-4 m" ifadesi "0,5-2 m"
Değiştirir: `uwsim/sensors/velocity_aid.py` -> yeni alan `scale_error_per_meter` (mesafeye bağlı kırılma artığı)

### 4.2 `configs/sensors/auv_2027_dvl_lite.yaml` ve DVL

Mevcut dosya A50 sınıfını modelliyor. **Tracker 650 ayrı bir dosya hak ediyor**, çünkü
geometrisi farklı ve asıl satın alınacak aday o.

| Alan | Şu an (A50) | Tracker 650 karşılığı | Dayanak |
|------|-------------|------------------------|---------|
| `beam_angle` | 0.4363 rad (25° Janus) | **0.3491 rad (20°)** — "yataydan 70° aşağı" = dikeyden 20° | Cerulean genel özellikler |
| `min_range` | 0.05 m (A50 veri sayfası) | **0.50 m** | aynı |
| `max_range` | 50.0 m (A50) | **25–50 m** (dip tipine bağlı; çamurda 30 m) | aynı |
| `rate_hz` | 8.0 | **5–20 Hz** | aynı |
| `beam_sigma` | 0.004 "YER TUTUCU" | A50 için **±%1,01 uzun dönem**'den türet: 0,5 m/s'de 0,005 m/s sistematik. Tracker 650 için üretici σ vermiyor, **<1 m/dk** sürüklenmeden geri çıkar: 60 s'de 1 m → ortalama 0,017 m/s eşdeğer hata | Water Linked mağaza; Cerulean "Expectations" |
| `beam_dropout` | 0.005 "YER TUTUCU" | Tracker 650 "confidence" testte **50–99** arası, düşüş bitki örtüsünde. Bitkili/çamurlu dipte **0,05–0,20** | Cerulean "Expectations" |
| **yeni alan öner** | — | `max_tilt`: Tracker 650 eğim zarfı **0–10°**, DVL-75 **0–20°**. Araç 15° yunuslamada seyrederse Tracker 650 kilidi kaybeder — bu modellenmiyor | Cerulean genel özellikler |

Değiştirir: `configs/sensors/auv_2027_dvl_lite.yaml` -> `beam_sigma`, `beam_dropout` (source alanları artık gerekçeli)
Değiştirir: **yeni dosya** `configs/sensors/auv_2027_tracker650.yaml` -> tüm alanlar
Değiştirir: `uwsim/sensors/dvl.py` -> yeni alan `max_tilt` (eğim zarfı kapısı)

### 4.3 `uwsim/sensors/altimeter.py` (Ping Sonar)

| Alan | Şu an | Olması gereken | Dayanak |
|------|-------|----------------|---------|
| `half_angle` | 0.0 varsayılan | **0.218 rad (12,5°)** — Ping Sonar **25°** huzme genişliği (-3 dB), RevB'de 30°'den daraltıldı | bluerobotics.com ürün sayfası |
| `min_range` | 0.3 | **0.30 m** doğrulandı ("tipik minimum 0,3 m"); eski 30° sürümde 0,5 m | aynı |
| `max_range` | 50.0 | **100 m** (tipik kullanılabilir menzil) | aynı |
| `noise_fraction` | 0.0 | **0.005** — menzil çözünürlüğü **menzilin %0,5'i** (100 m'de ~50 cm, 2 m'de ~1 cm) | aynı |
| `sigma` | 0.0 | ölçülmedi; `noise_fraction` baskın | — |
| `dropout` | 0.0 | yumuşak çamur / bitki örtüsü: Tracker 650 verisinden **0,05–0,20** mertebesi makul | Cerulean "Expectations" benzeşimi |

Değiştirir: `configs/sensors/auv_2027_akis.yaml` -> `altimeter.half_angle`, `max_range`, `noise_fraction`
Değiştirir: `configs/sensors/auv_2027_vio.yaml` -> aynı alanlar
Değiştirir: `uwsim/sensors/altimeter.py` -> `max_range` varsayılanı 50.0 -> 100.0, `half_angle` varsayılanı 0.0 -> 0.218

**Zincir etkisi — optik akış için kritik:** hız = akış × irtifa olduğundan, Ping'in %0,5
menzil hatası doğrudan **%0,5 hız ölçek hatası** demektir. 300 m yolda 1,5 m. Bu,
`sigma_v_per_meter` ile değil, **`scale_error` ile** modellenmeli (sistematik, ilintili).

Değiştirir: `configs/sensors/auv_2027_akis.yaml` -> `scale_error` 0.0 -> **0.005** (Ping çözünürlüğünden)

### 4.4 `uwsim/sensors/gnss.py`

| Alan | Şu an | Olması gereken | Dayanak |
|------|-------|----------------|---------|
| `ttff` (soğuk) | ? | **24 s** (u-blox ZED-F9P ürün özeti: "Cold starts 24 s"); sürüme göre 24–30 s | u-blox ZED-F9P Product Summary UBX-17005151 |
| `warm_ttff` | ? | **2 s** ("Aided starts 2 s", "Reacquisition 2 s") | aynı |
| RTK yakınsama | yok | **< 10 s** ("Convergence time RTK < 10 sec") — RTK düzeltmesi varsa ayrı bir aşama | aynı |
| yatay σ | ? | RTK sabitlenmişse ~0,02 m; tek başına ~1,5–2,5 m CEP | u-blox veri sayfası |

Değiştirir: `configs/sensors/auv_2027_akis.yaml` -> `gnss.ttff` 24.0, `gnss.warm_ttff` 2.0
Değiştirir: `uwsim/sensors/gnss.py` -> yeni alan `rtk_convergence` (10 s; fix'ten sonra RTK kesinliğine geçiş gecikmesi)

**Puan etkisi:** `SP = GP × (kalan/600)`. Şartname (a) seçeneğinde **en fazla 5 yüzeye çıkış,
toplam 60 s**. 24 s soğuk TTFF × 5 = 120 s > 60 s bütçe. Yani **ilk fix dışında hepsi
sıcak başlatma (2 s) olmak zorunda** ve araç su altındayken alıcıya güç kesilmemeli.
Bu tek başına bir mimari karar: **GNSS alıcısı dalış boyunca açık kalmalı.**

### 4.5 Yeni: şamandıra modeli (`uwsim/environment/` veya yeni `uwsim/sensors/buoy_sbl.py`)

Simülasyonda **hiç yok**. Şartname (b) seçeneği bunu serbest bırakıyor ve önerilen yol bu.
Modellenmesi gereken alanlar ve ilk değerleri:

| Alan | Önerilen ilk değer | Dayanak |
|------|---------------------|---------|
| `tether_length` | 50.0 m (şartname asgarisi) | Madde 7.2.2 |
| `position_sigma` | kablo boyunun **%2–5'i** → 50 m'de **1,0–2,5 m** | US8437979B2 |
| `buoy_lag` | şamandıra araçtan rüzgâr/akıntıyla geriye sürükleniyor; "görece tutarlı bir kablo ofseti" | URI tezi 2019 |
| `ugps_range_frac` | **0,002** (<%0,2 menzil) | Water Linked G2 |
| `ugps_angle_sigma` | **0,0175 rad (1°)** | aynı |
| `ugps_depth_frac` | **0,01** (<%1) | aynı |
| `ugps_rate_hz` | **2,0** (kit sayfası) ya da 2–4 (topside sayfası) | aynı |
| `min_antenna_depth` | **1,0 m** (altında akustik bozulma) | aynı |
| `antenna_baseline` | **0,98 × 0,535 m** | aynı |
| `long_term_drift` | Locator-A1: **0** | aynı |

Değiştirir: **yeni dosya** `uwsim/sensors/buoy_sbl.py` -> yukarıdaki alanlar
Değiştirir: **yeni dosya** `configs/sensors/auv_2027_samandira.yaml` -> şamandıra + DVL'siz taban
Değiştirir: `uwsim/mission/run.py` -> şamandıra konum düzeltmesinin görev akışına girişi
Değiştirir: `uwsim/io/mavlink_message` -> `VISION_POSITION_DELTA` (ArduSub DVL yolu), `GPS_INPUT` (şamandıra fix'i)

### 4.6 Başlık hatası — simülasyonun en büyük eksiği

Yukarıdaki 2.1'deki tablo. Simülasyonda manyetometre var ve T46 hard-iron kestirimi var,
ama **itici akımına bağlı dinamik sapma** modellenmiyor. 8 itici, Li-ion batarya, 14 kg araç.

Değiştirir: `configs/sensors/auv_2027_akis.yaml` -> `mag` bloğuna yeni alan: itici komutuyla
orantılı sapma terimi (`hard_iron_per_amp` ya da `bias_per_thrust`)
Değiştirir: `uwsim/sensors/magnetometer` -> aynı alan

---

## 5. Simülasyonun eksikleri (taramadan çıkan, hiç modellenmeyen etkiler)

| # | Etki | Modellemeye değer mi | Hangi puan kalemini etkiler |
|---|------|----------------------|------------------------------|
| 1 | **Başlık hatasının itici akımına bağlı dinamik kısmı.** 1° → 300 m'de 5,2 m. Manyetometre 8 iticinin akım alanında. | **EVET, birinci öncelik.** En büyük tek hata kalemi ve eldeki donanımla düzeltilebilir (kalibrasyon + iticiden besleme). | Varış (4 m yarıçap) → **doğrudan 100 puanın tamamı** |
| 2 | **Kırılmanın sahne mesafesine bağlı kısmı.** Perspektif model 4 m'de 300 mm hata; 1,5 m'de daha az. Şu an `scale_error` sabit bir oran. | EVET, ucuz: `scale_error_per_meter` tek alan. | Kare bulma, VO tabanlı adaylar |
| 3 | **DVL eğim zarfı.** Tracker 650 yalnız **0–10°**, DVL-75 0–20°. Araç manevra sırasında eğilince kilit kopar. | **EVET** — satın alma kararını doğrudan değiştirir. Tek alan (`max_tilt`) + mevcut kilit mantığı. | Tüm DVL adayları |
| 4 | **Şamandıra–kablo dinamiği.** Kablo sürüklenmesi, gerginlik, açı; rüzgâr/akıntıyla şamandıranın araçtan geride kalması. | **EVET, önerilen yolun temeli.** Repo'da `CableParams` ve `catenary_analytic` zaten var — yeniden kullanılabilir. | Şamandıra tabanlı adayların tamamı |
| 5 | **Geri saçılma (backscatter).** Işık açıldığında kontrast düşer; eş eksenli ışıkta en kötü. | Orta: nicel rakam yok. `dropout` ve `max_altitude` ile dolaylı yakalanıyor. İkinci önceliğe bırakılabilir. | VO/akış adayları |
| 6 | **Çok yollu akustik yansıma (sığ su, liman duvarı, tekne gövdesi).** IFREMER: açısal çözünürlüğün en büyük düşmanı. | Orta: Water Linked G2 kendi ürünü için "dayanıklı" diyor; doğrulanmamış. Menzil hatasına **ağır kuyruk** olarak eklenebilir. | Akustik konumlandırma adayları |
| 7 | **Ses hızı profili (SVP).** Sıcaklık/tuzluluk gradyanı menzili yanıltır. IFREMER birkaç saatte bir SVP öneriyor. | Düşük: 20 m'lik bir liman için etki küçük. Not düş, modelleme. | Akustik adaylar |
| 8 | **Havuz/sığ suda zeminde kayan ışık kırılmaları.** arXiv 2609.21015: parlaklık sabitliği varsayımını bozuyor; doğrudan izleme (ZED GEN 1) bundan zarar görüyor. | Orta: test havuzu denemeleri için önemli, denizde daha az. | VO adayları, kontrollü testler |
| 9 | **GNSS alıcısının dalış boyunca açık kalması / sıcak başlatma bütçesi.** 24 s soğuk × 5 çıkış = 120 s > 60 s şartname bütçesi. | **EVET** — zaten `warm_ttff` alanı var, sayı yanlış ve bütçe kısıtı modellenmiyor. | `SP = GP × (kalan/600)` → zaman puanı |
| 10 | **Tek beacon gözlenebilirliği.** Menzil-tek çözümde düz hatta gözlenemezlik. | EVET, ama yalnız kendi yaptığımız akustik çözüm seçilirse. UGPS G2 (SBL, 4 alıcı) bu sorunu yaşamıyor. | Akustik menzil adayı |
| 11 | **İki ZED 2i'nin USB/GPU bütçesi.** Orin NX'te ≤30 fps, derinlik haritası tek başına %77 kaynak. Faz 2'de nesne tespiti de aynı GPU'yu isteyecek. | EVET — hesaplama bütçesi bir kaynak kısıtı olarak modellenmeli (ya da en azından belgelenmeli). | Hem navigasyon hem tespit |

---

## 6. Kaynakça

Okuma durumu: ✔ = tam metin okundu ve sayı çıkarıldı · ◐ = kısmen (özet/tablo) ·
○ = yalnız arama sonucundan referans

### Makaleler

1. ✔ *TURTLMap: Real-time Localization and Dense Mapping of Low-texture Underwater Environments with a Low-cost Unmanned Underwater Vehicle*, arXiv:2408.01569v2 (9 Eki 2024) — https://arxiv.org/pdf/2408.01569 · **Tablo I–IV tamamı çıkarıldı**
2. ◐ Xu, Z., Zhang, S., Wang, S., *AQUA-SLAM: Tightly-Coupled Underwater Acoustic-Visual-Inertial SLAM with Sensor Calibration*, arXiv:2503.11420 (14 Mar 2025) — https://arxiv.org/html/2503.11420 · Tablo III–V çıkarıldı (orta bölüm özetten, **PDF'le teyit gerekir**)
3. ◐ Schwidder, G., Widhalm, D., Sattar, J., *Towards Effective Visual-Inertial SLAM with Passive-Only Sensors for Low-Cost Autonomous Underwater Vehicles*, arXiv:2609.21015v1 (17 Eyl 2026) — https://arxiv.org/html/2609.21015v1 · Tablo II çıkarıldı
4. ◐ Ferrera, M., Moras, J., Trouvé-Peloux, P., Creuze, V., *Real-time Monocular Visual Odometry for Turbid and Dynamic Underwater Environments*, Sensors 2019, arXiv:1806.05842 — https://arxiv.org/html/1806.05842v3 · Tablo 1–2 çıkarıldı (**sütun sırası çıkarım, teyit gerekir**)
5. ✔ Jordt-Sedlazeck, A., Koch, R., *Refractive Calibration of Underwater Cameras*, ECCV — https://www.geomar.de/fileadmin/personal/fb2/mg/ajordt/finalEccv.pdf · **(0,25, 0,45, 0,48) mm vs (8,08, 10,96, 22,46) mm; 300 mm üçgenleme hatası; Tablo 1**
6. ◐ Sedlazeck, A., Koch, R., *Calibration of Housing Parameters for Underwater Stereo-Camera Rigs*, BMVC 2011, bildiri 118 — https://bmva-archive.org.uk/bmvc/2011/proceedings/paper118/paper118.pdf · metin okundu, **sayılar yalnız grafiklerde**; gerçek arayüz mesafesi 20 mm, ~2° eğim, optimizasyon 5 dk–3 saat
7. ✔ Seegräber, F., She, M., Woelk, F., Köser, K., *A Calibration Tool for Refractive Underwater Vision*, arXiv:2405.18018v1 (28 May 2024) — https://arxiv.org/html/2405.18018v1 · **Tablo I–II tamamı**; araç: https://cau-git.rz.uni-kiel.de/inf-ag-koeser/calibmar
8. ✔ Blandin, J. ve ark., *Development of a Resident AUV for Scientific Observation*, OCEANS 2025 Brest, doi:10.1109/OCEANS58557.2025.11104752 — https://archimer.ifremer.fr/doc/00971/108319/ · tam metin okundu; **niceliksel navigasyon hatası yok**, yanaşma 220 deneme %97
9. ◐ *Underwater Robotic Simulators Review for Autonomous System Development*, arXiv:2504.06245v1 (8 Nis 2025) — https://discovery.ucl.ac.uk/id/eprint/10214438/1/2504.06245v1.pdf · metin okundu, **Tablo I–II iki sütunlu düzende bozuldu**
10. ◐ *Onboard Vision and MPC Navigation for Underwater Robots: An Open BlueROV2 Platform*, arXiv:2609.38511v1 (29 Eyl 2026) — https://arxiv.org/pdf/2609.38511 · donanım ve kalibrasyon kısmı okundu (Orin NX 8 GB + RealSense D435i, akrilik arkasında yeniden kalibrasyon)
11. ○ Yu, L. ve ark., *Observability Degree-Based AUV Single Beacon Navigation Trajectory Optimization with Range-Only Measurements*, Complexity 2018:4056870 — https://onlinelibrary.wiley.com/doi/10.1155/2018/4056870
12. ○ *An Observability Metric for Underwater Vehicle Localization Using Range Measurements*, Sensors 13:16191 (2013) — https://scispace.com/pdf/an-observability-metric-for-underwater-vehicle-localization-166c3psz1t.pdf
13. ○ Olson, E. ve ark., *Robust Range-Only Beacon Localization*, AUV 2004 — https://april.eecs.umich.edu/pdfs/olson2004auv.pdf · beacon hataları 1,85–2,89 m
14. ○ *Underwater Optical Imaging for Automotive Wading*, Sensors 18(12):4476 — https://doi.org/10.3390/s18124476 · **NTU–Secchi–menzil tablosu**
15. ○ *Confined Space Underwater Positioning Using Collaborative Robots*, arXiv:2510.27151 · AprilTag 3,74 NTU'da düşüyor
16. ○ *Laboratory-based assessment of the Underwater Laser Scanner ULi*, ISPRS Archives XLVIII-2-W10-2025:123 — https://isprs-archives.copernicus.org/articles/XLVIII-2-W10-2025/123/2025/
17. ○ Nocerino, E., Menna, F., *Underwater Calibration of Dome Port Pressure Housings* — https://pdfs.semanticscholar.org/7ad4/11bef792ccae20576ec7cdd52387dc434539.pdf
18. ○ *Geometric and Optic Characterization of a Hemispherical Dome Port for Underwater Photogrammetry*, Sensors 16(1):48
19. ○ She, M. ve ark., *Refractive Geometry for Underwater Domes*, arXiv:2108.06575
20. ○ *Development and testing of a navigation solution for AUVs based on stereo vision*, Ocean Engineering 2023, S0029801823011411 — Unipi açık erişim kopyası **indirilemedi (engellendi)**; arama özetine göre VIO hatası 0,023 · **cevapsız**
21. ○ *Visual-based Navigation Strategy for AUVs in Monitoring Scenarios*, IFAC-PapersOnLine, S2405896322025022 — **ScienceDirect 403 verdi**, tam metin alınamadı · **cevapsız**
22. ○ *Terrain Aided Navigation for Long Range AUV Operations at Arctic Latitudes* — https://nora.nerc.ac.uk/id/eprint/516732/
23. ○ *Terrain-Aided Navigation for Long-Range AUVs in Dynamic Under-Mapped Environments* — https://eprints.soton.ac.uk/445766/
24. ○ US8437979B2, *Smart tether system for underwater navigation and cable shape measurement* — https://patents.google.com/patent/US8437979B2/en · **0,5–1,5 m veya kablo boyunun %2–5'i**
25. ○ US5379034, *Apparatus and method of radio communication from a submerged underwater vehicle* — https://patents.justia.com/patent/5379034
26. ○ URI yüksek lisans tezi (2019), yüzey şamandıralı yüzücü — https://pdfs.semanticscholar.org/4c80/e789607c558ccf798279bd2761305331791b.pdf
27. ○ *Robust Model-Aided Inertial Localization for AUVs*, arXiv:1805.08011 · 1 km'den sonra GPS gerçeğine göre fark **kat edilen yolun %0,5'i içinde** (bağlantısız araç)

### Ürün ve üretici dokümanları (hepsi 2026-12-24'te okundu)

28. ✔ Cerulean Sonar, **Tracker 650 genel özellikler** — https://docs.ceruleansonar.com/c/tracker-650/technical-details/general-specifications.md
29. ✔ Cerulean Sonar, **Tracker 650 Expectations** (435 m göl testi) — https://docs.ceruleansonar.com/c/tracker-650/getting-started/expectations.md
30. ✔ Cerulean Sonar, **Tracker 650 fiyatı 2.990 USD** (SKU Tracker-DVL-650, stokta) — https://ceruleansonar.com/product/tracker-650-cmp/
31. ✔ Cerulean Sonar, **DVL-75 genel özellikler** — https://docs.ceruleansonar.com/c/dvl-75/dvl-75/general-specifications
32. ✔ Cerulean Sonar 2026 broşürü (Omniscan 3D 7.990 USD, Omniscan 450 SS 2.590 USD, Surveyor 240 MBES 4.990 USD, **ROV Locator MK V 4.790 USD**) — https://www.unmannedsystemstechnology.com/wp-content/uploads/2026/06/Cerulean-Sonar-Brochure.pdf
33. ✔ Water Linked, **Underwater GPS G2 Introduction / Antenna / Locator-A1 / sistem kurulumu** — https://docs.waterlinked.com/underwater-gps/introduction/ · https://docs.waterlinked.com/underwater-gps/antenna/ · https://docs.waterlinked.com/underwater-gps/locators/locator-a1/
34. ✔ Water Linked mağaza: Standard Kit 10.520 USD / Topside 5.030 USD / Locator-A1 580 USD / Locator-U1 2.670 USD (hepsi "Not Available For Sale") — https://waterlinked.com/shop/underwater-gps-g2-standard-kit-132
35. ◐ Water Linked **DVL A50** (±%1,01 / ±%0,1, 170 g / 105 g, 4 W / 35 W tepe, 0,05–50 m, 3,75 m/s, 0,1 mm/s) — https://www.waterlinked.com/shop/dvl-a50-1248 · https://docs.waterlinked.com/dvl/overview/ (A100 "2026 Ç4")
36. ◐ Nortek **Nucleus1000** (535/295 g, 4 W, 0,1–50 m, ±%0,3 / ±%1,01, 2 Hz, AHRS 0,35°) — https://www.nortekgroup.com/news/nucleus1000-dvl-that-extends-underwater-navigation-capabilities
37. ◐ Teledyne RDI **Wayfinder** (10×10×7 cm, 0,85/0,51 kg, 0,5–60 m, ±%1,15, 16 Hz, 200 m) — https://www.teledynemarine.com/en-us/products/SiteAssets/RD%20Instruments/Wayfinder_DVL_Guide.pdf
38. ✔ Blue Robotics **Ping Sonar** (460 USD, 100 m, **25° huzme**, min 0,3 m, **menzil çözünürlüğü %0,5**, 300 m, 4,5–5,5 V) — https://bluerobotics.com/store/sonars/echosounders/ping-sonar-r2-rp/
39. ○ Blue Robotics **Ping360** (2.850 USD, 50 m, 300 m) — https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/
40. ✔ ArduSub **DVL Integration** (arşiv; `VISION_POSITION_DELTA`, parametre listesi, BETA uyarısı) — http://www.ardusub.com/developers/dvl-integration.html
41. ○ ArduPilot **EKF Source Selection and Switching** (`EK3_SRCx_*`, ExternalNav = 6, `EK3_SRC_OPTIONS`) — https://ardupilot.org/copter/docs/common-ekf-sources.html
42. ○ ArduSub **tam parametre listesi** — https://ardupilot.org/sub/docs/parameters.html
43. ○ Blue Robotics, **Integrating a Water Linked DVL on the BlueROV2** (ArduSub ≥4.1.0, BlueOS eklentisi) — https://bluerobotics.com/learn/dvl-a50-integration/
44. ○ Water Linked, **DVL with UGPS for BlueROV2** (DVL'nin iç ölü hesabı kullanılmıyor; UGPS ile sürüklenme telafisi) — https://docs.waterlinked.com/dvl/bluerov-integration-dvl-ugps/
45. ○ Blue Robotics forumu, *Failing to run auto mission with UGPS2* (4 m salınım, GPS kapatılınca çalışıyor) — https://discuss.bluerobotics.com/t/failing-to-run-auto-mission-with-ugps2/16990
46. ○ Blue Robotics forumu, *DVL-A50 Accuracy* (LTA'nın anlamı: hız eşleşmesi, konum hatası değil) — https://discuss.bluerobotics.com/t/dvl-a50-accuracy/14873
47. ○ Blue Robotics forumu, *Stereo Camera bluerov2* (ZED + TX2, kubbe önerisi) — https://discuss.bluerobotics.com/t/stereo-camera-bluerov2/16507
48. ○ Blue Robotics forumu, *BlueROV2 with visual navigation system* (ZED mini + TX1 + ORB-SLAM2, VGA ~10 fps) — https://discuss.bluerobotics.com/t/bluerov2-with-visual-navigation-system/5215
49. ○ Stereolabs forumu, *Recommended Jetson model for 2× ZED 2i* ve *Maximum number of supported USB cameras on ZED Box Orin NX 16GB* — https://community.stereolabs.com/t/recommended-jetson-model-for-2x-zed-2i-real-time-depth-and-tracking/11487 · https://community.stereolabs.com/t/maximum-number-of-supported-usb-cameras-on-zed-box-jetson-orin-nx-16gb/10065
50. ○ Stereolabs, **ZED Box 2 teknik özellikler** (Orin NX, 2× USB 3.1 Gen 1) — https://docs.stereolabs.com/docs/products/embedded/zed-box-series/zed-box-2/specifications
51. ○ Stereolabs, **ZED 2i veri sayfası** — https://www.mouser.com/datasheet/2/1520/StereoLabs_ZED_2i_Datasheet-3401402.pdf
52. ✔ u-blox **ZED-F9P Product Summary** UBX-17005151 (soğuk 24 s, yardımlı 2 s, yeniden yakalama 2 s, RTK yakınsama <10 s) — https://incremental-content.u-blox.com/sites/default/files/ZED-F9P_ProductSummary_UBX-17005151.pdf
53. ○ i2s blog, *Underwater Inspection in Turbid Waters* (liman 4–8 NTU, görüş ~50 cm; **ticari kaynak, ihtiyatla**) — https://blog.i2s.fr/en/underwater-inspection-in-turbid-waters-measuring-visibility-to-operate-more-effectively/
54. ○ Zenodo, *Raw underwater stereo imagery and camera calibration, OBSEA demo site*, 2026-05-19 (7,7 mm cam n=1,492, deniz suyu n=1,34) — https://zenodo.org/records/23533118
55. ○ cougars-auv/coug_visual_dvl, "Visual DVL" dönem projesi (RMSE karşılaştırması **henüz yok**) — https://github.com/cougars-auv/coug_visual_dvl

### Taranıp niceliksel değer vermediği için derine inilmeyenler

56. ○ DIVO: *Continuous-time DVL-Inertial-Visual Odometry*, arXiv:2607.04615
57. ○ Rahman, S. ve ark., *SVIn2*, IJRR 2022 — ORB-SLAM3 su altı dizilerinin çoğunda takibi kaybediyor
58. ○ *Benchmarking VIO in Subterranean Environments*, arXiv:2609.18628 — OpenVINS ivmeölçer yanlılığı/gürültüsü nominalin ~2,5 katını aşınca ıraksıyor
59. ○ *An Online Self-calibrating Refractive Camera Model with Application to Underwater Odometry*, arXiv:2310.16658
60. ○ *AI-Aided Advancements in AUV Navigation*, arXiv:2605.04672
61. ○ RaD-VIO, arXiv:1810.08704 (menzil destekli aşağı bakan VIO)
62. ○ *InsSo3D*, arXiv:2601.05805 · *VISO*, arXiv:2601.01144 · *APVI-SLAM*, arXiv:2607.06222

---

## 7. Hâlâ cevapsız sorular

1. **Cerulean ROV Locator MK V'in teknik özellikleri.** 4.790 USD ile UGPS G2'nin yarı
   fiyatında ve 300 m menzil veriyor; menzil/kerteriz doğruluğu, güç, ağırlık ve topside
   montajı bu taramada bulunamadı. **Water Linked kararı verilmeden önce sorulmalı.**
2. **Water Linked UGPS G2 gerçekten satılıyor mu.** Dört ürün sayfası da "Not Available For
   Sale" işaretli. Teklif istenmeli.
3. **Cerulean DVL-75 hâlâ üretimde mi.** 2026 broşüründe yok, dokümanı 4 yıl eski.
4. **Türkiye'de yetkili dağıtıcı, gümrük süresi, ihracat kontrol evrağı.** Hiçbir Türk
   bayi bulunamadı. Standart (±%1,01) sürümler kontrol dışı ama teslim süresi bilinmiyor.
5. **Teledyne Wayfinder ve Nortek Nucleus1000 fiyatları.** Hiçbir kaynakta yayınlanmıyor.
6. **ZED 2i'nin su altındaki pozisyon takibi başarımı.** Üreticiden hiçbir rakam yok,
   ZED X için verilen rakamlar havada. **Kendi havuz testimizden başka veri kaynağı yok.**
7. **Aydınlatmanın geri saçılma cezası, nicel olarak.** "Işığı yana koy" biliniyor ama
   "menzil şu kadar düşer" rakamı yok.
8. **Jetson modelinin kendisi.** Orin NX varsayımı doğrulanmadı. Orin Nano ile Orin NX
   arasındaki fark iki ZED kararını değiştirir (TURTLMap Orin **Nano** ile tek ZED mini
   koşturuyor; arXiv 2609.21015 Orin **NX 16 GB**'ta derinlik haritasının %77 kaynak
   yediğini söylüyor).
9. **Liman/koy suyunun gerçek görüş mesafesi.** Yarışma yeri ve deniz derinliği
   (Madde 4.3.1) henüz duyurulmadı. Literatürden 0,5–2 m aralığı çıkıyor ama **ölçüm
   şart**; en ucuz ölçüm bir Secchi diski ve bir dalış.
10. **İki IFAC/Elsevier makalesi** (kaynakça 20 ve 21) paywall/403 nedeniyle okunamadı.
    Optik akış + irtifa yolunun tek doğrudan niceliksel kaynağı bunlardı. Kurum erişimi
    ya da yazar kopyası gerekiyor.
11. **AQUA-SLAM ve UW-VO tablolarının PDF teyidi.** Her iki tablo da kısmen model özetinden
    geldi; sütun eşleşmesi çıkarımdır. Sayılar kullanılmadan önce PDF'ten doğrulanmalı.

---

## 8. Faz 1b — DVL'siz mimari, satın alma olmadan

**Karar girdisi.** DVL alınmayacak (bütçe mekanik/güç/yapıda açık veriyor). Tracker 650,
A50, UGPS G2 masadan kalktı. §1 ve §2'nin "önerilen yol" satırı bu yüzden **geçersizdir**;
yerine bu bölümün sonundaki tablo geçer. Elde olanlar: 2 × ZED 2i, Ping Sonar, Bar30,
Holybro H-RTK F9P, CUAV Pixhawk V6X IMU + manyetometre, Jetson, ve şartnamece zorunlu
≥50 m kablo (Madde 7.2.2).

**Sınanan mimari.** Katman 1 mutlak konum (kabloya bağlı kendi yapımı yüzey şamandırası,
F9P), Katman 2 modele dayalı ölü hesap (itkiden suya göre hız + akıntı filtre durumu),
Katman 3 optik akış (SLAM değil; Ping irtifasıyla ölçeklenir, 0,5–2 m irtifada),
Katman 4 kerteriz disiplini.

**Bölümün özeti üç cümlede.** Katman 1 ve Katman 4 ayakta; Katman 2 beklenenden **çok daha
zayıf** (modele dayalı ölü hesap literatürde FOG IMU ile 1000 s'de 21,5 m veriyor), Katman 4'ün
"şamandıra izinden kerteriz sapması" ayağı ise **çürütüldü** (düz hatta gözlenemez).
Buna karşılık taranmamış bir kaynak, kerteriz kalibrasyonunun ölü hesap hatasını
%10'dan %0,5'e indirdiğini MEMS IMU ile saha verisinde gösteriyor — bu, bu turun en büyük
ve bedava kazancıdır. Sonuç: 4 m kabul yarıçapı **yalnız kablo açısı ölçülürse ve kablo
100 m'yi geçmezse** tutulabilir.

---

### 8.1 Boşluk 1 — Modele dayalı atalet seyri (model-aided INS)

**En önemli sayı, DFKI FlatFish, arXiv:1805.08011 Tablo II.** 600 s yüzey ilklemesi,
ardından **1000 s veri kesintisi** (GPS yok):

| Filtrede kullanılan ölçümler | Kestirilen belirsizlik (1000 s, 2σ) | Gerçek konuma fark (1000 s) |
|---|---|---|
| Atalet + ADCP | 50,9 m | **22,0 m** |
| Atalet + model | 45,7 m | **21,5 m** |
| Atalet + model + ADCP | 32,3 m | **16,1 m** |

IMU: **KVH 1750 fiber optik** (makalenin kendi ifadesiyle >10 k USD sınıfı, seyir sınıfı
>100 k USD değil). Model: 6 serbestlik dereceli katı cisim, τ = M ν̇ + C(ν)ν + D(ν)ν + g(R),
sönüm D(ν) = D_l ν + |ν|ᵀ D_q ν; yalnız **x, y, yaw** terimleri kestiriliyor, roll/pitch
kararlı varsayılıyor, hızlar <1,5 m/s. Parametreler ön sistem tanımlamasıyla ilkleniyor,
sonra filtre durumu oluyor. 100 Hz tümlev, 14× gerçek zaman.

Bu, hesapladığımız 600 s'lik göreve ölçeklenince (kendi hesabım, hata ∝ t ile ∝ t^1,5
arasında): **10–13 m**. Pixhawk V6X MEMS IMU'suyla **daha kötü**. 4 m kabul yarıçapı
Katman 2 ile tek başına **tutulamaz** — Katman 2 yalnız sabitlemeler arasını köprüler.

> `Değiştirir: uwsim/autonomy/nav.py -> velocity_from_thrust` — çözüm su cinsinden hız
> veriyor; yer cinsine çevirmek için akıntı durumu şart. Yalnız suya göre hız ölçülürken
> akıntı **gözlenemez**: akıntı hızı ile SINS hız hatası eşleşiktir.

**Meşhur "%0,5" rakamının gerçeği.** Aynı makale, 5 kez tekrarlanan 50 m kenarlı kare,
~1 saat, 10 m derinlik için "1 km yol sonunda yatay konum farkı 5 metre içinde (yol
alınan mesafenin %0,5'i)" diyor. Ama: (a) bu ölçülmüş hata değil bir **sınır**; (b) yalnız
yatay; (c) tek koşu; (d) **ilk 20 dakika GPS entegre edilmiş**; (e) "GPS gerçek konumu"
aykırı değerler içeriyor; (f) araçta koşan duruş filtresi sürüklenmeden ve ilk kerteriz
hatasından habersizmiş. Yani §8.1'in ilk tablosu dürüst sayı, %0,5 ise en iyi hâl.

**Akıntının durum olarak modellenmesi.** DFKI: iki yatay akıntı durumu (araçta ve ADCP
menzilinin ucunda), derinlikte doğrusal ara değer; **birinci dereceden Gauss-Markov**,
ḃ = −(1/τ_b)(b − b₀) + ν_b, σ_b = √(2 f σ_bdrift² / τ_b); zaman sabiti **akıntı için ~1 saat**,
sapma için ~yarım saat. Dikey akıntı kestirilmiyor. Süreç gürültüsü araç hızıyla ölçekleniyor.
ADCP yokken akıntı, **model tabanlı hız ile DVL hızı farkından** kestiriliyor — yani
bağımsız ikinci bir hız kaynağı olmadan akıntı çözülemiyor; bizim durumumuzda o ikinci
kaynak ya optik akış ya da şamandıra sabitlemesidir.

NPS SANS III (küçük AUV, GPS/INS): suya göre hız, akıntı ve GPS sapması **renkli gürültü
durumları**, akıntı zaman sabitleri saatler mertebesinde; yer hızı = suya göre hız + akıntı.
"GPS fix alınır alınmaz filtre konum ve akıntı kestirimlerini güncelledi"; tezgâh
denemesinde kuzey akıntısı ~20 saniyede −10,0 ft/s'ye yakınsadı, doğu akıntısı sıfırda
kaldı. DGPS hiç kullanılmayan koşuda referansa göre hata 15 ft'ten az.

> `Değiştirir: uwsim/autonomy/eskf.py -> eskf_config_from_sensors` — akıntı için iki yatay
> Gauss-Markov durumu (τ ≈ 3600 s), sapma için τ ≈ 1800 s. Süreç gürültüsü araç hızıyla
> ölçeklenmeli.

> `Değiştirir: uwsim/autonomy/nav.py -> REJECT_CHANNELS` — `model` kanalı zaten var; akıntı
> durumu eklenince reddedilen model ölçümlerinin sayımı akıntı yakınsamasının göstergesi olur.

**Kablonun modele maliyeti.** DFKI açıkça yazıyor: fiber optik kablo "modellenmemiş bir hata
kaynağı", sürüklemesi "aracın gittiği yöne göre değişen, modellenmemiş ama kestirilen bir
sürükleme" olarak görülüyor ve **parametre değerlerinde ~%20 belirsizlik** bırakıyor.
Bizim kablomuz ≥50 m ve zorunlu — yani bu %20 bizde de var, muhtemelen daha fazla.

> `Değiştirir: configs/fields/teknofest_2027.yaml -> (yeni) model_param_uncertainty: 0.20`
> — kablo yüzünden hidrodinamik parametrelerde kalıcı %20 belirsizlik.

**Doğrulanamayan iddia.** "Düşük maliyetli AUV filosu" çalışmasının "**aşırı yüksek akıntıda
bile yol alınan mesafenin %6'sının altında**" iddiası tam metinle teyit **edilemedi**:
ResearchGate 403, Semantic Scholar 403, Google Scholar yönlendirmesi. 300 m'de 18 m demek
olurdu. Gavia AUV model tabanlı gözlemci makalesinin konumu da aynı yönde: model destekli
INS, DVL destekliden daha az kesin, desteksiz INS'ten daha doğru.

---

### 8.2 Boşluk 5 — Kerteriz: bu turun en büyük kazancı, ama şamandıra izinden değil

**Şamandıra izinden kerteriz sapması kestirimi ÇÜRÜTÜLDÜ.** Üç bağımsız bulgu:

1. Tren SINS/GNSS gözlenebilirlik çalışması: kerteriz açısı **düz hat parçalarında
   gözlenemez**; kerteriz jiro sapması sabit hızlı düz harekette gözlenemez. Çözüm olarak
   yan kaymayı uydu hız kerterizine hizalamak öneriliyor.
2. Manyetometre **rotayı değil kerterizi** ölçer. GPS hızıyla kalibre edilirse yan kayma
   (sideslip) sapma kestirimine karışır; filtre rota ölçümünü izleyecek biçimde ayarlanırsa
   sapma kestirimi **gitgide yanlışlaşır**.
3. PX4 #28860: elle döndürülmeden önce GNSS kerterizinden 3° sapan manyetometre, çift
   düzeltmeden sonra **36°** sapıyor.

Deniz literatürü de bu terimleri ayırmıyor: bir yol izleme makalesi "yalnız gerçek yan kayma
açısını değil **manyetik pusula geri beslemesindeki sapmayı da** içeren genelleştirilmiş yan
kayma"yı tek bilinmeyen olarak uyarlamalı görüş hattı yasasıyla telafi ediyor (düz yollarda
klasik yol izlemeye göre %78,3 doğruluk kazancı). Yani: aracın düz koştuğu anda şamandıra
rotası ile manyetometre kerterizi arasındaki fark **sapma değil, sapma + yan kaymadır** ve
ayrılamaz. Bu ayağı mimariden çıkarın.

**Yerine geçen, çok daha güçlü bulgu — MAGYC (arXiv:2412.09690 + 2410.13827).**
Açısal hızlardan tam manyetometre (sert + yumuşak demir) ve jiro sapması kestirimi,
**çarpan grafı** (factor graph) ile. Saha verisi: MBARI ROV *Doc Ricketts*, 2014 Monterey
Körfezi, **VN-100 MEMS IMU, 80 Hz** — bizim sınıfımız, FOG değil.

| Ölçüt | Önce (ham) | MAGYC sonrası |
|---|---|---|
| Kerteriz hatası standart sapması (deniz tabanı haritalama seferi) | **6,21°** | **0,57°** |
| Ölü hesap konum hatası (makale özeti, doğrudan) | **%10** | **%0,5** |
| XY hatası, EXP2-14 (1.395 m yol) | **137 m** | **<2,85 m** |
| XY hatası, EXP2-24 (1.638 m yol) | — | **<4,68 m** (%0,29) |

§2.1'deki kendi tablomuzla birleştirince (yanal hata ≈ 300 m × sin θ): **6,21° → 32 m,
0,57° → 3,0 m**. Tek bir kalibrasyon yordamı 300 m'lik bacakta on kat kazandırıyor ve
**bedava**.

Benzetim karşılaştırması (2410.13827 Tablo I, kerteriz RMSE °, hareket aralığı
geniş/orta/dar = WAM/MAM/LAM):

| Yöntem | WAM | MAM | LAM |
|---|---|---|---|
| Ham | 28,864 | 28,864 | 28,864 |
| MAGYC-BFG (çevrim dışı) | 2,659 | 2,735 | 3,812 |
| MAGYC-IFG (çevrim içi) | 2,654 | 2,791 | 3,528 |
| TWOSTEP | 2,518 | yok | yok |
| **Ellipsoid Fit** | **18,232** | **16,235** | **50,842** |
| MagFactor3 | 15,915 | 16,917 | 14,431 |

**Bu tablonun bizi ilgilendiren satırı Ellipsoid Fit'tir.** Sekiz-çizme / elipsoit uydurma
bizim planladığımız kalibrasyondur ve dar hareket aralığında (LAM: roll ±180°, pitch ±15°,
kerteriz ±90°) **ham veriden bile kötü** sonuç veriyor: 50,842° > 28,864°. Nozullu, 14 kg,
8 iticili bir araçla sahada yapılabilecek hareket LAM'a yakındır.

Girdi: yalnız 3 eksen manyetometre + 3 eksen jiro açısal hızı. **Yerel manyetik alanı ya da
duruşu bilmek gerekmiyor.** Gerekli hareket: "bir dizi 360° kerteriz dönüşü", pitch/roll ~5°
salınım. Yakınsama: MAGYC-IFG gerçek zamanlı, verinin **%40'ından** sonra sabit; 2412 özeti
yumuşak demir ~%14, sert demir ~%10, jiro sapması ~%6 örnek diyor. Hesap: MAGYC-IFG çevrim
içi **~185 ms / ortalama penceresi** (1 s aralığın ~%93'ü), MAGYC-BFG çevrim dışı 34,7–55,7 s;
Python 3.10 + GTSAM RISE çözücü. (Eşlik eden makale BFG için 0,3–0,8 s diyor — **çelişki,
teyit gerekiyor.**)

**Önemli sınır:** her iki makale de sapmaları **sabit** varsayıyor ve **itici akımının
dinamik manyetik bozulmasını modellemiyor**. Bizim `mag.current_coupling` alanımız
(2,0 / 1,0 / −1,5 nT/N) tam olarak o etkidir ve MAGYC onu çözmez. İtici akımı eşleşmesi
ayrı ölçülüp ileri beslenmek zorunda.

> `Değiştirir: configs/sensors/auv_2027_akis.yaml -> sensors.mag.hard_iron` — kalibrasyon
> artığı 300/−150/200 nT yerine MAGYC sonrası artık; kerteriz hatası 6,21° → 0,57°
> senaryosunu iki uçta sınamak için iki profil gerekir.

> `Değiştirir: configs/sensors/auv_2027_akis.yaml -> sensors.mag.current_coupling` — MAGYC
> bunu çözmüyor; itki komutundan ileri beslemeli düzeltme sınanmalı, kalıntı buraya girer.

> `Değiştirir: uwsim/verify/report.py -> (yeni) heading_bias_sweep` — 0,57° / 2,66° / 6,21°
> üç noktasında 300 m yanal hata raporu; §2.1 tablosunun koşulabilir hâli.

---

### 8.3 Boşluk 2 — Optik akış: paywall boşluğu kapandı

**Faz 1'in 20/21 numaralı okunamayan kaynaklarının sayısı bulundu.** *Visual-based Navigation
Strategy for Autonomous Underwater Vehicles in Monitoring Scenarios*: tek kameralı görsel
odometri, hareket kestiriminde **homografi ↔ epipolar model arasında geçiş**, ölçek
belirsizliğini **irtifa ölçümüyle** çözüyor, bir EKF görsel hızı duruş ve derinlikle
kaynaştırıyor. Zeno AUV gerçek verisi (aşağı bakan kamera + DVL + AHRS + derinlik):
**166 m referans yörüngede en büyük mutlak hata 2,16 m = %1,30**.

Faz 1'den UW-VO: %0,78–0,89 öteleme sürüklenmesi. Birleştirince 300 m'lik bacakta
**2,3–3,9 m** beklenir. Tek başına 4 m yarıçapı zor tutar, ama Katman 2'nin 10–13 m'sinin
**üçte biri** demektir; akış, Katman 2'yi değiştirmez, ona hız ölçümü verir.

**Gürültünün irtifaya bağımlılığı (kendi türetmem, kaynak bulunamadı).**
σ_v = (σ_px / f) · h · fps. σ_px = 0,2 px (KLT alt piksel), f = 525 px (ZED 2i HD720),
15 Hz → **k ≈ 0,006 s⁻¹**, yani h = 2 m'de σ_v ≈ 0,011 m/s. Bu **küçüktür**. Dolayısıyla
akışın hatası gürültüden değil **ölçekten** gelir: irtifa hatası ve kamera kalibrasyonu.
Ping Sonar'ın menzil çözünürlüğü menzilin %0,5'i (Faz 1) → irtifadan gelen ölçek hatası
yalnız 0,005. Kalibrasyondan gelen ise 0,075 (su altı perspektif) ya da 0,33 (havada
kalibre). **Darboğaz kamera kalibrasyonudur, iskandil değil.**

> `Değiştirir: configs/sensors/auv_2027_vio.yaml -> sensors.vio.sigma_v_per_meter` —
> `[0.0, 0.0, 0.0]` yerine `[0.006, 0.006, 0.0]`; "stereo ölçek tabandan gelir, irtifaya
> bağlı değil" notu **optik akış kipinde geçersiz**, ölçek irtifadan gelir.

> `Değiştirir: configs/sensors/auv_2027_vio.yaml -> sensors.vio.scale_error` — üç kademe:
> 0,005 (dome + suda kalibre), 0,075 (düz pencere + suda perspektif kalibrasyonu),
> 0,33 (havada kalibre, `auv_2027_vio_kalibresiz.yaml`'de zaten var).

> `Değiştirir: configs/sensors/auv_2027_vio.yaml -> sensors.vio.max_altitude` — 4,0 m
> yalnız görüş sınırı değil, akış kipinin üst sınırı da: 2,0 m. Üstünde ölçek hatası
> doğrusal büyür.

**PMW3901 su altında: kanıt yok.** 95 Hz, 19200 baud UART, PX4/ArduPilot uyumlu, kaldırılan
CX-OF ile aynı veri biçimi, çalışma aralığı ~80 mm–sonsuz, Holybro/Pimoroni'de ~30–40 USD.
Blue Robotics forumunda tam bu soruyu soran bir başlık var ("Optical Flow for ROV 2D
Trajectory Mapping", DVL/sonar yerine derinlik sensörüyle ölçekleme planlıyor) ve
**tek yanıt almamış**. Sensör hava için tasarlandı; su–mercek arayüzü odağı ve optik
geometriyi değiştirir. ArduPilot tarafında FLOWHOLD menzil ölçeri olmadan konum tutabiliyor
ama ArduSub'ın derinlikten türetilmiş irtifayı bu yola verdiğini doğrulayan kaynak yok.
**Deney maddesi, plan maddesi değil.**

**Jetson'da KLT hızı: doğrudan ölçüm bulunamadı.** NVIDIA forumu: VPI seyrek akış Orin'de
`cv::cudaSparsePyrLkOpticalFlow()` ve `cv::calcOpticalFlowPyrLK()`'den **daha büyük hata**
veriyor. NVIDIA blogu: piramitsel Lucas-Kanade masaüstü GPU'da bile kare başına 20 ms'nin
epey üstünde ve düşük doğruluklu akış vektörleri veriyor. Orin'de yoğun akış OFA donanımını
kullanıyor ve düşük saat yüzünden masaüstünden yavaş. Bir kullanıcı CUDA seyrek akışı
RTX 3070 Ti'de CPU'dan **yavaş** bulmuş. Faz 1'den UW-VO: i5-5200'de 250 özellikle
25 ms/kare, yeni anahtar karede 35 ms, 30 Hz'e kadar. Yani **CPU'da 15 Hz gerçekçi,
GPU hızlanması garanti değil** — ölçülmeli.

---

### 8.4 Boşluk 4 — Dome: ZED 2i 4" dome'a GEOMETRİK OLARAK SIĞMIYOR

**ZED 2i:** 175,25 × 30,25 × 43,10 mm, **taban (baseline) 120 mm**, 230 g.
**Blue Robotics 4" dome iç yarıçapı:** 43,5 ± 0,1 mm (polikarbonat, 500 m) /
44,0 ± 0,1 mm (alüminyum halkalı, 1000 m) → **iç çap 87–88 mm**. Enjeksiyon kalıplı akrilik,
ABS flanş; üretici 150 m'de sorunsuz test ettiğini söylüyor.

**120 mm taban > 88 mm dome iç çapı.** Tek bir 4" dome ZED 2i'nin iki merceğini birden
kapatamaz. İki seçenek kalıyor: (a) **mercek başına bir dome** — ama o zaman her merceğin
optik merkezi kendi dome'unun eğrilik merkezine ayrı ayrı hizalanmak zorunda, yani iki
bağımsız hizalama hatası; (b) daha büyük bir dome (BR kataloğu 2"–8" serisini kapsıyor).

Fiyat: 4" polikarbonat dome **42,00 USD** (RobotShop, BR-100495, 500 m, "On Demand" —
stokta tutulmuyor, tedarikçi siparişiyle geliyor, kargo hariç; tarih 2026-12-24).
Blue Robotics kataloğu 2"–8" kapak ve dome için **16,00–110,00 USD** aralığı veriyor.
İki dome ≈ 84 USD. **500 USD sınırının çok altında.**

Blue Robotics forumundan iki deneyim: bir kullanıcı ZED'i Jetson TX2 ile 4" silindirik
muhafazada su altı haritalama için kullanmış; Kennesaw State AUV takımı ZED + Logitech
kamerayı aynı 4" muhafazaya koymuş. Silindirik tüp arkasından bakmak üzerine iki karşıt
görüş var: biri "eğri akrilikteki bozulma yüzünden kalibrasyon zor, **her kamera için bir
dome en iyi çözüm**", diğeri "düz pencereyle çalışmak daha kolay".

**Ücretsiz alternatif ve artık hatası.** Suda satranç tahtasıyla yeniden kalibrasyon.
Faz 1'den (Jordt-Sedlazeck & Koch + calibmar): havada kalibre edip suda kullanmak
≈ `scale_error` **+0,33**; su altı **perspektif** kalibrasyonu ≈ **0,075**; kırılma modeli
< **0,002**. calibmar düz pencere satranç tahtası ‖Er‖ 0,4 mm / ε 0,15°, dome satranç
tahtası ‖Ec‖ 0,9 mm. Yani dome almadan da 0,33 → 0,075 ücretsiz kazanılıyor; 0,075'ten
aşağısı için ya dome ya kırılma modeli gerekiyor.

**İki kameranın ikisi de dome istemez.** Ölçek hatası nesne **tespitini** etkilemez (sınıf
ve piksel kutusu ölçekten bağımsız). İleri bakan tespit kamerası **düz pencerede kalabilir**;
yalnız aşağı bakan akış kamerası dome ister. Bu, maliyeti 42 USD'ye ve hizalama işini tek
merceğe indirir.

> `Değiştirir: configs/sensors/auv_2027_vio.yaml -> sensors.vio.scale_error` (§8.3'teki
> üç kademeyle aynı alan) — dome kararı doğrudan bu alana yazılır.

> `Değiştirir: configs/sensors/auv_2027_vio.yaml -> sensors.vio.position` — `[0.25, 0.0, 0.0]`
> pruva kamerası içindi; aşağı bakan akış kamerası için ayrı bir sensör girdisi gerekir
> (dome merkezi gövde orijninden ofsetli, ω × r terimi değişir).

---

### 8.5 Boşluk 3 — Kablo açısı ölçümü: donanım ve ölçmemenin bedeli

**Referans doğruluk.** US8437979B2 (smart tether): açı + derinlik + boy üçlüsünden
**0,5–1,5 m, ya da kablo boyunun %2–5'i**. Kablo boyunca gömülü duyarga düğümleri derinlik
ve eğim açısı bildiriyor; işlemci derinlik ile yönelim (pusula açısı ve yükselme açısı)
verisini seri hatta veriyor.

**KCF Smart Tether (ticari karşılaştırma).** Güncel satıcı listeleri (Sterling, IROV):
**1,5 m ya da daha iyi**, yerleşim düzenine bağlı. Eski KCF broşürü 5 ft, DND bilgi sayfası
4,5 ft diyor — yani **yeni malzeme daha tutucu**. Düğümler kablonun **içine** gömülü;
ivme, manyetik ve basınç duyargaları (bir listede jiro da); ek tel ya da pil yok, dış
transponder gerekmiyor. Tazeleme broşürde 10–30 Hz, yeni listelerde ~5 Hz. 2009 saha testi
haritalama sınıfı GPS'e karşı yayınlanan özellikler içinde kalmış. Harvey Mudd 2012 tezi
kritik uyarıyı veriyor: ROV mağaraya ilerleyip **daha çok kablo salındıkça doğruluk çok
daha kötüleşti** (uzatma kablosunda düğüm yoktu). **Hiçbir kaynakta fiyat yok** — KCF,
Atlantas Marine ya da VideoRay bayisinden teklif gerekiyor.

**Akademik en yakın iş: Viel, Drupt, Dune, Hugel, *ROV localization based on umbilical angle
measurement*, Ocean Engineering 269 (2023) 113570.** Kabloya **hareketli balast ve
şamandıralar** takarak kabloya düz çizgilerden oluşan öngörülebilir bir şekil veriyor, sonra
**kablo uçlarındaki açılardan** ROV konumunu çözüyor. Üç model öneriliyor; en yalını yalnız
**uç açıları + ROV derinliği** kullanıyor. Açı ölçümü için **kabloya IMU** konuyor. Havuzda
mocap ile doğrulanmış. **Sayıları alınamadı:** hal.science, hal.univ-lorraine.fr ve
hal-obspm.ccsd.cnrs.fr'nin üçü de Anubis bot engeline takıldı (hata kodu
`9e4edb5b6b850c41`), ScienceDirect paywall. Bu, Faz 1b'nin en büyük okunamayan kaynağı.

**Kablo dinamiği için gerçek sayılar: Khanmeh ve ark., Sci Data 2025;13:35.** 23 × 19 × 8 m
havuz, 3,4 milyon litre tuzlu su; BlueROV2 + Newton kıskaç. Kablo: **Fathom ROV Tether,
Ø7,6 mm**, minimum çalışma büküm çapı 75 mm, **eğilme rijitliği 0,54 N·m²**, **eksenel
rijitlik 4,3 × 10⁴ N**; deneylerde salınan en çok kablo ~13 m, ilk 20 m işaretli.
Gerçek konum: Qualisys, 12 kamera, 12 MP, **250 Hz**, doğruluk **~4 mm**; kabloda 50 cm
aralıklı 1,5 cm genişliğinde geri yansıtıcı şeritler. Gerilim: **RFS® 150 XY** iki eksenli
radyal kuvvet sensörü + Tensiotron® TS 621, hassas ağırlıklarla kalibre edilmiş; makara dış
çap 108 mm, dip çap 95 mm, oluk 12 mm. Sarım açısı bağıntısı:
**F_R = 2 F_z sin(α/2) = √(F_x² + F_y²)**; iki dik eksen, sarım açısını bilmeye gerek
kalmadan bileşke gerilim vektörünü veriyor. Kablo **katı cisim olarak modellenmiyor**;
şekil, işaret noktalarının düz çizgilerle birleştirilmesiyle kestiriliyor.

**Ucuz açı düğümü.** Hall + mıknatıs çiftiyle kablo çıkış açısı ölçen hazır bir ürün ya da
makale **bulunamadı**. En aktarılabilir tasarım, su altı sismik kablosunun derinlik kontrol
patentindeki Hall + mıknatıs çifti (iki çıkışın birleştirilmesinden pitch açısı).
Pratik yol, Viel'in yaptığı: kabloya IMU. BNO055 mutlak yönelimi 100 Hz Euler olarak veriyor;
bir ROV forumunda ~20 m için "kısa 5 dakikalık dalışta bir iki derece, saatler boyunca
alt-derece değil" görüşü var — **anekdot, ölçülmüş değer değil**. Potting, su altı açı
doğruluğu ve fiyat üstüne kaynak bulunamadı. İki düğüm ≈ 30–60 USD.

**Açı hiç ölçülmezse ne olur (kendi hesabım).** Yalnız kablo boyu L ve derinlik h bilinirken
yatay uzaklık r = √(L² − h²) **büyüklük** olarak bilinir, **yön** bilinmez. L = 50 m,
h = 3 m → r = 49,9 m. Yön bilinmeden hata ~r kadardır: **yöntem çöker.**
Tek ücretsiz çıkış: **şamandıra aracın arkasından sürüklenir, dolayısıyla azimut aracın kendi
rotasından okunur.** Faz 1'deki URI 2019 tezi bunu destekliyor: şamandıra bir kablo boyu
kadar uzakta olabilir ama ofset "rüzgâr, akıntı ve derinlikçe belirlenen görece tutarlı"
bir ofsettir. Rüzgâr ve akıntı bu izi çarpıttığı ölçüde hata kalır — ve bu çarpıtma
ölçülmemiş durumda.

> `Değiştirir: uwsim/environment/cable.py -> CableParams` — `diameter` 0,008 yerine ölçülen
> 0,0076 (Fathom); `cd_normal` 1,2 kalıyor ama eğilme rijitliği (0,54 N·m²) ve eksenel
> rijitlik (4,3 × 10⁴ N) alanları yok, şekil kestirimi için gerekli.

> `Değiştirir: uwsim/environment/cable.py -> solve_static` — şamandıra ucu modellenmiyor;
> yüzey ucuna sınır koşulu (şamandıra sürüklemesi + rüzgâr) eklenmeli.

> `Değiştirir: configs/fields/teknofest_2027.yaml -> (yeni) buoy_offset_fraction` —
> 0,02 (açı ölçülüyor) / 0,05 (patentin üst ucu) / 1,0 (azimut bilinmiyor) üç senaryo.

---

### 8.6 Boşluk 6 — Kabloyu ve şamandırayı sürüklemenin bedeli

Kendi hesaplarım, F = ½ρC_dAv², ρ = 1025 kg/m³, v = 0,5 m/s:

| Bileşen | C_d | Alan | Kuvvet |
|---|---|---|---|
| Kablo, **teğetsel** (arkadan sürükleniyor), ıslak alan π·0,008·50 = 1,26 m² | 0,02 | 1,26 m² | **3,2 N** |
| Kablo, **dik** (akışa enine yatarsa), 50 × 0,008 = 0,40 m² | 1,2 | 0,40 m² | **61,5 N** |
| Kablo, dik + strumming | 3,5 | 0,40 m² | **179 N** |
| Şamandıra, Ø0,2 m küre | 1,0 | 0,0314 m² | **4,0 N** |
| Şamandıra, torpido biçimi | <0,1 | 0,0314 m² | **<0,4 N** |
| Rüzgâr (hava ρ 1,2, açıkta A ≈ 0,01 m², 10 m/s) | 1,0 | 0,01 m² | **0,6 N** |

C_d kaynakları: teğetsel/dik oranı %2, depodaki `cable.py` notunun kendi varsayımı;
dik silindir 1,2 ve **titreşimle 3,5'e kadar** MIT 2.154 ders notundan; yüzey toroid
şamandırası için 1,0, DFO bağlama modelinden (aynı rapor "bu tür şamandıralar için sürükleme
katsayıları pek doğrulukla bilinmiyor" diyor); torpido biçimli uydu-etiketi şamandırası
±10° hücum açısı içinde **C_d < 0,1** (balina köpekbalığı etiketi çalışması).

**Sonuç: gerçekçi toplam ~7 N @ 0,5 m/s** (kablo teğetsel + küresel şamandıra). Bu,
14 kg'lık gövdenin o hızdaki kendi sürüklemesiyle aynı mertebededir — yani itki bütçesi
kabaca **iki katına** çıkar ve 600 s'lik görev süresi doğrudan etkilenir. **Ama kritik
duyarlılık orada değil:** kablo akışa enine yatarsa kuvvet **19 kat** büyüyor (3,2 → 61,5 N),
strumming'le **56 kat** (179 N). Yani yan hareket ve geri manevra, kabloyu enine sermemek
üzere kısıtlanmalı. Şamandıra biçimi ikinci kaldıraç: torpido biçimi aynı çapta **10 kat**
daha az sürükleme.

Destekleyen nitel bulgular: kabloya bağlı şamandıralı ROV patenti itki bütçesini "kablo
sürüklemesi **artı** yüzey şamandırasına etkiyen akıntı, rüzgâr ve dalga kuvvetleri" olarak
kuruyor; kablo sürüklemesi hem araç hızıyla hem akıntıyla ölçekleniyor. UVic tezi: geçiş
hızı arttıkça araç sürüklemesi artıyor, kablo bozucusuyla savaşacak itki azalıyor; göbek
bağı sürüklemesi aracın dayanabileceği gelgit akıntısını düşürüyor; net sephiye konum
ofseti üretiyor. Şamandıra-balast çalışması: şamandıra sürüklemesi sistemin hareketini
**sönümlüyor**, ama kabloya şamandıra eklemek ROV ofsetini **artırıyor**. MIT: ağır kablo
akıntıya ve çekme hızına karşı şeklini korur, hafif kablo kavislenir.

> `Değiştirir: uwsim/environment/cable.py -> CableParams.cd_normal` — 1,2 ile 3,5 arası
> strumming taraması; mevcut tek değer en iyi hâli varsayıyor.

> `Değiştirir: configs/fields/teknofest_2027.yaml -> (yeni) buoy_drag` — C_d 1,0 (küre) ve
> 0,1 (torpido), A = 0,0314 m², rüzgâr 0,6 N.

---

### 8.7 Boşluk 7 — Kablo kaç metre olmalı: yöntemin ölçek sınırı

Patentin %2–5'i ile (kendi hesabım):

| Kablo boyu L | %2 ofset hatası | %5 ofset hatası |
|---|---|---|
| 50 m (şartname asgarisi) | 1,0 m | **2,5 m** |
| 80 m | 1,6 m | **4,0 m** |
| 100 m | 2,0 m | **5,0 m** |
| 150 m | 3,0 m | **7,5 m** |

4 m kabul yarıçapı tek başına şamandıra ofsetiyle dolarsa GPS'e ve ölü hesaba pay kalmaz.
Gerçekçi bütçe: şamandıraya **≤2 m**, kalanı GPS (σ_corr 1,5 m, σ_white 1,0 m) ve
sabitlemeler arası kısa ölü hesap. O zaman:

- **%5'te 2 m sınırı L = 40 m'de dolar** → şartnamenin zorunlu kıldığı **en kısa kablo
  (50 m) bile sınırın dışında**.
- **%2'de 2 m sınırı L = 100 m'de dolar.**

**Yöntemin ölçek sınırı: açı ölçülmeden 50 m'de bile sınırda; açı ölçülerek 100 m'ye kadar
gider, 150 m'de kırılır.** Kareler başlangıçtan 80–100 m ötedeyse kablo o kadar olmak zorunda
ve yöntem **ancak %2 ucunda** ayakta kalır — yani kablo açısı ölçümü isteğe bağlı değil,
**zorunlu**. Saha boyutları Madde 4.3.1 kapsamında henüz duyurulmadığı için bu, projenin
en büyük açık kapsam riskidir.

> `Değiştirir: configs/fields/teknofest_2027.yaml -> (yeni) tether_length_sweep` —
> 50 / 80 / 100 / 150 m; her biri için şamandıra ofset hatası = fraction × L.

---

### 8.8 Güncellenmiş aday tablosu (yalnız satın alımsız ya da 500 USD altı)

600 s görev, ~300 m yol, 4 m kabul yarıçapı. Hata sütunu yatay RSS kestirimidir
(şamandıra ofseti ⊕ GPS ⊕ sabitlemeler arası ölü hesap). Olasılık sütunu **mühendislik
yargısıdır**, ölçülmüş değer değil.

| # | Aday | Maliyet (USD) | 600 s / 300 m beklenen hata | 4 m olasılığı | Kırılma noktası |
|---|---|---|---|---|---|
| **A** | Yalnız modele dayalı ölü hesap + 3 yüzeyde GPS (şamandıra yok) | **0** | **10–13 m** (DFKI Tablo II'den ölçekli, FOG ile; MEMS ile daha kötü) | **~0,05** | Kerteriz ve akıntı gözlenemez; 600 s'de kurtarılamaz |
| **B** | Yüzey şamandırası (F9P) + modele dayalı ölü hesap + MAGYC pusula kalibresi, **kablo açısı ölçülmüyor** (azimut araç rotasından) | **~80** (köpük, boru, bağlantı, su geçirmez kutu) | **2,5–3,5 m** @ L = 50 m; **5–6 m** @ L = 100 m | **~0,6** @ 50 m · **~0,2** @ 100 m | Rüzgâr/akıntı şamandıra izini çarpıtınca azimut varsayımı çöker |
| **C** | B + **kabloda 2 IMU açı düğümü** (BNO055, potted) | **~80 + 60 = 140** | **1,8–2,5 m** @ 50 m; **2,8–3,8 m** @ 100 m | **~0,85** @ 50 m · **~0,6** @ 100 m | 150 m'de %2 bile 3,0 m yiyor; pay bitiyor |
| **D** | C + **aşağı bakan optik akış** (mevcut ZED 2i, 1 × 4" dome, suda kalibre) | **~140 + 42 = 182** | **1,5–2,2 m** @ 50 m; **2,5–3,2 m** @ 100 m | **~0,9** @ 50 m · **~0,7** @ 100 m | Yalnız 0,5–2 m irtifada ve görüş ≥ irtifa iken çalışır; liman suyunda ~0,5 m görüş |
| **E** | D + **MAGYC çevrim içi** (yazılım, Jetson'da ~185 ms/pencere) | **182** (ek donanım yok) | **1,3–2,0 m** @ 50 m; **2,2–3,0 m** @ 100 m | **~0,9** @ 50 m · **~0,75** @ 100 m | İtici akımının dinamik bozulmasını çözmez (`mag.current_coupling`) |
| **F** | PMW3901 ile akış | **~40** | **bilinmiyor** | **bilinmiyor** | Su altında kullanıldığına dair tek bir rapor yok; deney maddesi |

**Toplam harcama, tavsiye edilen yol (E): ~182 USD.** Kalemler: şamandıra gövdesi ve
bağlantı donanımı ~80, iki BNO055 açı düğümü + potting ~60, bir adet 4" polikarbonat dome
42. Hepsi 500 USD sınırının çok altında; en pahalı tek kalem 42 USD.

Tabloda **olmayan** kalemler bilinçli: kablo zaten zorunlu (Madde 7.2.2), F9P ve Pixhawk
ve ZED 2i ve Ping elde, Jetson elde. Tespit kamerası düz pencerede kalıyor (ölçek hatası
tespiti etkilemez), o yüzden ikinci dome yok.

---

### 8.9 Faz 1b'den çıkan, §5'e eklenen simülasyon eksikleri

12. **Şamandıra ucu yok.** `uwsim/environment/cable.py` yüzey ucuna sınır koşulu koymuyor;
    şamandıra sürüklemesi, rüzgâr ve dalga kuvveti modellenmiyor.
13. **Şamandıra–araç azimut hatası modellenmiyor.** Rüzgâr ve akıntının şamandıra izini
    çarpıtması, Aday B'nin tek varsayımını çürütecek etki ve ölçülmemiş.
14. **Manyetometre sapması sabit varsayılıyor.** MAGYC de öyle varsayıyor; ama
    `mag.current_coupling` (nT/N) dinamik ve itki komutuyla ilintili. Kalibrasyon sonrası
    artık bozulma hiçbir yerde modellenmiyor.
15. **Kalibrasyon yordamının kendisi modellenmiyor.** Ellipsoid Fit'in dar hareket aralığında
    ham veriden kötü sonuç vermesi (50,842° > 28,864°) simülasyonda görünmüyor; kalibrasyon
    ideal varsayılıyor.
16. **Kablo rijitliği yok.** Eğilme rijitliği 0,54 N·m² ve eksenel rijitlik 4,3 × 10⁴ N
    `CableParams`'ta yok; kablo şekli bunlar olmadan kestirilemez.
17. **Strumming yok.** `cd_normal` tek değer; titreşimle 1,2 → 3,5 geçişi modellenmiyor.
18. **Optik akış kipi ile stereo VO kipi aynı sensör olarak modelleniyor.** `velocity_aid`'in
    `sigma_v_per_meter` notu ("stereo ölçek tabandan gelir, irtifaya bağlı değil") akış
    kipinde yanlış; iki ayrı profil gerekir.

---

### 8.10 Faz 1b kaynakça eki

63. ✔ Arnold, S., Medagoda, L., *Robust Model-Aided Inertial Localization for Autonomous Underwater Vehicles*, ICRA 2018, arXiv:1805.08011v2 — https://arxiv.org/html/1805.08011v2 · **Tablo II tamamı çıkarıldı** (1000 s veri kesintisinde atalet+model 21,5 m); III-C sonrası ve Sonuç bölümü özetten
64. ◐ *Full Magnetometer and Gyroscope Bias Estimation using Angular Rates: Theory and Experimental Evaluation of a Factor Graph-Based Approach*, arXiv:2412.09690v1 — https://arxiv.org/html/2412.09690v1 · ölü hesap hatası %10 → %0,5 (özet, doğrudan); Tablo II özetten, **teyit gerekir**
65. ✔ *Towards a Factor Graph-Based Method using Angular Rates for Full Magnetometer Calibration and Gyroscope Bias Estimation*, arXiv:2410.13827v1 — https://arxiv.org/html/2410.13827v1 · kerteriz std 6,21° → 0,57° (özet, doğrudan); **Tablo I tamamı çıkarıldı**
66. ◐ *Visual-based Navigation Strategy for Autonomous Underwater Vehicles in Monitoring Scenarios*, IFAC-PapersOnLine — https://www.sciencedirect.com/science/article/pii/S2405896322025022 · 166 m'de en büyük mutlak hata 2,16 m (%1,30); **tam metin hâlâ paywall, sayı arama özetinden** — Faz 1 kaynak 20/21'in yerini tutar
67. ✔ Khanmeh, Wehbe, Simetti, Indiveri, *Tracking data of a Remotely Operated Vehicle and its tether using a motion capture system and a tension sensor*, Scientific Data 2025;13:35, doi:10.1038/s41597-025-06347-0 — https://pmc.ncbi.nlm.nih.gov/articles/PMC12808086/ · kablo rijitlikleri, mocap 250 Hz / ~4 mm, F_R = 2F_z sin(α/2) çıkarıldı; makalenin ikinci yarısı okunamadı
68. ○ Viel, C., Drupt, J., Dune, C., Hugel, V., *ROV localization based on umbilical angle measurement*, Ocean Engineering 269 (2023) 113570, doi:10.1016/j.oceaneng.2022.113570 — https://hal.science/hal-04116694 · **okunamadı: üç HAL aynası da Anubis bot engeli (9e4edb5b6b850c41), ScienceDirect paywall**
69. ○ *An inertial navigation system for small autonomous underwater vehicles* (NPS SANS III) — https://calhoun.nps.edu/server/api/core/bitstreams/2c0a3c02-f9e3-4257-b605-03b5463bae8d/content · akıntı ve GPS sapması renkli gürültü durumu; akıntı ~20 s'de yakınsıyor; DGPS'siz hata <15 ft
70. ○ *Implementation of a Hydrodynamic Model-Based Navigation System for a Low-Cost AUV Fleet* — https://www.researchgate.net/publication/328857560 · "%6'nın altında" iddiası **doğrulanamadı** (403)
71. ○ *Estimating Water Current Velocities by Using a Model-Based High-Gain Observer for an AUV* (Gavia), IEEE — https://ieeexplore.ieee.org/document/8528348/ · model destekli INS, DVL destekliden az kesin, desteksizden doğru
72. ○ *Estimation and Compensation of Heading Misalignment Angle for Train SINS/GNSS Integrated Navigation System Based on Observability Analysis*, doi:10.3390/app132112085 · kerteriz düz hat parçalarında **gözlenemez**
73. ○ *Navigation Errors Introduced By Ground Vehicle Dynamics* — https://ohioopen.library.ohio.edu/cgi/viewcontent.cgi?article=1195&context=spacejournal · manyetometre rotayı değil kerterizi ölçer; yan kayma sapma kestirimine karışır
74. ○ PX4 Issue #28860, *Magnetometer bias is corrected twice when EKF2 learns mag_B on the ground* — https://github.com/PX4/PX4-Autopilot/issues/28860 · 3° → 36°
75. ○ *Improved path following for autonomous marine vehicles with low-cost heading/course sensors*, doi:10.1016/j.oceaneng.2023.113570 (S0967-0661(23)00309-X) — genelleştirilmiş yan kayma manyetik pusula sapmasını da içeriyor; düz yolda %78,3 kazanç
76. ○ MIT OCW 2.154 *Maneuvering and Control of Surface and Underwater Vehicles*, Ders 14 — https://ocw.mit.edu/courses/2-154-maneuvering-and-control-of-surface-and-underwater-vehicles-13-49-fall-2004/lec14.pdf · titreşim dik sürükleme katsayısını 1,2 → 3,5 çıkarabiliyor
77. ○ Zand, J., *Enhanced Navigation and Tether Management of Inspection Class Remotely Operated Vehicles*, UVic tezi — http://dspace.library.uvic.ca/bitstream/handle/1828/1964/ZandThesis.pdf · geçiş hızı arttıkça kablo bozucusuna kalan itki azalıyor
78. ○ *Automated Deployment of an Underwater Tether Equipped with a Compliant Buoy–Ballast System for ROV Intervention*, JMSE 12(2):279 — https://www.mdpi.com/2077-1312/12/2/279 · gömülü eğrilik duyargalı düşük maliyetli kablo yönetimi; şamandıra sürüklemesi sönümlüyor, kabloya şamandıra ROV ofsetini artırıyor
79. ○ US20100212573A1 / US20100212574A1, *Remotely operated underwater vehicle* — https://patents.google.com/patent/US20100212573A1/en · itki bütçesi = kablo sürüklemesi + şamandıraya etkiyen akıntı/rüzgâr/dalga
80. ○ *Hydrodynamic Characteristics of Towing Buoy with Transmitting Tags for Satellite Tracking of Whale Shark* — https://cir.nii.ac.jp/crid/1390001205862884736 · geliştirilmiş torpido biçimi ±10° hücum açısında C_d < 0,1
81. ○ DFO, yüzey toroid şamandırası bağlama modeli — https://waves-vagues.dfo-mpo.gc.ca/Library/54868.pdf · C_d = 1,0; "bu tür şamandıralar için sürükleme katsayıları pek doğrulukla bilinmiyor"
82. ○ Blue Robotics forumu, *Optical Flow for ROV 2D Trajectory Mapping* — https://discuss.bluerobotics.com/t/optical-flow-for-rov-2d-trajectory-mapping/23165 · PMW3901'i su altında derinlikle ölçekleme sorusu, **cevapsız**
83. ○ Blue Robotics forumu, *New 4" Series 1000 meter Dome* — https://discuss.bluerobotics.com/t/new-4-series-1000-meter-dome/23050 · iç yarıçap 43,5 ± 0,1 mm (polikarbonat, 500 m) / 44,0 ± 0,1 mm (alüminyum halka, 1000 m); 150 m'de test edildi
84. ○ Blue Robotics forumu, *Stereo Camera bluerov2* — https://discuss.bluerobotics.com/t/stereo-camera-bluerov2/16507 · ZED + Jetson TX2 4" silindirik muhafazada; "her kamera için bir dome en iyi çözüm"
85. ○ Kennesaw State University AUV Team, RoboNation 2019 — https://robonation.org/app/uploads/sites/4/2019/10/KSU_RS16_Paper.pdf · ZED + Logitech aynı 4" Blue Robotics muhafazasında
86. ○ NVIDIA geliştirici forumu, *Accuracy of NV VPI sparse optical flow on Orin* — https://forums.developer.nvidia.com/t/accuracy-of-nv-vpi-sparse-optical-flow-on-orin/262329 · VPI seyrek akış OpenCV'den daha büyük hata
87. ○ Walker (2012) ve Boik (2012), Harvey Mudd LAIR tezleri — https://www.hmc.edu/lair/publications/2012/walker_Thesis_2012.pdf · Smart Tether 1,5 m; kablo salındıkça doğruluk **çok kötüleşiyor**
88. ○ KCF Smart Tether broşürü — https://www.dndkm.org/DOEKMDocuments/GetMedia/Technology/2989-KCF_SmartTether_Brochure_10_17.pdf · 5 ft ya da daha iyi, 10–30 Hz; güncel satıcı listeleri 1,5 m ve ~5 Hz diyor; **fiyat hiçbir yerde yok**

### Ürün ve fiyat (tarih: 2026-12-24)

- Blue Robotics 4" polikarbonat dome (BR-100495, 500 m): **42,00 USD** — https://www.robotshop.com/products/bluerobotics-acrylic-dome-100-mm-4-inch-500m · "On Demand", kargo hariç
- Blue Robotics kapak + dome kataloğu (2"–8"): **16,00–110,00 USD** aralığı — https://bluerobotics.com/store/watertight-enclosures/wte-vp/
- Holybro PMW3901 optik akış sensörü: 95 Hz, 19200 baud UART, PX4/ArduPilot uyumlu — https://holybro.com/products/pmw3901-optical-flow-sensor
- Stereolabs ZED 2i: 175,25 × 30,25 × 43,10 mm, taban 120 mm, 230 g — https://www.stereolabs.com/zed-2i/
- Fathom ROV Tether: Ø7,6 mm, eğilme rijitliği 0,54 N·m², eksenel rijitlik 4,3 × 10⁴ N (Sci Data 2025;13:35'ten)

---

### 8.11 Faz 1b sonunda hâlâ cevapsız

12. **Viel ve ark. 2023'ün sayıları.** Kablo açısı yolunun tek akademik doğruluk kaynağı ve
    üç HAL aynası da bot engelinde. Kurum erişimi ya da yazar kopyası gerekiyor. Bu sayılar
    olmadan Aday C ve D'nin hata kestirimleri patentin %2–5'ine dayanıyor, ölçüme değil.
13. **"%6 of distance travelled" iddiası.** Modele dayalı ölü hesabın ikinci bağımsız sayısı
    olacaktı; ResearchGate ve Semantic Scholar 403 verdi. DFKI'nin 21,5 m'si tek dayanağımız.
14. **MEMS IMU ile modele dayalı ölü hesap.** DFKI KVH 1750 FOG kullanıyor. Pixhawk V6X
    MEMS'iyle 1000 s'de kaç metre olduğunu söyleyen tek bir kaynak bulunamadı. 10–13 m
    kestirimi bu yüzden **alt sınırdır**.
15. **MAGYC'in hesap maliyeti çelişkisi.** 2412.09690 çevrim dışı BFG için 34,7–55,7 s,
    eşlik eden makale 0,3–0,8 s diyor. Jetson'da koşturulabilirliği buna bağlı.
16. **BNO055'in su altında potlanmış hâlde açı doğruluğu.** Tek bulgu bir forum anekdotu
    ("kısa dalışta bir iki derece"). Ölçülmüş değer, potting yöntemi ve manyetometre
    girişimi üstüne kaynak yok.
17. **KCF Smart Tether fiyatı.** Hiçbir kaynakta yok; teklif gerekiyor. Kendi yapımımızın
    ne kadar kötü olduğunu ölçecek tek karşılaştırma noktası buydu.
18. **Şamandıranın araç izinden ne kadar saptığı.** Aday B'nin tek varsayımı ve hiçbir
    kaynakta sayısı yok; URI tezinin "görece tutarlı ofset" ifadesinden öteye gitmiyor.
19. **Jetson Orin NX'te KLT akışının gerçek hızı.** Doğrudan ölçüm yok; CPU'da 15 Hz
    gerçekçi görünüyor ama GPU hızlanması garanti değil. Ölçülmeli.
20. **Saha boyutları (Madde 4.3.1).** Kareler 80–100 m ötedeyse kablo o kadar olmak zorunda
    ve §8.7'ye göre yöntem ancak %2 ucunda ayakta kalır. Projenin en büyük açık kapsam riski.
