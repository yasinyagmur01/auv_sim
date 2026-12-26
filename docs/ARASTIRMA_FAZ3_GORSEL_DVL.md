# Faz 3 Araştırma: DVL olmadan, kamera ve sensör füzyonuyla yatay konum

**Tarih:** 2026-12-25 · **Soru:** ZED 2i, Ping, Bar30, Pixhawk IMU, manyetometre ve GPS ile DVL varmış gibi yatay konum bulunabilir mi?
> **2026-12-26 notu:** Buradaki **[S]** sayıları eski simülasyona aittir;
> görev puanları o tarihte bulunan hatalarla şişmişti ve yenileriyle
> kıyaslanamaz (`docs/DECISIONS_FAZ2_EK.md`, kararlar 414-423). Metindeki
> `velocity_from_thrust` yerini `ThrustVelocityModel`e bıraktı.

**Ön belge:** `docs/ARASTIRMA_FAZ1.md`. Oradaki bulgular burada tekrarlanmadı.

İşaretler: **[D]** makaleyi veya kaynağı bu çalışmada açıp sayıyı teyit ettik · **[O]** araştırma ajanı kaynakta okudu, ikinci kez teyit edilmedi · **[Ö]** yalnız özet veya arama sonucu · **[H]** kendi hesabımız · **[S]** kendi simülasyonumuz.

---

## 1. Cevap

**Evet, dip göründüğü sürece.** Dip görünmüyorsa hiçbir kamera algoritması bunu çözmez; o aralığı aracın itki modeli köprüler ve hata hızla büyür.

1. **Görerek DVL doğruluğu yayımlanmış.** Taş ocağı gölünde 223 m'lik ROV koşusunda stereo + IMU, DVL'siz **0,347 m** hata verdi; aynı sisteme DVL eklenince 0,271 m [D, arXiv 2607.04615].
2. **Kör uçuş da yayımlanmış.** DeepVL kamera tamamen kapalıyken 235 m / 440 s boyunca, 0,52 m/s'de, her 10 m'de **0,33 m** göreli hata verdi. Girdi yalnız IMU, motor komutu ve batarya voltajı [D, arXiv 2502.07726].
3. **Tek başına hiçbiri 4 m'yi garanti etmiyor.** Kerteriz ve akıntı hatası her ikisinde de birikiyor. Hedefe yakın alınan bir GPS fix'i şart.

Önerilen çözüm dört parçanın birleşimi: **görsel DVL + itki modeli + akıntı kestirimi + hedefe yakın GPS fix'i** (§4). Yeni donanım gerekmiyor; ışık ve su altı kalibrasyon hedefi dışında iş yazılımdır.

**En büyük risk algoritma değil, su.** Yarışma yeri açıklandı: İzmir Tersanesi Komutanlığı, 1-4 Temmuz 2027 (§2).

---

## 2. Yarışma suyu

Hürriyet Daily News (9 Aralık 2026) ve DHA (8 Aralık 2026) festivalin yerini ve su altı yarışmasını birlikte duyuruyor [D]. Son başvuru **10 Ocak 2027** [D]. Yarışmanın resmî sayfası hâlâ 2026 takvimini gösteriyor, yani su altı finalinin tam havuzu veya rıhtımı teyitli değil.

| İzmir iç körfez verisi | Secchi derinliği | Durum |
|---|---|---|
| 1977-79 | 1,30 m (en iç) - 3,07 m (en dış) | [Ö] |
| 2004'ten aktarma | 2-4 m | [O] |
| 2014-22, bakanlık izleme | 1,0 m | [Ö], PDF açılamadı |

Dip çamur [O]; yani doku az ve iticiler tortu kaldırır. Bölge için yerinde ölçülmüş NTU veya dibe yakın görüş verisi **bulunamadı**.

| Gün | Secchi | Kameranın çalışacağı irtifa [H] |
|---|---|---|
| Kötü (plankton, rüzgâr, tortu) | 0,3-0,8 m | ≤0,3 m: **kamera fiilen yok** |
| Tipik | 1-2 m | 0,4-0,9 m |
| İyi | 3-4 m | 1,2-1,8 m |

İrtifa sütunu kural tahminidir (irtifa ≤ 0,4 × görüş), ölçüm değil. Faz 1'in 0,5-1 m görüş varsayımı Türkiye geneli için kötümser, **bu saha için makul**.

---

## 3. Yöntemler: ne işe yarıyor, ne yaramıyor

### 3.1 İşe yarayanlar

| Yöntem | Sensör | Sonuç | Sınırı |
|---|---|---|---|
| **UVO** (Pisa, Zeno AUV ekibi) | Aşağı kamera + menzil | Çıkışı doğrudan hız + geçerlilik bayrağı; açık kod [D]. Denizde kapalı çevrim denendi [Ö] | Hata tablosu ücretli makalede; ROS 1; GPL-3.0 |
| **Romeo ROV** (2007) | Aşağı kamera + 4 lazer | Tekrar geçişlerde hata yolun **%0,6'sının altında** [D]; 181 m, ~1,3 m irtifa [O] | Ortalama ~0,07 m/s; bizden 7 kat yavaş |
| **IVO-S** (2022) | Stereo + ping + IMU | Kapanış hatası %0,54-1,89 [O] | Tankta, elle yönlendirildi |
| **ReAqROVIO** (NTNU) | Stereo + IMU + basınç | ~110-120 m havuz koşularında 0,23-0,39 m; suda klasik kalibrasyonla 0,56-2,99 m [O] | ROS 1 |
| **VIO-SL** | Stereo + IMU, SuperPoint + LightGlue | 89-223 m'de 0,23-0,53 m [D] | Kod bulunamadı; Orin NX hızı ölçülmemiş |
| **DeepVL** (NTNU) | IMU + motor + voltaj | 10 m'de 0,39 m; yalnız IMU ile **3,9 m** [D] | Suya göre hız verir; referansı kendi VIO'su |
| **Zhou ve ark.** (2026) | IMU + motor + voltaj + akım | RMS hata yolun %3,29'u; DVL %3,42 [D] | Eğitim hedefi DVL'den; referans bağımsız değil |

DeepVL'nin platformu bizimkine çok yakın: BlueROV, Pixhawk 6X, 8 itici, Orin [O]. Eğitim verisi 3 saat 40 dakika havuz ve 20 dakika fiyort [D]. Etiketler DVL'den değil, kendi kameralarından üretildi [O].

Zhou'nun sonucu "sinir ağı DVL'yi yendi" diye okunmamalı. Bize en yakın koşusunda (285 m, 9,9 dk) hata **12,6 m RMS, en çok 23,8 m** [O].

### 3.2 İşe yaramayanlar

- **ZED SDK'nın kendi konum takibi.** ZED 2 ile havuzda hızla saptı [O]; ZED 2i kum üstünde çoğunlukla "SEARCHING" durumunda kaldı [O]. Ham stereo görüntü kullanılmalı.
- **Kare kare stereo nokta eşleştirmeyle hız.** Pisa ekibi bunu "particularly noisy" buldu; tek kamera + menzil daha iyi çıktı [O]. Stereo yalnız dibe uzaklık (ölçek) için kullanılmalı.
- **Seyrek görsel konum + IMU, arada hız ölçümü yok.** SurfSLAM'de DVL çıkarılınca hata 0,22-0,44 m'den **14-450 m'ye** çıktı [O]. Gereken şey sürekli hız ölçümüdür, ara sıra harita eşleşmesi değil.
- **Yalnız IMU'dan öğrenme.** Motor komutu olmadan çalışmıyor (3,9 m / 10 m) [D].
- **Görüntü güzelleştirme ağları.** Altı yöntemin altısı da ORB-SLAM3 takibini bozdu [O]. CLAHE kendi kayıtlarımızda denenmeli, varsayılmamalı.
- **Ping'den hız.** Tek huzme, faz bilgisi yok; fiziksel olarak veremez [H]. Rolü ölçek ve irtifadır.
- **Dip haritasıyla konum, olay kamerası, polarizasyon pusulası, manyetik harita.** Bu ölçekte işe yarar kanıt bulunamadı ya da olumsuz çıktı.

### 3.3 ZED 2i uygun mu?

**Koşullu evet.** Rolling shutter'lı [O], ama asıl engel bu değil; suyun berraklığı ve çamur dip. ZED 2 denizde kırılgan çıktı: havuzda 0,19-0,35 m, denizde (58-60 m yol) birkaç metre hata [O]. Üretici muhafaza ve suda yeniden kalibrasyon istiyor [O].

Yeni kamera alınması şu an **önerilmiyor**: denenen alternatiflerin su altı hız doğruluğu için de kanıt bulunamadı.

---

## 4. Önerilen sistem

```
ZED 2i (aşağı) ─► jiroyla dönüş çıkar ─► düzlem homografisi ─┐
ZED derinliği + Ping ─────────────► ölçek ───────────────────┴► YERE göre hız + geçerli mi?
IMU + 8 motor komutu + voltaj ─► itki modeli (sonra küçük ağ) ► SUYA göre hız
                                                                       │
Bar30, kalibre manyetometre, yüzeyde GPS ──────────────────────────────┤
                                                                       ▼
                         ESKF: konum, hız, yönelim, sapmalar + AKINTI + ölçek
```

**Neden ikisi birlikte?** Kamera yere göre, itki modeli suya göre hız verir. Farkları akıntıdır. Kamera görürken filtre akıntıyı öğrenir; kamera körleşince öğrenilen akıntı modele eklenir. Yalnız modelle uçulursa 5 cm/s akıntı 600 s'de 30 m hata yapar [H].

### 4.1 Görsel DVL

1. Kamera aşağı bakar, IMU'ya rijit bağlanır. Kalibrasyon **suda, son pencereyle** yapılır.
2. İrtifa tipik günde 0,5-0,8 m; üst sınır görüşün 0,4 katı. Hız ≤0,5 m/s.
3. HD720, ≥30 fps, gri, 640 px'e küçültülmüş. Pozlama **≤3 ms'e kilitli**; karanlık ışık ve kazançla telafi edilir.
4. Işıklar kameradan olabildiğince uzak ve eğik.
5. Köşe takibi (KLT, ileri-geri denetimli), jiro ile dönüş çıkarma, RANSAC homografi.
6. Ölçek stereo düzlemden; Ping ile %5'ten fazla ayrışırsa ölçüm reddedilir.
7. Kalite düşükse **"hız yok"** yayımlanır, asla sıfır hız değil. Başlangıç eşikleri: ≥30 uyumlu nokta, oran >0,5, en az 3 çeyreğe yayılım.

Başlangıç kodu: `ergo_uvo`. Mantığı alınabilir; ROS 1 ve GPL-3.0 olduğu için doğrudan kopyalamak lisans yükümlülüğü getirir.

### 4.2 İtki modeli

Önce fizik: her eksen için doğrusal + karesel sürükleme ve voltajla ölçeklenen itki eğrisi. Repoda `velocity_from_thrust` ve akıntı durumu zaten var. Küçük GRU ağı (DeepVL yapısı) ancak ayrılmış **deniz** kayıtlarında fizik modelini yenerse kullanılır. Etiket, kamera kilitliyken görsel DVL'den gelir; DVL gerekmez.

### 4.3 GPS'in yeri sayısından önemli

Fix hedeften ~20 m önce alınırsa son bacağın hatası ~1,2 m + GPS hatası olur; 100 m kör bacakta tek başına 5 cm/s akıntı 10 m yapar [H].

- Şartname: araca takılı GPS'te en çok 5 çıkış, toplam 60 s. Çıkış başına ~12 s.
- F9P sıcak başlatma 2 s, RTK yakınsaması <10 s [O]. Alıcı dalışta **enerjili kalmalı**.
- Ek çıkışlar +10 puanlık Kusursuz Seyir Bonusu'nu kaybettirir. Dört çıkışlık güvenli plan ile bonus arasında seçim yapılmalı.
- Uzun körlükten sonra gelen doğru fix reddedilmemeli: fix'ler sapmış kestirime göre değil, **birbirlerine göre** tutarlılıkla kabul edilmeli.

---

## 5. Simülasyon sonucu

### 5.1 Eski kampanya kamerayı hiç sınamamış

`runs/faz1/kipler.json` içinde `samandira` ile `samandira_akissiz` özet satırları birebir aynı. Neden: araç 5 m derinlikte, 20 m dipte, yani **15 m irtifada** uçuyor; kamera kilidinin sınırı 2 m. Hiçbir kip `cruise_altitude` kullanmıyor. **Faz 1'in optik akışla ilgili uçtan uca puanları bu yüzden kamera hakkında kanıt değildir.**

### 5.2 Kamerayı gerçekten kilitleyen kampanya

`tools/gorsel_dvl_kampanya.py`: 1,2 m irtifa, 8 m dip, 0,14 m/s akıntı, %15 yanlış itki modeli, ortalama 20 s süren kör dönemler. 6 tohum, 300 s, ~115-155 m yol.

| Kip | Ölçülen kilit | Medyan hata | p95 hata |
|---|---|---|---|
| Kamera yok, yalnız itki modeli | 0,00 | 14,1 m | 22,6 m |
| **Kamera hep görüyor** | 0,59 | **2,6 m** | **5,1 m** |
| Zamanın %30'u kör | 0,38 | 3,0 m | 5,6 m |
| %60'ı kör | 0,19 | 6,2 m | 11,0 m |
| %80'i kör | 0,10 | 6,9 m | 18,2 m |
| %30 kör + %7,5 ölçek hatası | 0,41 | 5,6 m | 9,6 m |

Okunuşu:

- Kamera hatayı **~5 kat** düşürüyor. %30 körlük neredeyse bedava, %60 körlükte hata ikiye katlanıyor.
- Suda kırılma modeliyle kalibre edilmemiş kamera (%7,5 ölçek) hatayı yaklaşık ikiye katlıyor.
- Hiçbir kip iki kareyi birden almadı. **Bugünkü haliyle görev tamamlanmıyor.**

**Bu tabloda GPS yok sayılmalı.** Kip adlarında `_gps` geçse de araç ilk 300 s'de yüzeyde yalnız ~1 s kalıyor ve fix alamıyor. Görev durum makinesi fix beklemeden dalıyor. Yani §4.3'ün kazancı henüz **simüle edilmedi**.

Diğer sınırlar: 6 tohum az; sensör gürültüleri yer tutucu; görsel hız gerçek görüntüden değil hata modelinden geliyor; dalga ve kablo kuvveti yok.

### 5.3 Açık bir şüphe

Faz 1 kampanyasında kerterizi **kalibresiz** kip (`samandira_kerteriz_ham`, 79,3 puan) kalibreli olandan (55,6 puan) iyi çıkmış. Fiziksel olarak ters. Filtre ayarında veya kampanyada hata olabilir; incelenmeden kerteriz sonuçlarına güvenilmemeli.

---

## 6. Beklenen gerçek performans [H]

600 s, ~300 m, kerteriz ~1°:

| Durum | Yatay hata |
|---|---|
| Kör, akıntı bilinmiyor | 15-35 m |
| Kör, akıntı kalibre | ~10 m |
| Kamera sürenin ~%70'inde görüyor | 5-8 m |
| Aynısı + ortada bir GPS fix'i | 3-4 m |
| Aynısı + her hedeften ~20 m önce fix | 1-2 m + GPS hatası |

1° kerteriz hatası 300 m'de 5,2 m eder. Kerteriz kalibrasyonu en az kamera kadar önemli.

---

## 7. Yeni ne yapabiliriz?

Sınırlı taramada doğrudan örneğine **rastlamadığımız** üç fikir. Bu, sistematik bir özgünlük taraması değildir.

1. **DVL'siz öğretmen:** itki ağını DVL yerine kendi görsel DVL'miz ve RTK ile eğitmek. DeepVL çok kameralı VIO kullandı; tek stereo + Ping + RTK sürümünü bulamadık. **En değerlisi**, çünkü sistemin zaten ihtiyacı var ve makale olabilir.
2. **Köşe şamandıralarını harita noktası yapmak:** karelerin yeri önceden veriliyor; şamandıra veya halatı görülünce son metreler düzeltilir. Yan taramalı sonarla yapılmış [O], kamerayla örneğini bulamadık. Şamandıra salınımı hatayı sınırlar.
3. **Yukarı bakan kamera + kendi GPS şamandıramızın altında LED:** kablo açısı tahmininin yerine geçer. İç körfez suyunda görünürlüğü belirsiz ve şamandıralı GPS seçeneğini gerektirir.

---

## 8. Yapılacaklar, sırasıyla

| # | İş | Geçme ölçütü |
|---|---|---|
| 1 | Başvuruyu 10 Ocak 2027'den önce tamamla; organizasyona derinlik ve havuzu sor | Yazılı cevap |
| 2 | Simülasyon: yüzeyde fix bekleme + hedeften 20 m önce çıkış; §5.3 şüphesini çöz | p95 ≤ 2 m, iki kare de alınıyor |
| 3 | ZED 2i'yi muhafazada, suda kalibre et | 1 m'de uzaklık hatası ≤%2 |
| 4 | Havuzda görsel DVL: bilinen 10-20 m düz hat | Ölçek ≤%2, geçerli kare ≥%80 |
| 5 | Manyetometreyi iticiler çalışırken kalibre et | Kerteriz hatası ≤1° |
| 6 | Havuzda 2-4 saat kayıt: IMU, motor, voltaj, kamera | Ayrılmış koşuda modeli sına |
| 7 | **Denizde karar testi:** 50 m düz hat, 0,5 / 0,7 / 1,0 m irtifa, yüzeyde RTK | ≥%80 geçerli kare ve ≤%2 ölçek |
| 8 | F9P'yi 20 kez batırıp çıkar | Fix süresi ≤10 s |

**7. adım geçmezse** kamera birincil hız kaynağı olamaz. O durumda plan: itki modeli + sık GPS fix'i ya da GPS'li şamandıra (Faz 1 §8).

---

## 9. Teyit edilemeyenler

- Pisa UVO makalesinin kamera-DVL hız tablosu (JFR 2026, doi 10.1002/rob.70032). **Üniversite kütüphanesinden alınması en değerli kaynak.**
- Bakanlığın 2014-22 izleme raporları; 1,0 m Secchi değeri yalnız arama sonucundan.
- Hiçbir algoritmanın Orin NX üzerinde bizim görüntümüzle hızı.
- ZED 2i için su altında ölçülmüş hız doğruluğu.
- Güneş parlaması ve çamur dipte takip başarısı üstüne kontrollü çalışma.

## 10. Kaynaklar

- VIO-SL / DIVO: https://arxiv.org/pdf/2607.04615
- DeepVL: https://arxiv.org/pdf/2502.07726 · kod https://github.com/ntnu-arl/DeepVL · veri https://huggingface.co/datasets/ntnu-arl/underwater-datasets
- ReAqROVIO: https://arxiv.org/pdf/2310.16658 · https://arxiv.org/pdf/2409.12074 · kod https://github.com/ntnu-arl/reaqrovio
- Zhou ve ark., IEEE JOE: https://arxiv.org/pdf/2611.25854
- UVO: https://github.com/team-ergo-unipi/ergo_uvo · https://doi.org/10.1002/rob.70032 · https://doi.org/10.1016/j.oceaneng.2023.114757
- Pisa posteri (stereo gürültülü bulgusu): https://www.dii.unipi.it/sites/default/files/POSTER_RAMI_TANI_SIMONE.pdf
- Romeo ROV: https://diving-rov-specialists.com/index-b-documents_htm_files/rov_5-vision-based-rov-horizontal-motion-contrl_2006.pdf
- IVO-S: https://doi.org/10.1109/access.2022.3187032
- SM/VIO, kör dönemde model köprüsü (tek 60 s körlük, 108 m'de 3,2 m RMSE [D]): https://arxiv.org/pdf/2304.01988
- SurfSLAM: https://arxiv.org/pdf/2601.10814
- ZED 2 su altı: https://arxiv.org/pdf/2109.14182 · https://arxiv.org/pdf/2503.01434 · https://community.stereolabs.com/t/help-with-underwater-position-tracking/3040
- Stereolabs su altı notu: https://support.stereolabs.com/hc/en-us/articles/4402812389399-Can-I-use-the-ZED-camera-underwater
- Görüntü iyileştirme olumsuz sonucu: https://arxiv.org/html/2507.21715v1
- Şamandıra ve halatla SLAM: https://arxiv.org/pdf/2509.26121
- F9P veri sayfası: https://content.u-blox.com/sites/default/files/ZED-F9P-04B_DataSheet_UBX-21044850.pdf
- Yarışma yeri: https://www.hurriyetdailynews.com/izmir-to-host-teknofests-maritime-edition-in-july-230300 · https://www.dha.com.tr/teknoloji/teknofest-mavi-vatan-2027-yarisma-basvurulari-icin-son-tarih-10-ocak-2997049
- İzmir iç körfez berraklığı: https://doi.org/10.1007/BF02414764 · https://dergipark.org.tr/en/download/article-file/57458
