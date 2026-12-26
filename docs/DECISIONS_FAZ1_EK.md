# Tasarım kararları — Faz 1 eki

Bu dosya `docs/DECISIONS.md`'nin **ekidir** ve aynı numaralı kalıpta yazılır.
Numaralandırma **300'den** başlar: ana dosya 235'te duruyor ve aradaki boşluk
bilinçli, çünkü bu ek ayrı bir oturumda yazıldı ve ana oturum birleştirecek.

Kapsam: `docs/ARASTIRMA_FAZ1.md` (Faz 1 + 1b araştırması) bulgularının
simülasyona işlenmesi ve DVL'siz mimarinin **ölçülebilir** hâle getirilmesi.
Ölçüm sonuçları `docs/VALIDATION_FAZ1_EK.md`'de.

> **Birleştirme notu.** Bu oturumda `docs/DECISIONS.md`, `docs/HANDOVER.md`,
> `docs/VALIDATION.md`, `configs/fields/teknofest_2027.yaml`,
> `uwsim/mission/{scoring,fsm,field,detection}.py`,
> `uwsim/autonomy/guidance.py` ve `tests/test_t{33,36,49}_*.py` dosyalarına
> **dokunulmadı** (başka ajanların elindeydi). Araştırmanın o dosyaları
> hedefleyen "Değiştirir:" satırları karar 309'da ayrıca listelendi.

---

## Parametrelerin kaynağı: yer tutucudan alıntıya (Öncelik 1)

300. **"TAHMİN" ve "YER TUTUCU" etiketleri, değer aynı kalsa bile, bir
     kaynakla değiştirildi.** `scale_error = 0.33` bunun en net örneği:
     değer değişmedi ama artık bir tahmin değil, bir **ölçüm sonucu**.
     Jordt-Sedlazeck & Koch (ECCV, GEOMAR kopyası `finalEccv.pdf`) su altı
     görüntüleriyle perspektif kalibrasyon yapılırsa *"gerçek odak uzaklığı
     suyun kırılma indisiyle çarpılır"* diyor; n = 1,334 ile f_etkin = n·f,
     yani +0,33 ölçek hatası. Aynı kaynak kamera öteleme hatasını kırılma
     modeliyle (0,25 / 0,45 / 0,48) mm, perspektif modelle (8,08 / 10,96 /
     22,46) mm ölçüyor. Bir değerin **doğru** olması ile **gerekçeli**
     olması ayrı şeylerdir ve simülasyonun niceliksel güvenilirliği
     ikincisine bağlı (HANDOVER §6 madde 1).

301. **`max_altitude` 4,0 -> 2,0 m: en büyük tek düzeltme, çünkü görev
     profilini belirliyor.** Eski değer `"TAHMİN -- GORUS mesafesi; 2x15 W
     isikla liman suyunda 4 m"` etiketliydi ve ölçülmüş biçimde yaklaşık
     **dört kat** iyimserdi. *Sensors* 18(12):4476'nın tablosu: 16 NTU /
     Secchi 0,5 m'lik kanalda klasik aktif sistemin menzili ~1 m; Secchi
     2 m'lik nehirde 3 m. i2s'in liman ölçümü 4-8 NTU ve *"görüş sıklıkla
     50 cm'e düşer"* (ticari kaynak, ihtiyatla). Lazer tarayıcı laboratuvar
     ölçümü 4,6 NTU'da 1,4 m veriyor (ISPRS XLVIII-2-W10-2025:123).
     2,0 m **iyi gün** senaryosudur; 1,0 m kötü gün ve `--sweep gorus` ile
     koşuluyor. Bu bir ayar değil bir profil kararıdır: hız yardımının
     kilidi irtifaya bağlı, yani görüş penceresi daralınca araç dibe daha
     yakın seyretmek zorunda ve `MissionProfile.cruise_altitude` ona göre
     seçilmeli.

302. **`dropout` 0,05 -> 0,25.** Düşük dokulu zeminde kilit kaybı yüzde beş
     değil **onlarca**: AQUA-SLAM Tablo I ışık kapalı dizilerde MoCap
     kapsamasını %18,97 veriyor; TURTLMap'te kapsama %18,97-99,67 arasında
     değişiyor. Araştırma 0,15-0,40 bandını veriyor, ortası alındı.
     Bandın kendisi geniş ve bu bilinçli: kapsama sahneye bağlı ve tek bir
     sayı o bağımlılığı gizlerdi.

303. **Yeni alan `scale_error_per_meter`: ölçek hatasının mesafeye bağlı
     kısmı.** Perspektif (pinhole) model kırılmayı odak uzaklığına
     yutturur ve artık hata **sahne mesafesiyle büyür**: ECCV Şekil 7,
     kalibre edilmiş rig'le 4000 mm'de 300 mm üçgenleme hatası, yani
     %7,5; 1,5 m'de daha az. Sabit bir `scale_error` bu ikisini birden
     veremez. Toplam artık `k = scale_error + scale_error_per_meter·irtifa`.
     Bu alan **ölçek kademelerini dosyalara ayırmayı** da mümkün kıldı:

     | kademe | dosya | `scale_error` | `/m` | 2 m'de toplam |
     |---|---|---|---|---|
     | dome / kırılma modeli | `auv_2027_vio.yaml` | 0,005 | 0,0 | %0,5 |
     | düz pencere + suda perspektif | `auv_2027_vio_perspektif.yaml` (**yeni**) | 0,005 | 0,019 | %4,3 |
     | havada kalibre | `auv_2027_vio_kalibresiz.yaml` | 0,33 | 0,019 | %36,8 |

     Ara kademe dosyası araştırmanın "eksik" dediği senaryoydu ve eksikliği
     bir boşluk değil bir **yanlış ikilik** üretiyordu: dosyalar yalnız
     "kalibre" ve "kalibresiz" sunduğu için, dome almadan da bedava
     kazanılan 0,33 -> 0,075 adımı görünmüyordu.

304. **Altimetre varsayılanları Ping Sonar'ın kendi sayfasından; `half_angle`
     varsayılanı 0 bırakılmadı.** 25° huzme genişliği (-3 dB, RevB'de
     30°'den daraltıldı) -> yarı açı 0,218 rad; tipik kullanılabilir menzil
     100 m (eski 50 m yer tutucuydu); menzil çözünürlüğü **menzilin %0,5'i**
     -> `noise_fraction = 0.005`. `half_angle = 0` bir model seçeneğidir,
     gerçek bir iskandil değil: koni dikeyi içerdiği sürece eğim hatasını
     yutar ve irtifayı olduğundan **iyi** gösterir. Varsayılanı 0 bırakmak,
     dosyada alanı yazmayan her koşuya sessizce iyimser bir iskandil
     vermek olurdu.

305. **Ping'in %0,5'i `scale_error`a yazıldı, `sigma_v_per_meter`e değil.**
     Hız = akış × irtifa olduğundan menzil hatası doğrudan **hız ölçek
     hatasına** geçer ve ölçek hatası **sistematiktir**: 300 m yolda 1,5 m,
     ve ortalama alarak sönmez. Gürültü kalemine yazmak filtreye "yeterince
     uzun ortalarsan düzelir" demek olurdu. Buna karşılık `akis` dosyasının
     eski `scale_error = 0.05` değeri **on kat** büyüktü ve gerekçesi
     ("Ping'in huzmesi eğimli zeminde en yakın noktayı okur") artık
     `half_angle = 0.218` ile **doğrudan modelleniyor**, yani aynı etkiyi
     ikinci kez bir ölçek hatası olarak saymak çifte sayma olurdu.

306. **`sigma_v_per_meter` araştırmanın kendi türetmesinden: 0,006 1/s.**
     `σ_v = (σ_px/f)·h·fps` ile σ_px = 0,2 px (KLT alt piksel), f = 525 px
     (ZED 2i HD720), 15 Hz -> k ≈ 0,006, yani 2 m'de σ_v ≈ 0,011 m/s. Bu
     **küçüktür** ve sonucu şudur: akışın hatası gürültüden değil
     **ölçekten** gelir. Darboğaz kamera kalibrasyonudur, iskandil değil
     (0,005 iskandilden, 0,075 veya 0,33 kalibrasyondan). Araştırma bu
     türetmeye bir kaynak **bulamadığını** söylüyor; o yüzden `source`
     alanı türetmenin kendisini ve yerini yazıyor, bir datasheet değil.

307. **`vio` bloğunun `position`ı pruvadan gövde altına alındı.**
     `[0.25, 0, 0]` **pruva** kamerası içindi ve o, nesne tespit
     kamerasıdır — ölçek hatası tespiti etkilemez (sınıf ve piksel kutusu
     ölçekten bağımsız), o yüzden tespit kamerası düz pencerede kalabilir.
     Hız yardımı **aşağı bakan** kameradır ve `ω × r` terimi farklıdır.
     İki kameranın ikisi de dome istemez: yalnız aşağı bakan ister, yani
     maliyet 42 USD'ye ve hizalama işi tek merceğe iner (araştırma §8.4).

308. **Yeni alan `Dvl.max_tilt`, varsayılanı `inf`.** Üreticilerin eğim
     zarfı dar: Tracker 650 **0-10°** (dikeyden), DVL-75 0-20°. Ölçülen
     görev koşusunda eğim p95'i 4,51° ve maksimumu 6,21° — yani Tracker
     650 zarfın **kenarında** dolaşıyor ve manevrada kilidi kaybeder.
     `half_angle` koni modeli bunu yakalamaz: huzmeler hâlâ zemini görür,
     ama üreticinin doğruluk iddiası o açıda geçerli değildir. Varsayılan
     `inf` olmasının gerekçesi karar 211'inkiyle aynı: beyan edilmemiş bir
     sınırı sessizce uygulamak eski bütün DVL ölçümlerini geçersiz kılardı.
     Zarf yalnız `auv_2027_tracker650.yaml`'de beyan edilmiş durumda.

309. **Araştırmanın `configs/fields/teknofest_2027.yaml`'ı hedefleyen beş
     satırı uygulanmadı; parametreler sahibi olduğum dosyalara kondu.**
     O dosya bu oturumda başka bir ajanın elindeydi. Karşılıkları:

     | araştırmanın istediği alan | nereye kondu |
     |---|---|
     | `buoy_offset_fraction` (0,02 / 0,05 / 1,0) | `sensors.buoy.offset_fraction`, `auv_2027_samandira.yaml` |
     | `buoy_drag` (C_d 1,0 / 0,1, A 0,0314, rüzgâr 0,6 N) | `sensors.buoy.buoy_cd` / `buoy_area` / `wind_force` |
     | `tether_length_sweep` (50 / 80 / 100 / 150 m) | `tools.faz1_kampanya --sweep kablo` |
     | `model_param_uncertainty: 0.20` | **uygulanmadı**, bkz. karar 310 |

     Şamandıra parametrelerinin saha dosyası yerine sensör dosyasında
     durması aslında **daha doğru**: ofset hatası sahanın değil, ölçüm
     zincirinin bir özelliğidir ve `source` disiplini oraya bağlıdır.
     `tether_length_sweep` ise bir parametre değil bir **koşu kümesidir**;
     konfigürasyona yazılacak bir sayı değil.

310. **`model_param_uncertainty: 0.20` uygulanmadı ve bu bilinçli.** DFKI
     kablonun hidrodinamik parametrelerde ~%20 belirsizlik bıraktığını
     söylüyor ve bizim kablomuz ≥50 m, yani belirsizlik bizde de var.
     Ama tek bir skaler, var olan belirsizlik makinesini (`sigma_pct`,
     `uwsim.params.sampling`) **atlatan** ikinci bir yol olurdu: repoda
     araç parametrelerinin belirsizliği zaten parametre başına beyan
     ediliyor ve Monte Carlo onu örnekliyor. Doğru uygulama
     `configs/vehicles/*.yaml`'daki `d_lin` / `d_quad` bloklarına
     `sigma_pct: 20` yazmaktır ve o dosya bu oturumun kapsamı dışında
     (hidrodinamik katsayı türetme kapsam dışı). Kampanya yine de
     `MissionSetup.overrides` üzerinden sönüm katsayılarını
     süpürebiliyor.

311. **Manyetometrenin `hard_iron`ı MAGYC **sonrası** artığa ayarlandı,
     ham değere değil.** arXiv:2410.13827'nin saha verisi (MBARI ROV
     *Doc Ricketts*, **VN-100 MEMS** IMU — bizim sınıfımız, FOG değil)
     kerteriz standart sapmasını 6,21° -> **0,57°** ölçüyor; eşlik eden
     makale ölü hesap konum hatasını %10 -> %0,5 veriyor. Yatay alan
     25598 nT ile 0,57° = 255 nT enine ofset, 6,21° = 2785 nT. Dosyadaki
     `[180, 180, 120]` tam o enine büyüklüğü veriyor. Ham hâl bir dosyaya
     değil, `uwsim.verify.report.heading_bias_sweep`e ve kampanyanın
     `samandira_kerteriz_ham` kipine kondu: üç kademeyi üç dosyaya
     kopyalamak, aynı sayıyı üç yerde tutmak olurdu.

     Buna karşılık **kalibrasyonun yordamı seçilmeden kazanç garanti
     değil**: aynı makalenin Tablo I'i, bizim planladığımız elipsoit
     uydurmanın dar hareket aralığında (roll ±180°, pitch ±15°, kerteriz
     ±90° — nozullu 14 kg'lık bir araçla sahada yapılabilecek olan budur)
     **ham veriden bile kötü** sonuç verdiğini gösteriyor: 50,842° >
     28,864°. Bu, simülasyonda **modellenmiyor** (kalibrasyon ideal
     varsayılıyor) ve araştırmanın eksik #15'i olarak duruyor.

312. **`current_coupling` yer tutucu kaldı ve kalmak zorunda.** MAGYC'in
     her iki makalesi de sapmaları **sabit** varsayıyor; itici akımının
     dinamik manyetik bozulması (`nT/N`) tam olarak MAGYC'in çözmediği
     şeydir. Ölçülüp itki komutundan ileri beslenmek zorunda. Alan zaten
     vardı (karar 202), değişen tek şey `source` alanının artık bunu
     **söylemesi**: eski metin "ölçülmeli" diyordu, yenisi niçin
     ölçülmesi gerektiğini de yazıyor.

313. **GNSS: `ttff` 30 -> 24 s ve yeni bir aşama (`rtk_convergence`).**
     u-blox ZED-F9P ürün özeti (UBX-17005151) üç ayrı süre veriyor:
     soğuk başlatma 24 s, yardımlı başlatma 2 s, yeniden yakalama 2 s ve
     **RTK yakınsaması < 10 s**. Dördüncüsü modellenmiyordu ve eksikliği
     iyimserdi: fix geldiği anda konum hâlâ metre mertebesindedir,
     santimetre doğruluğu 10 saniye sonra gelir. İki aşamayı tek σ ile
     modellemek 2 saniyede 2 cm vaat etmek olurdu. Yeni alanlar
     `rtk_convergence` (süre) ve `float_sigma` (yakınsamadan önceki hata);
     ikisi de verilmezse eski davranış birebir korunur.

     **Puan sonucu, ve bu bir mimari karardır:** `SP = GP × (kalan/600)`
     ve şartname (a) seçeneği en fazla 5 yüzeye çıkış / toplam 60 s
     veriyor. 24 s × 5 = 120 s > 60 s, yani **ilk fix dışında hepsi sıcak
     başlatma olmak zorunda** ve alıcıya dalış boyunca güç kesilmemelidir.

---

## Şamandıra konum modeli (Öncelik 2)

314. **Yeni sensör `uwsim/sensors/buoy.py`, adı `buoy_sbl.py` değil.**
     Araştırma dosyayı `buoy_sbl.py` diye öneriyordu çünkü Faz 1'in
     önerdiği yol Water Linked UGPS G2'ydi (SBL). Faz 1b o yolu masadan
     kaldırdı (DVL ve akustik konumlandırma alınmayacak) ve geriye
     **kablo geometrisi** kaldı: ölçüm akustik değil, "GPS + derinlik +
     kablo açısı". `sbl` eki olmayan bir ürüne atıf yapardı.

315. **Ölçüm zinciri patentin üçlüsü: boy `L`, derinlik `h`, açı `α`.**
     US8437979B2 (*smart tether*) konumu bu üçlüden hesaplıyor ve
     doğruluğu **0,5-1,5 m, ya da kablo boyunun %2-5'i** bildiriyor. Model
     bunu birebir kuruyor: `r̂ = h·tan(α̂)`, `ψ̂ = ψ + Δψ`,
     `p̂ = p_şamandıra,GPS − r̂·û(ψ̂)`. Hatalar geometrik olarak uygulanıyor,
     bir hata bütçesi **yaklaşıklanmıyor**: testte hatasız parametrelerle
     ölçüm gerçeği birebir veriyor (T50).

316. **Hata bütçesinin üç kalemi ayrı parametre, çünkü üç ayrı şey
     ölçülmemiş durumda.** (a) `angle_sigma`: açı sensörünün kendi
     hatası, yatay hataya `h·sec²(α)·σ_α` olarak girer (derinlikle büyür).
     (b) `offset_fraction`: düz-bölüm varsayımının artığı (sarkma,
     ölçülmeyen gevşeklik), bölüm boyuna oranlı. (c) `azimuth_sigma`:
     kerterizin hatası, yatay hataya `r·σ_ψ` olarak girer. Tek bir
     "position_sigma" alanı (araştırmanın ilk önerisi) üçünü birden
     gizlerdi ve duyarlılık sorusu — hangisi puanı düşürüyor — sorulamaz
     hâle gelirdi.

317. **Azimut hatası birinci mertebe Gauss-Markov, beyaz değil.** URI tezi
     (2019) ofseti *"rüzgâr, akıntı ve derinliğin belirlediği, görece
     tutarlı bir kablo ofseti"* diye tarif ediyor. Beyaz modellemek
     kestirimciye "yeterince uzun ortalarsan düzelir" demek olurdu ve
     ölü hesap sürüklenmesini belirleyen tam olarak ilintili bileşendir
     (`velocity_aid` ve `gnss`'in bias ayrıklaştırmasıyla aynı aile).
     `azimuth_tau = 300 s` bir **tahmindir**, ölçülmedi.

318. **Şamandıranın gerçek ofseti kablo statiğinden geliyor, bir
     parametreden değil.** `uwsim/environment/cable.py`'nin `solve_static`
     zincir çözücüsü yeniden kullanıldı; eklenen tek şey
     `CableShape.tension_base` oldu — **yüzey ucundaki sınır koşulu**.
     Eski model yüzey ucunu *sabit* kabul ediyordu, yani şamandıranın
     serbest yüzdüğünü hiç görmüyordu (araştırma eksik #12). Yeni
     koşul: yüzeyde serbest yüzen bir şamandıra için kablonun o uca
     uyguladığı yatay kuvvet, şamandırayı süren sürüklemeyi dengelemek
     zorundadır. `buoy_offset()` bu dengeyi ikiye bölmeyle çözüyor;
     artık ofsette monoton olduğu için güvenli.

319. **Sürüklemenin baskın terimi akıntı değil, aracın kendi hızıdır.**
     İlk yazımda yalnız `current_at(env, ...)` kullanılmıştı ve durgun
     suda ofseti **sıfır** gösteriyordu — geometrinin tamamını kaçıran bir
     hata. Şamandıra aracı takip eder, yani su ona araç hızının tersi
     yönde akar: bağıl akış `v_akıntı − v_araç`. 0,5 m/s'lik seyirde
     durgun suda bile 4 N'luk sürükleme var. Yön de buradan gelir
     (şamandıra kıç tarafa yatar) ve Aday B'nin — açı ölçülmüyor, azimut
     rotadan okunuyor — dayandığı varsayım tam budur.

320. **Kısa dikey bölüm (12 m) ile şartnamenin ≥50 m'lik kablosu ayrı
     tutuldu.** Ofset hatası **toplam** kablo boyuyla değil, şamandıra
     ile araç arasındaki kısa bölümle orantılıdır; kıyıya giden gevşek
     bölüm geometriye girmez. `segment_length` ile `cable.length`
     ayrışırsa `BuoyPosition` **hata veriyor**: iki yerde ayrı yazılan bir
     boy, zamanla sessizce ayrışır (karar 199'un aynı gerekçesi).

321. **Şamandıra `update_gnss`i yeniden kullanıyor, kendi güncellemesini
     yazmıyor.** Ölçüm modeli birebir aynı (yatay konum, dikey bileşen
     yok). Eklenen tek şey `name` argümanı: iki **bağımsız** kaynağın
     reddedilen güncellemelerini tek kovaya yazmak, onları tek kaynak
     gibi gösterirdi (karar 201). `REJECT_CHANNELS`a `buoy` **sona**
     eklendi ki var olan sütun indisleri kaymasın.

322. **Şamandıranın beyan ettiği σ ofsetle büyüyor.** Azimut payı `r·σ_ψ`
     olduğu için sabit bir σ, şamandıra 1 m'deyken de 10 m'deyken de aynı
     güveni iddia etmek olurdu. Filtre şamandıranın uzaklaştığını
     **görmek** zorunda, yoksa NIS kapısı büyüyen artığı reddeder ve
     karar 202'nin kilitlenme döngüsü geri gelir.

323. **Patentin "%2-5" bandı bizim geometrimizde doğrudan geçerli değil;
     geçerli olan mutlak bandı (0,5-1,5 m).** Ölçülen çelişki: 12 m'lik
     bir bölüm için %2-5 = 0,24-0,60 m, yani patentin **mutlak** bandının
     altında; ikisi ancak L ≈ 25-30 m için uyuşuyor. Sebebi geometrik:
     seyir hızında kablo gerilir ve ofset bölüm boyuna yaklaşır (12 m
     bölüm, 5 m derinlik, 0,6 m/s -> ~10,6 m). Azimut hatası yatay hataya
     **ofsetle** çarpılarak girer, bölüm boyunun bir kesriyle değil. Yani
     %5'i tutturmak için azimutun **3,3°**'ye, %2'si için **1,3°**'ye
     bilinmesi gerekiyor — patentin hiçbir yerde söylemediği bir şart.
     T50 bandın kendisini değil **bandın gerektirdiği azimut
     doğruluğunu** sabitliyor.

---

## Modele dayalı ölü hesap ve akıntı (Öncelik 1 ve 3'ün kesişimi)

324. **Yatay akıntı filtre durumuna eklendi (+2 durum, `estimate_current`),
     varsayılan kapalı.** `velocity_from_thrust` **suya göre** hız verir;
     onu yere göre hızmış gibi filtreye vermek akıntıyı sessizce sıfır
     varsaymaktır ve 0,3 m/s'lik bir akıntı 10 dakikada 180 m eder — varış
     yarıçapının 45 katı. Yeni ölçüm `Eskf.update_water_velocity`:
     `v_b,su = Rᵀ(v_n − c_n)`, Jacobian'ı `update_dvl`inkinin aynısı artı
     `H_δc = −Rᵀ[:, 0:2]`. Akıntı **en sona** eklendi ki `IDX_BM`nin
     indisleri kaymasın; kapalıyken `update_water_velocity` birebir
     `update_dvl`e indirger (T51 bunu sabitliyor). Zaman sabiti 3600 s,
     DFKI FlatFish'ten; süreç gürültüsü `2σ²dt/τ`, yani durum rastgele
     yürüyüşe kaçmaz (T51 kararlı hâl σ'sını ölçüyor).

325. **Akıntı gözlenemezliği koşulabilir bir test oldu (T51).** Yalnız
     suya göre hız ölçülürken akıntı hızı ile SINS hız hatası
     **eşleşiktir**: filtre yanlış bir hızla başlatılır ve akıntıyı sıfır
     sanırsa, suya göre hız ölçümü bu kombinasyonu birebir doğrular,
     artık sıfırdır, hiçbir şey düzeltilmez. Bedeli sessiz bir konum
     sürüklenmesidir. Yere göre ikinci bir kaynak (optik akış ya da
     şamandıra) eklenince ayrım çözülüyor — DFKI'nin kendi cümlesi: ADCP
     yokken akıntı, model hızı ile DVL hızı **farkından** kestiriliyor.
     Bu, mimarinin neden üç katmanı birden gerektirdiğinin kanıtıdır:
     Katman 2 tek başına yalnız yanlış değil, **düzeltilemez** yanlıştır.

326. **Akıntı durumu açıkken model ölçümü birincil yardımla aynı anda
     veriliyor; kapalıyken eski `elif` davranışı sürüyor.** Gerekçe
     doğrudan 325'ten: akıntı durumdayken iki ölçüm farklı büyüklükleri
     ölçüyor (biri yere, diğeri suya göre hız) ve akıntı tam olarak
     farklarıdır. Akıntı durumda değilken ikisini aynı anda vermek, aynı
     büyüklüğün iki bağımlı kestirimini bağımsız sanmak olurdu — eski
     yorumun söylediği şey.

327. **Kablo parametreleri ölçülen değerlerle değişti ve iki yeni alan
     kazandı.** `diameter` 0,008 -> **0,0076** (Blue Robotics Fathom ROV
     Tether'in ölçülen çapı, Khanmeh ve ark., *Sci Data* 2025;13:35).
     Yeni `bending_stiffness` 0,54 N·m² ve `axial_stiffness` 4,3e4 N
     (aynı kaynak). **Çözücü ikisini de kullanmıyor** ve bu dosyada
     yazılı: zincir bir ip modelidir (moment taşımaz) ve boyu sabit
     kabul eder. Değerlerin orada durma gerekçesi, ihmalleri
     **ölçülebilir** kılmak: 7 N'luk gerilimde uzama %0,016, yani eksenel
     ihmal doğru; eğilme ihmali için `shortcut:` işareti kondu.

---

## Kapsam ve kalan yer tutucular

328. **`uwsim/io/bridge.py`: ArduSub'un DVL yolu `VISION_POSITION_DELTA`,
     `VISION_SPEED_ESTIMATE` değil.** Copter tarafında hız mesajları var
     ve `VISO_TYPE 2` ile kullanılıyor, ama ArduSub o yolu desteklemiyor —
     köprüden `VISION_SPEED_ESTIMATE` yollamak **sessizce hiçbir şey
     yapmazdı**. Şamandıranın fix'i ise araca dışarıdan gelen bir GPS'tir
     ve `GPS_INPUT`a eşlendi (`HIL_GPS` HIL kipine aittir, gerçek uçuşta
     kullanılmaz).

329. **Hâlâ yer tutucu kalanlar, ve niçin.** Bu liste kısaldıkça değil,
     **doğru kaldıkça** değerlidir (HANDOVER §6'nın kendi kuralı):

     | alan | durum | niçin ölçülemedi |
     |---|---|---|
     | `imu.*` gürültü yoğunlukları | YER TUTUCU | A1 Allan varyansı ölçülmedi; donanım gerekiyor |
     | `depth.*` (bias_pa, noise_density) | YER TUTUCU | Bar30 datasheet'i taranmadı (kapsam dışı) |
     | `mag.current_coupling` | YER TUTUCU | itici akımı ölçülmeli; MAGYC çözmüyor (karar 312) |
     | `mag.noise_density` | YER TUTUCU | datasheet taranmadı |
     | `buoy.angle_sigma` | **ölçülmemiş**, 1° varsayıldı | Viel ve ark. 2023'ün sayıları okunamadı (üç HAL aynası bot engelinde); BNO055 için tek bulgu forum anekdotu |
     | `buoy.azimuth_sigma` | **hiçbir kaynakta yok** | araştırmanın "en zayıf halka"sı; süpürülmek üzere kondu (karar 316) |
     | `buoy.azimuth_tau` | TAHMİN (300 s) | URI tezi "görece tutarlı" diyor, sayı vermiyor |
     | `buoy.cable.mass_per_length` | YER TUTUCU | Fathom için yayınlanmış bir değer bulunamadı |
     | `akis/vio.bias_tau` | TAHMİN | sahne değişim ölçeği ölçülmedi |
     | `akis/vio.min_altitude` | TAHMİN (0,3 m) | odak sınırı; araştırma bu alanı açıkça "değişmedi" bırakıyor |
     | `vio.sigma_v` | TAHMİN | ATE'den geri çıkarılabilir ama çıkarım yapılmadı |
     | `tracker650.beam_sigma` | **türetme** | üretici σ vermiyor; <1 m/dk sürüklenmeden geri çıkarıldı |
     | `altimeter.sigma` | YER TUTUCU | ölçülmedi; `noise_fraction` baskın |
     | `*.latency`, `*.jitter` | YER TUTUCU / TAHMİN | veri yolu ölçülmedi |

330. **`auv_2027_tracker650.yaml` bir senaryodur, bir plan değil.** DVL
     alınmayacak kararı geçerli (`dvl-satin-alinmayacak`). Dosyanın
     durma gerekçesi "DVL alınsaydı ne olurdu" sorusunun ölçülebilir
     kalması. İçinde bir model sınırı da yazılı: gerçek ürün **üç**
     hız sensörlü, model dört huzmeli Janus kuruyor — geometri tam değil,
     açısal anizotropinin mertebesi doğru.
