# Tasarım kararları — Faz 2 eki (algılama ve optik)

`docs/DECISIONS.md` ile aynı kalıpta, ayrı dosyada: Faz 2'de üç ajan
aynı depoda çalıştı ve `DECISIONS.md` başkasının elindeydi. Numaralandırma
**400'den** başlıyor, böylece ana dosyayla çakışma olmaz. Birleştirme
Faz 2 bittikten sonra yapılmalı.

Kapsam: `uwsim/perception/` (yeni paket), `uwsim/mission/detection.py`
(genişletme), `tools/optics_trade.py`, `tools/optics_campaign.py`,
`tests/test_t51_optics.py`, `docs/ARASTIRMA_FAZ2_RENDER.md`.

Ölçümler: `docs/VALIDATION_FAZ2_EK.md`.

## M14 — su altı optiği ve tespit olasılığı

400. **Tespit artık bir olasılıktır; zamanlama vekili silinmedi.**
     Karar 149-152'nin `DetectionModel`i bir **zamanlama** modelidir ve
     SIM_SPEC_2 §8.2 onu açıkça "algılama başarımı iddiası değildir"
     diye işaretliyor. Şartnamenin 100 puanının **30'u** tespitte
     (Tablo 3: 15 + 15) ve bu 30 puan simülasyonda **hiç** temsil
     edilmiyordu. `uwsim/perception/optics.py` onun yerine geçebilen
     bir olasılık modeli veriyor: sönüm -> görünür kontrast -> piksel
     boyu -> olasılık -> oran.

     Eski model **silinmedi** ve silinmemeli. Gerekçe ölçümdür: iki
     modelin aynı koşuda yan yana koşturulabilmesi, optik modelin
     getirdiği farkı ölçmenin tek yolu. `tools/optics_campaign.py`in
     `vekil` kipi bu kıyas tabanıdır.

401. **Zincirin son halkası yine bir orandır (karar 149 korunuyor).**
     Optik model kare başına bir olasılık `P` üretiyor, ama onu
     doğrudan adıma uygulamak karar 149'un çözdüğü hatayı geri
     getirirdi. Dönüşüm:

         lambda = independent_hz * (-ln(1 - P_kare))
         P(dt)  = 1 - exp(-lambda*dt)

     `independent_hz` kamera kare hızı **değildir** (YER TUTUCU 2.0 Hz):
     30 fps'de ardışık kareler aynı bakış açısından aynı sahneyi görür
     ve bağımsız Bernoulli denemesi değildir. 2 Hz, "araç yarım
     saniyede kayda değer biçimde yer değiştirir" varsayımıdır.
     Tespit **menzili** bu sayıya logaritmik, tespit **süresi**
     doğrusal bağlıdır; yani yanlış olması menzil cevaplarını bozmaz,
     süre cevaplarını bozar.

402. **Kipler arası geçiş `DETECTION_MODE` + `make_detection_model()`.**
     Varsayılan `"surrogate"`: bu dosyayı okuyan hiçbir mevcut test ve
     hiçbir mevcut ölçüm değişmez. Bu bilinçli: optik model bütün M9-M13
     ölçümlerini geçersiz kılacak kadar sert bir değişiklik (bkz. karar
     406) ve o geçersiz kılmanın **ne zaman** olacağı bir karardır,
     bir yan etki değil.

     shortcut: anahtar yalnız `make_detection_model()` çağrılan yerde
     geçerli. `uwsim/mission/run.py:289` hâlâ doğrudan `DetectionModel()`
     kuruyor (o dosya Faz 2 boyunca başka bir ajanın elindeydi), yani
     `run_mission` anahtarı görmüyor. Doğru düzeltme `MissionSetup`e
     `detection: str = "surrogate"` alanı eklemek; ölçüm betikleri o
     güne kadar `uwsim.mission.run.DetectionModel`i geçici olarak
     değiştiriyor.

403. **Yeni model eskinin arayüzünü taşıyor, ondan türemiyor.**
     `OpticalDetectionModel` `DetectionModel`den **miras almıyor**;
     aynı yöntem adlarını (`rate`, `probability`, `expected_time`,
     `half_fov`, `confirm_time`) taşıyor. Sebep: iki modelin ortak bir
     alanı yok -- biri `rate_max` ve `visibility` taşıyor, diğeri su,
     obje, kamera ve fener nesneleri taşıyor. Ortak taban sınıf
     yalnızca yöntem adlarını paylaşırdı, yani hiçbir şey. `Protocol`
     de yazılmadı: `DetectionTracker` ikisinden de yalnız üç şey
     istiyor ve tür ipucu `object`e gevşetmek bir soyutlama eklemekten
     ucuz.

404. **Bulanıklık -> sönüm -> görüş halkası yer tutucu DEĞİL, ve bu
     iki bağımsız kaynağın uyuşmasıyla kanıtlanıyor.**
     Gould v.d. (2020, *Remote Sens.* 12:553) Denk. 2:
     `c(532) = 0.78038*NTU + 1.67585`, R² = 0.96. Denk. 1:
     `HDV = 4.55/[0.9*c + 0.081]` m.

     Faz 1 (Eksen 8) bambaşka kaynaklardan (i2s, *Sensors* 18:4476,
     saha ölçümleri) "liman 4-8 NTU -> görüş 0,5-1 m" buluyordu. Bu
     zincir 4 NTU'da **1.03 m**, 8 NTU'da **0.63 m** veriyor. İki yol
     bağımsız ve aynı sayıya çıkıyor. `tests/test_t51_optics.py`
     bunu kilitliyor; test kırılırsa model tek bir makaleye bağlanmış
     demektir ve halka yer tutucuya döner.

     Bağıntının sınırı yine de yazılı: Mississippi Sound'un sediman
     bileşimine kalibre ve **kesişimi sıfır değil** (0 NTU'da c = 1.68
     1/m), yani berrak suya ekstrapole **edilemez**.

405. **`Kd/c` oranı Gould Denk. 1'in katsayısından türetildi, ölçülmedi.**
     Kontrast `exp(-(c - Kd)*r)` ile söner (Duntley 1952). Gould'un
     paydasındaki `0.9*c` terimi kontrast sönümünün `c`nin %90'ı
     olduğunu söylüyor, yani `Kd ~ 0.1*c`. Davies-Colley (2008)
     yalnız `Kd <= c` sınırını veriyor, oranı vermiyor. Berrak suda
     oran 0.3-0.5'e çıkar; bulanık suda saçılma baskın olduğu için
     düşüktür. Bu bir **türetmedir**, ölçüm değil.

     Aynı denklemden çıkan ikinci sonuç `contrast_th`nin neden yer
     tutucu işaretli olduğunu söylüyor: Duntley zincirinde siyah bir
     hedefin (C0 = 1) görüş menzili `ln(1/C_esik)/(c - Kd)`; Gould
     `4.55/(c - Kd)` verdiğine göre örtük eşik kontrast
     `exp(-4.55) = 0.0106`. Yani Gould **insan gözünü** modelliyor.
     Varsayılanımız 0.05 bir CNN yer tutucusudur ve insan gözünden
     1.5 kat kötüdür.

406. **Ölçülen en pahalı bulgu: mevcut görev profilinde tespit fiziksel
     olarak imkânsız.** `MissionProfile.search_depth = 4.0` m ve
     `configs/fields/teknofest_2027.yaml -> bottom_depth = 20.0` m,
     yani arama irtifası **16 m**. Obje deniz dibine sabitli (Madde
     7.2.1). Liman suyunda (6 NTU) tespit olasılığı **1.5 m**
     irtifada bile sıfır; tespitin mümkün olduğu en yüksek irtifa
     ~0.5 m.

     Eski zamanlama vekili bunu **gizliyordu**: yalnız yatay mesafeye
     bakıyor, irtifayı hiç görmüyor ve `visibility = 8.0` m varsayıyor
     (Faz 1 ölçtü: liman suyunda 0,5-2 m). Yani 30 puanlık kalemin
     simülasyonda "alınıyor" görünmesinin sebebi modelin iyimser
     olması değil, **yanlış büyüklüğe bakmasıydı**.

     Sonuç bir görev mantığı değişikliği gerektiriyor (arama irtifası,
     `search_altitude`in açılması, desen şerit aralığı) ama bu kararın
     kapsamı dışında: ilgili dosyalar (`autonomy.py`, `run.py`) Faz 2
     boyunca başka ajanların elindeydi. Ölçüm `VALIDATION_FAZ2_EK.md`
     §0'da, sıradaki iş olarak işaretli.

407. **Kamera açısı: 20° eğim; kazanç FOV sınırında, maliyet her yerde.**
     Ölçüldü (0.4 m irtifa, 6 NTU): aşağı bakan koni yatayda yalnız
     0.31 m'ye ulaşıyor, kontrast sınırı ise 0.51 m'de. Eğim koniyi
     öne yatırıp aradaki farkı kazandırıyor -- 0° -> 20° arasında
     tespit penceresi 0.30 m'den 0.51 m'ye (**+70%**), yanal yakalama
     ±0.18 m'den ±0.31 m'ye (**+72%**) çıkıyor. 20°'den sonra koni
     zaten kontrast sınırına dayandığı için kazanç **duruyor**, ama
     yanal tarama `cos(egim)` ile küçülmeye devam ediyor (20°'de -5%,
     60°'de -50%) ve 50°'den sonra **yakın alan kayboluyor**: araç
     objenin tam üstünden geçerken onu göremez hale geliyor.

     Yani takas simetrik değil: 15-30° bandında kazanç var maliyet
     yok, 40°'den sonra maliyet var kazanç yok. Öneri **20°**.

408. **Fener lümeni kontrastı değiştirmez; doygunluk noktası pozlamadır.**
     Eş eksenli bir fenerde objeden dönen ışık da sudan geri saçılan
     perde ışığı da lümenle **aynı oranda** ölçeklenir, yani oranları
     sabittir. Model bu yüzden lümeni `apparent_contrast`e hiç
     sokmuyor ve `tests/test_t51_optics.py` bu yapısal seçimi
     kilitliyor: 500 lm ile 12000 lm aynı tespit menzilini veriyor.

     Lümenin işi pozlamadır: `E = (L/Omega)*exp(-c*R)/R²`. Gereken
     lümen (0.5 m menzil, 1-8 NTU): **134-2059 lm**. Doygunluk noktası
     tam olarak bu sayıdır -- üstündeki her lümen kontrasta sıfır
     katkı, bataryaya tam maliyet.

     Literatür taramasında nicel bir "lümen -> menzil" **ölçümü
     bulunamadı**; bulunan bütün kaynaklar niteliksel olarak aynı şeyi
     söylüyor. Bu argüman bu yüzden bir **fizik çıkarımıdır**, bir
     ölçüm değil, ve `required_target_lux = 50 lx` YER TUTUCU'dur.

409. **Fener yerleşimi: ayrım kontrast menzilini çarpar, biçim doygun.**
     Ölçülen iki uç nokta (USPTO 7940444): bitişik aydınlatma ~1-2
     sönüm boyunda, ayrılmış (flood) aydınlatma ~3 sönüm boyunda
     çalışıyor. Aradaki eğri **ölçülmedi**; model Michaelis-Menten
     biçimi kullanıyor (`separation_half = 0.25 m` YER TUTUCU).

     Ölçülen sonuç (6 NTU, 0.5 m irtifa): eş eksenli fenerde tespit
     menzili **0.000 m** -- yani tespit hiç olmuyor. 0.10 m ayrımda
     0.248 m, 0.25 m'de 0.417 m, 0.60 m'de 0.536 m. Kontrast cinsinden
     0.3 m menzilde: ayrım yokken C = 0.108, 0.25 m'de C = 0.191
     (**1.77 kat**), 0.50 m'de C = 0.214 (**1.99 kat**).

     Yani fener yerleşimi bir ince ayar değil, **tespitin olup olmaması**:
     14 kg'lık bir araçta mümkün olan ~0.25-0.40 m ayrım, eş eksenli
     yerleşimle tespitsiz kalan bir sistemi çalışır hale getiriyor.
     Doygunluk 0.4 m'den sonra belirginleşiyor ve 0.6 m'nin ötesi
     gölgelemeye girer (modellenmiyor).

410. **Çözünürlük değil kontrast sınırlıyor; obje boyutu neredeyse
     önemsiz.** 0.5 m irtifada obje boyunu 0.30 m'den 0.60 m'ye
     çıkarmak tespit menzilini **hiç** değiştirmiyor (piksel zaten
     fazlasıyla yeterli: 0.3 m obje 0.5 m'de ~30 çevrim, `n50` 8).
     Obje kontrastını 0.6'dan 0.2'ye düşürmek menzili **sıfırlıyor**.

     Çözünürlük ancak obje 0.05 m'ye inerse ve `n50` 16 olursa
     bağlayıcı hale geliyor. Pratik sonuç: "obje büyük olsun"
     beklentisi boşa; belirleyici olan **rengi**, ve rengi
     duyurulmadı (Madde 7.2.1). `target.contrast` bu yüzden modelin
     en tehlikeli bilinmeyeni.

411. **Suda FOV daralması `tan` değil `sin` ile (Snell).**
     Bilgisayarlı görüde yaygın yaklaşım "efektif odak uzaklığı n ile
     çarpılır" (Jordt-Sedlazeck & Koch), yani
     `tan(theta_su) = tan(theta_hava)/n`. Bu Snell'in **küçük açı**
     açılımıdır. 69°'lik D435 için iki biçim 54.5° ve 50.3° veriyor
     (%8 fark) ama 110°'lik ZED 2i için 93.9° ve 75.8° (%24 fark) ve
     `tan` biçimi **iyimser** taraftadır. Geniş açılı kamera
     kullandığımız için Snell alındı.

     Bu bir uyumsuzluk yaratıyor: ekibin raylib projesi
     (`src/CameraProfile.h`) `tan` biçimini kullanıyor. İki aracın
     tarama genişlikleri karşılaştırılırken hatırlanmalı; render
     motoru köleleştirilirken aynı biçime getirilmeli.

412. **Yanlış pozitif modellendi ama puanlayıcıya bağlanmadı.**
     `false_positive_rate()` bulanıklıkla doğrusal artan bir oran
     veriyor (mutlak değeri YER TUTUCU). Puanlayıcıya bağlanmadı,
     çünkü `uwsim/mission/scoring.py` Faz 2 boyunca başka bir ajanın
     elindeydi ve "yanlış karede işaretleme" puanı hâlâ yalnız
     kestirim hatasından okunuyor (karar 231).

     Modelin gerekçesi ölçümdür: o 15 puanlık kalemin **iki** kaybetme
     yolu var -- filtre sapması (karar 231) ve dedektörün yanlış yere
     işaret koyması -- ve ikincisi bugün hiç ölçülmüyor. Oranın
     bulanıklıkla artması ekibin kendi gözlemine dayanıyor: raylib
     projesinde CNN kadraj dışında şerit uyduruyordu ve klasik-CV
     geçerlilik kapısı o yüzden eklendi.

413. **Render motoru: yeni motor kurulmayacak, ekibin kendi raylib
     projesi köleleştirilecek.** Gerekçesi ve karşılaştırma tablosu
     `docs/ARASTIRMA_FAZ2_RENDER.md`. Özeti: ana oturumun eklediği
     ağırlıklı ölçüt (dış saate kölelik + kendi fiziğini kapatabilme)
     Stonefish'i, HoloOcean'ı ve Gazebo'yu eliyor; Stonefish ikinci
     kez eleniyor çünkü headless (console) kipi **görüş sensörü, ışık
     ve dalga simüle edemiyor**, yani bizim üç amacımızın da istediği
     tek şeyi -- pikseli -- CI'da vermiyor. raylib'in kendi fiziği hiç
     olmadığı için dış saate kölelik bir uyarlama değil varsayılan
     hali, ve su altı sönümü (`shaders/water.fs`:
     `col *= exp(-uAtten*dist)`) zaten yazılmış durumda.

     ArduSub SITL bağlantısı **render motorunun işi değil**:
     `uwsim/io/bridge.py`in işi. Bu ayrım yapıldığında Gazebo'nun tek
     üstünlüğü (`ardupilot_gazebo` lockstep) render seçimiyle
     ilgisizleşiyor.

     Tahmin: ~9,5 adam-günü (dökümü aynı belgede). En belirsiz kalem
     Jetson'da EGL/DRM + GLSL ES çevrimi.
