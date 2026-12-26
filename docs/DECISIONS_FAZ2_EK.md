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

---

## Görev gerçekliği düzeltmeleri (2026-12-26)

Ortak sebep: puan, aracın **gerçekten yaptığından** değil, kendi
sandığından ya da yüzeyde bulunmasından okunuyordu. Bu bölümden önceki
bütün kampanya puanları bu hataları taşır ve yenileriyle kıyaslanamaz.
Sınamalar: `tests/test_t53_gorev_gercegi.py`.

414. **Tespit gerçek duruştan yapılır.** Eski kod tespit olasılığını
     kestirilen konumdan hesaplıyor ve her karede, merkezde bir obje
     varsayıyordu: sapmış filtre boş suda tespit yapıp puan alıyordu.
     Artık `ObjectCamera` bir sensördür; gerçek konum, yönelim ve
     irtifadan görür, otonomi yalnız `camera.object` kanalını okur
     (T16). Objenin yeri `MissionSetup.object_offset` ile karenin
     içinde kaydırılabilir. Görüş mesafesinin ötesinde oran sıfırdır;
     sönümün kuyruğu objeyi seyirde 25 m'den gösterebiliyordu.

415. **Varış 1 m'ye kadar yaklaşılarak bitirilir** (`ARRIVAL_CAPTURE`).
     Kabul yarıçapı 4 m'dir, ama yarıçapın kenarında duran araç bütün
     kestirim hatasını puan kaybına çevirir. Yüzeye çıkarken de hedefin
     üstünde tutunulur; akıntı çıkış boyunca aracı sürüklüyordu.

416. **Derinlik ölçümü susturulamaz.** Ölçüldü: itki modeli %15 yanlış
     ve dip 8 m iken araç yüzeyde duruyor, kendini 22 m'de sanıyordu.
     Zincir: kaçan bir iskandil yankısı irtifa halkasını susturuyor,
     itki ani zıplıyor, itkiden türeyen dikey hız filtreyi sürüklüyor,
     NIS kapısı da basınç ölçümünü reddediyordu. Üç önlem alındı:

     | önlem | tek başına en büyük derinlik hatası (25 s) |
     |---|---|
     | hiçbiri | 11,89 m |
     | derinlik için yeniden kilitlenme (karar 201 ailesi) | 0,29 m |
     | son yankıyı `max_age` boyunca derinlik farkıyla taşıma | 0,07 m |
     | itki modelinin dikey ekseni bilgisiz (`MODEL_HEAVE_SIGMA`) | 0,01 m |

     Üçü de duruyor, çünkü farklı arızaları kapatıyorlar. Dikey eksenin
     bilgisiz bırakılması ayrıca doğrudur: orada itki hareketi değil net
     kaldırmayı dengeler. (Karar 421'in modeli dikey hız hiç üretmez.)

     Gerçek araç için sonucu: basınç sensörünü reddedebilen bir filtre
     araca konmamalı.

417. **Araca takılı GPS için plana iki konum durağı eklendi**
     (`default_plan(gnss_stops=True)`): Kare 1'den ve varıştan 20 m önce.
     Kare 1'deki zorunlu çıkışta da konum beklenir. Toplam beş çıkış, üç
     bekleme (Madde 7.3.1: en çok 5 çıkış, 60 s). Şamandıralı seçenekte
     ek çıkış yasak olduğu için varsayılan plan durak içermez.

     İki ölçülmüş hata düzeltildi. (a) Alıcının sıcak başlangıç süresi
     120 s yer tutucusuydu ve her durakta soğuk başlangıç yaşatıyordu;
     u-blox kılavuzu (UBX-18010802 R12, §3.16) 4 saat veriyor. (b)
     Bekleme faz başından 25 s sayılıyordu; 7 m'den çıkış 14 s, RTK 12 s
     sürdüğü için araç konumu her durakta ~1 s ile kaçırıyordu. Bekleme
     artık yüzeye varınca sayılır; durak hatayı 1,8 m'den 0,01 m'ye
     indiriyor.

     **Durakların yeri.** Beş çıkışın üçü zorunlu olduğu için üç bacaktan
     biri duraksız kalır. Aynı 8 tohum:

     | iki durak | konum beklenen zorunlu çıkış | ortalama puan | varış |
     |---|---|---|---|
     | Kare 1 ve Kare 2 öncesi | Kare 2 | 62,5 ± 10,8 | %38 |
     | **Kare 1 ve varış öncesi** | Kare 1 | 78,8 ± 8,5 | %75 |

     Dönüş bacağı en uzunudur (81 m) ve varış 30 puanla süre puanının ön
     şartıdır. İlk plan (Kare 2 ve varış öncesi) Kare 1'e düzeltmesiz
     gidiyor ve 9,7 m'ye varan hatayla giriyordu: o bacakta akıntı daha
     öğrenilmemiştir.

418. **Puan yüzeyde bulunmaya değil, su altından çıkışa verilir.**
     "Karelere su yüzeyinden gidilemez" (Madde 7.3.1). Dalamayan araç
     bütün parkuru yüzeyden gezip 100 puan alıyordu. Yüzey bütçesi de
     varışta kesilir: bitişten sonraki bekleme ihlal değildir.

419. **Şerit aralığının 1,5 m tabanı kalktı** ve kare araması obje
     bulununca biter. Taban, 0,4 m irtifada 0,57 m tarayan kamera için
     karenin çoğunu taranmamış bırakıyordu (`docs/VALIDATION_FAZ2_EK.md`
     §7). Görev bitince koşu da biter (`run_closed_loop(stop=...)`).

420. **Kampanyalar `tools/kampanya.py`de toplandı.** Her koşu bittiği anda
     yazılır; kesilen kampanya aynı komutla sürer. Bütün kipler aynı
     zorlaştırılmış dünyada koşar. Dip derinliği (8 m), akıntı (0,14 m/s)
     ve model hatası (%15) **varsayımdır**; ölçüm gelince değişmeli.

421. **İtki modeli dönüşü ve ataleti bilir** (`ThrustVelocityModel`).
     Eski model kararlı hâl varsayıyordu: araç anında hızlanıyor ve
     dönerken yana kaymıyordu. Sonuç: kamera kilidi geri gelince filtre
     modelin geçici hatasını akıntı sanıp konumu 2 s'de 2 m itiyor,
     ardından gerçeğe 0,5 m yakın olan şamandıraya uymuyordu; kare
     içindeki çıkışlar kaçıyordu. Dönüş hızı jiroskoptan bilindiği için
     savrulma (`m·u·r`) hesaplanabilir.

     | gerçeğe göre hata (standart sapma, 3 koşu) | ileri | yanal |
     |---|---|---|
     | kararlı hâl | 0,15-0,18 m/s | 0,08-0,11 m/s |
     | dönüş + atalet | 0,033-0,035 m/s | 0,020-0,027 m/s |

     Görevin ilk bacağında (3 kip, 8 koşu) ortalama p95 konum hatası
     3,0 m'den 2,5 m'ye, Kare 1 çıkışındaki hata 2,4 m'den 1,1 m'ye indi.

     **Denendi, alınmadı:** model hatası ~2 s ilintili olduğu için σ'yı
     `√(2τ/Δt)` ile büyütmek. Kuramda doğru, ama kamera körken modelin
     hızı tutma gücünü de zayıflatıyor: GPS kipinde p95 3,5 m'den
     6,6-10 m'ye çıktı.

422. **Kablo zinciri sade sayılarla hesaplanır.** Şamandıralı koşunun
     %28'i `_chain_from_tension` içindeki küçük numpy vektörlerine
     gidiyordu. 60 rastgele ofset çözümünde 26,1 s yerine 3,3 s, sonuç
     farkı sıfır.

423. **Sabitlenmiş RTK konumu reddedilmez.** Uzun körlükten sonra filtre
     kendinden fazla emin olabiliyor: hata 2,7 m iken beyanı 0,47 m'ydi,
     NIS kapısı doğru konumu aykırı sayıp atıyor, araç düzelmeden
     dalıyordu. σ ≤ 0,1 m olan ölçüm kapıya takılırsa konum belirsizliği
     fark kadar açılır ve ölçüm yeniden verilir. Yakınsamamış çözümde
     kapı aynen çalışır. Aynı 8 tohumda ortalama puan 78,8 ± 8,5'ten
     84,4 ± 8,4'e çıktı; fark bu örnekte gürültünün içinde, kararı
     taşıyan reddedilmenin kendisidir.

     Sınırı: tek yanlış RTK çözümüne de inanılır (yansımada olur).
     Simülasyonda yanlış sabitlenme yoktur; araçta ardışık iki tutarlı
     fix istemek gerekebilir.

424. **Arama irtifası hız kamerasının odak sınırının üstünde kalır:
     0,4 m değil 0,5 m.** Kamera gövdenin 0,15 m altında; 0,4 m'de dipten
     0,25 m kalıyor ve `min_altitude` 0,3 m. Ölçüldü: 8 koşunun hepsinde
     arama boyunca **tek geçerli hız ölçümü yok**. Araç aramayı itki
     modeliyle yapıyor, konum kuzeye ortalama 0,9 m kayıyor ve sarmal
     objenin yanından geçiyordu. 0,5 m'de kayma kayboluyor.

     Aynı araştırmada bulunan iki hata daha düzeltildi:

     * `in_field_of_view` aşağı bakan kameraya **pruva kerterizi** kapısı
       uyguluyordu (|ψ| ≤ yarım FOV). Tam altta, hafif yanda kalan obje
       görünmez sayılıyordu. Artık gerçek eğik koni: obje doğrultusu ile
       eksen arasındaki açı.
     * Arama şeritleri seyrin 6 m'lik bakış mesafesiyle takip ediliyordu;
       3 m'lik şeritte araç hatta hiç oturmuyordu. Aramada 1 m
       (`SEARCH_LOOKAHEAD`) ve dönüşte `cos(yön hatası)` ile yavaşlama.

     Adım adım etki. 8 tohumun kayıtlı gerçek izi × 400 rastgele obje
     yeri, 6 NTU; standart hata ±0,03:

     | adım | tespit |
     |---|---|
     | kampanyadaki hâl (`081afe8`) | %34 |
     | + gerçek görüş konisi | %48 |
     | + arama takibi | %52 |
     | + merkezden dışa sarmal (karar 425) | %59 |
     | + 0,5 m irtifa | %78 |

     Bu izler yalnız Kare 1'dir. Kare 2'de konum hatası daha büyük; iki
     kare birlikte hesapla %68, tam görevde ölçülen 11/16 (eskiden 8/16).

     İz hesabı kampanyayla sınandı: ilk 8 tohumda objesi Kare 1'de olan
     beş koşunun beşinde de bulundu/bulunmadı sonucu aynı.

     **Kalan sınır konum hatasıdır, desen değil.** Yarı genişlik 1,5-2,4 m,
     halka aralığı 0,5-0,8 m ve hız 0,25-0,45 m/s tarandı (kinematik,
     kayıtlı konum hatalarıyla): en iyi on seçeneğin hepsi %68-71.
     Kaçan beş koşunun dördü Kare 2'de; konum hatası orada 0,9-1,8 m.

     **İrtifa suya göre seçilir.** 1 NTU'da 0,8 m'den yanal tarama
     ±0,69 m, 6 NTU'da 0,5 m'den ±0,39 m; 8 NTU'da 0,5 m'den ±0,15 m'ye
     düşüyor. Yani 8 NTU'da ya hız kamerası ya tespit kamerası kör: çözüm
     yazılımda değil, kamerayı gövdeye gömmekte ya da odak sınırını
     kısaltmakta. 0,3 m odak sınırı **tahmindir**, ölçülmeli.

     **Denendi, alınmadı:** akıntı kestirimini hızlandırmak
     (`current_tau` 3600 s'den 200 s'ye). Kamera körken tespit %59'dan
     %35'e düştü: filtre modelin hatasını akıntı sanıyor.

425. **Arama merkezden dışa kare sarmaldır, görülen objeye dönülür.**
     Biçme deseni karenin kenarından başlıyordu; konum hatası ~1 m iken
     obje en çok merkez çevresinde beklenir ve süre biterse eksik kalan
     kenar olmalıdır. 0,5 m aralıklı şeritler arasındaki 180° dönüş de
     dönüş yarıçapına sığmıyordu; sarmalda dönüşler 90°. Yol uzunluğu
     aynı (24 m). Karar 232'nin (tek şerit sayısı) yerini alır.

     Kamera objeyi görüp onaylamadan kaçırırsa araç gördüğü yere döner,
     en çok 10 s bekler (`camera.glimpse`, `GLIMPSE_SECONDS`). Eskiden
     desen sürüyor, obje ~1 s'de kadrajdan çıkıyor ve onay düşüyordu.

426. **Tespit işareti en yakın karenin içine çekilir** (`Square.clamp`).
     Obje karelerden birinin içindedir (Madde 7.2.1) ve kareler 50 m
     arayladır; dışarı düşen işaret yalnız konum hatasıdır. Gece
     kampanyasında 48 tespitin 8'i bu yüzden puan almıyordu. Araçta
     işareti koyan yazılım da aynısını yapmalı.
