# Donanım hazırlık planı — tezgahtan havuza

> Bu belge **ölçüm planıdır**, tasarım değil. Her maddenin sonunda
> hangi konfigürasyon değerini değiştirdiği yazılı; amaç
> `configs/` altındaki her `YER TUTUCU` ve `TBD` işaretini bir ölçümle
> değiştirmek. Gerekçe tek cümlede: simülasyonun bütün niteliksel
> sonuçları doğru, **niceliksel** sonuçları ancak bu ölçümlerden sonra
> güvenilir olur.

Sıralama rastgele değil. İlk grup aracı suya sokmadan, çoğu tüpü
açmadan yapılabilir ve simülasyonun parametrelerini besler. İkinci grup
yazılımı sınar. Üçüncü grup havuz gerektirir ve modelin kendisini
doğrular.

---

## A. Tezgahta — suya girmeden

### A1. IMU statik Allan varyansı  ★ en yüksek değer

**Neden ilk sırada:** kestirimle ilgili her sayı (NEES tutarlılığı,
sürüklenme, gözlemlenebilirlik) IMU gürültü yoğunluklarına dayanıyor ve
o yoğunluklar şu an yer tutucu. Bir modelin biçimi doğru olup büyüklüğü
10 kat yanlış olabilir.

**Nasıl:** araç sabit bir masada, titreşimsiz, sıcaklığı oturmuş
hâlde **en az 2 saat** hareketsiz; ham jiro ve ivmeölçer örnekleri tam
oranında kaydedilir. Allan sapması `σ(τ)` log-log çizilir:
`τ^(−1/2)` eğimli bölge beyaz gürültü yoğunluğunu, düz taban bias
kararsızlığını, `τ^(+1/2)` bölgesi rastgele yürüyüşü verir.

**Dikkat:** kayıt sırasında hiçbir itici çalışmamalı ve araç kendi
elektroniğiyle ısınmış olmalı; soğuk cihazın bias'ı başka.

**Değiştirir:** `configs/sensors/example_suite.yaml` →
`imu.gyro.noise_density`, `gyro.bias_density`, `accel.noise_density`,
`accel.bias_density`. Bunlar aynı zamanda ESKF konfigürasyonunu
belirliyor (karar 199: filtre bu dosyadan okuyor, elle yazılmıyor).

### A2. Manyetometre kalibrasyonu ve itici kuplaj ölçümü  ★ en yüksek değer

**Neden:** ölçüldü — yatay konum hatası bütçesinin **tamamı** burada.
Kompanze edilmemiş 390 nT hard-iron, yatay hatayı 0.045 m'den 0.552 m'ye
çıkarıyor (karar 208, 214).

**İki ayrı ölçüm:**

1. **Hard-iron / soft-iron (statik).** Araç **tamamen monte** hâlde
   (tüp kapalı, bütün elektronik takılı, piller yerinde), itici
   kapalıyken mümkün olduğunca çok yönelimden döndürülerek ham alan
   vektörleri kaydedilir. Noktalar bir elipsoid üzerine düşer; merkez
   hard-iron, eksen oranları soft-iron. En az iki eksende tam tur
   gerekir, yalnızca yaw taraması yetmez.
2. **İtici akımı kuplajı (dinamik).** Araç mekanik olarak sabitlenir ve
   her itici **tek tek**, bilinen birkaç PWM değerinde çalıştırılırken
   alan kaydedilir. Alan değişimi / itki = `nT/N`. Bu terim her itici
   için ayrı olabilir.

**Neden ayrı:** ölçüldü — hard-iron giderildikten sonra kalan hatanın
**%60'ı** kuplajdan geliyor (0.111 m → 0.045 m, karar 215). Ve bu bir
**donanım önerisi** doğuruyor: manyetometreyi itici güç kablolarından
uzaklaştırmak ya da besleme çiftlerini burmak, yazılımla elde
edilebilecek her şeyden fazla kazandırıyor.

**Kalibrasyon mu kestirim mi:** ikisi de var, ikisi birlikte **kötü**.
Kalibrasyon kestirimden iyi (0.111 vs 0.141 m) ve kalibre bir sensörde
kestirimi açmak sonucu kötüleştiriyor (0.143 m). Gereksiz durum bedava
değildir (karar 214). Yani: **kalibre et, kestirimi kapalı tut.**
`estimate_mag_bias` yalnızca kalibrasyon yapılamadığında ya da sapmanın
görev içinde kaydığı gösterildiğinde açılmalı.

**Değiştirir:** `sensors.mag.hard_iron`, `sensors.mag.current_coupling`.

### A3. Derinlik sensörü kalibrasyonu

**Nasıl:** (a) atmosfer basıncında okuma → `bias_pa`; (b) bilinen bir
su sütunu (ölçülü bir boru ya da kova, cetvelle) → ölçek hatası;
(c) sabit derinlikte uzun kayıt → `noise_density`.

**Ayrıca ρ ayarı — İzmir için kritik:** `DepthSensor.rho_assumed`
araç yazılımının varsaydığı yoğunluk ve ortamın gerçek yoğunluğundan
**ayrı** bir parametredir. Tatlı su varsayımıyla denize girmek 10 m'de
**25 cm** sistematik derinlik hatası demektir (karar 83); ortalaması
alınarak yok edilemez ve kare içinde yüzeye çıkma puanını (2 × 20 puan)
doğrudan etkiler. Havuzda kalibre edip denizde koşacaksan bu değeri
değiştirmek zorundasın.

**Değiştirir:** `sensors.depth.bias_pa`, `noise_density`, `rho_assumed`.

### A4. İtici itki eğrisi (bollard pull)

**Neden:** `configs/thrusters/example_thruster.yaml` **uydurma veridir**
— gerçek bir ürünün verisi değil, yalnızca iki yönlü bir iticinin tipik
biçimini taklit eder.

**Nasıl:** itici bir kova/tankta sabitlenir, yük hücresine bağlı bir kol
üzerinden itki ölçülür. PWM 1100'den 1900'e, en az 20 noktada,
**en az üç gerilimde** (16.8 / 15.5 / 14.0 V gibi). Her noktada akım da
ölçülür. İleri ve geri ayrı ayrı: eğri simetrik değildir.

**Ölçülecek üç şey:** itki-PWM eğrisi, ölü bant genişliği, akım-itki
ilişkisi (batarya modelinin girdisi).

**Dikkat — modelin yazılı sınırı:** bollard pull itkiyi **sıfır ilerleme
hızında** verir. Gerçek araçta ileri hızda itki düşer ve bu
modellenmiyor (karar 38), yani ileri seyir hızı **iyimser** tahmin
ediliyor. Bollard pull bu sınırı kaldırmaz, yalnızca sıfır hız ucunu
doğru yapar.

**Değiştirir:** `configs/thrusters/*.yaml` tamamı.

### A5. Batarya deşarj eğrisi

**Nasıl:** tam şarjlı paket sabit bir yükle boşaltılırken gerilim ve
akım kaydedilir → `V_oc(SOC)`. İç direnç için yük basamağı: akım
aniden değiştirildiğinde gerilim sıçraması `R = ΔV/ΔI`.

**Neden önemli:** batarya gerilimi çökünce itki tavanı düşer ve
dağıtıcı doyar. Bu zincir modelde var (M7) ama sayıları yok.

**Değiştirir:** araç dosyasındaki `battery` bloğu.

### A6. Kütle, ağırlık merkezi, atalet

**Nasıl:** kütle teraziyle. Ağırlık merkezi iki eksende dengeleme ile.
Atalet momentleri bifilar (iki telli) sarkaç: aracı iki paralel telden
asıp küçük açıyla salındırarak periyottan `I` çıkarılır; her eksen için
asma yönü değiştirilir.

**Dikkat:** atalet tensörü üçgen eşitsizliğini (`I₁+I₂ ≥ I₃`) sağlamak
zorunda; yükleyici bunu zaten denetliyor (M0 denetiminde bulunan
kusurlardan biri buydu).

**Değiştirir:** `mass`, `cog`, `inertia_about`.

### A7. Hacim ve net kaldırma  ★ en yüksek değer

**Neden:** M5'in duyarlılık analizi ölçtü — derinlik sapmasının
σ'sının **%99'u** ağırlık/kaldırmadan geliyor ve net kuvvetin
(≈ −2 N) **işareti bile belirsiz**: hacimdeki %3 belirsizlik kaldırmada
±6.8 N demek. Yani araç pozitif mi negatif mi yüzer olduğunu
bilmiyoruz.

**Nasıl:** su taşırma yöntemi — araç tamamen batmış hâlde bir tanka
indirilir, taşan su ölçülür (hacim), ya da aracı suya batmış hâlde bir
dinamometreden asıp batmış ağırlığı doğrudan ölçmek (daha hassas, tek
adımda net kaldırmayı verir). **Tüpün açılması gerekmez.**

**Hedef:** hacimde %1'in altında belirsizlik. O noktada net kaldırmanın
işareti kesinleşir ve M5'in birinci sıradaki belirsizliği kapanır.

**Değiştirir:** `volume`, batmış hacim tablosu (`tools/submerged_volume_table.py`).

### A8. HIL: gerçek bilgisayar, simüle sensörler

**Neden mümkün:** köprü arayüzü zaten var — ROS 2 topic adları ve
ArduSub MAVLink eşlemesi, gerçek zamanlı kip
(`uwsim/io/bridge.py`, M13). Ölçülen hız gerçek zamanın 2.85 katı, yani
gerçek zamanlı koşmak için pay var.

**Nasıl:** görev bilgisayarı tüpün içinde ya da masada, simülatör ayrı
bir makinede; sensör mesajları simülatörden, aktüatör komutları gerçek
bilgisayardan. Araç suya hiç girmez.

**Ne sınanır (ve başka hiçbir yerde sınanamaz):** görev durum
makinesinin gerçek zamanlama altındaki davranışı, döngü seğirmesi,
mesaj kaybı, failsafe tepkileri, yazılımın yeniden başlaması. Bunlar
modelde **yok** ve HIL'in asıl değeri burada (HANDOVER §6, madde 8).

**Kritik kural:** şartname Madde 7.3.1 ve 7.3.2.3 — simüle verinin
Komuta Kontrol ekranına düşmesi **maç puanını sıfırlar**. HIL
kurulumunda simülatörden gelen her mesajın `source: sim` etiketi
taşıdığı ve yarışma yazılımının o etiketi gördüğü doğrulanmalı. `uwsim`
yarışma yazılımına **hiçbir koşulda** import edilmez.

---

## B. Havuzda

### B1. Trim ve serbest dalma

Ağırlık/yüzdürücü dengesi; A7'nin ölçümünü doğrular. Araç bırakıldığında
yükseliyor mu, çöküyor mu, hangi hızla — son hız doğrudan net kaldırma
ve dikey sönümü verir.

### B2. İvmelenme testi → ek kütle  ★

M5 ek kütlenin yatay yolda **birinci** sırada olduğunu ölçtü (şartname
8.3 onu 5. sıraya koyuyor) ve mekanizma kesinleştirilmedi. İtki
basamağı uygulanıp ilk ivme ölçülür: `a = (F − D)/(m + m_a)`. İlk
anlarda sönüm küçük olduğu için ek kütle doğrudan okunur.

**Değiştirir:** `added_mass_diag`.

### B3. Yavaşlama testi → kuadratik sönüm

Sabit hızdan itki kesilir, hız-zaman eğrisine
`v(t) = v₀/(1 + v₀·k·t)` uydurulur.

**Değiştirir:** `d_quad`.

### B4. Dönme testi → yön kararsızlığının doğrulanması  ★ ilginç olan

Simülasyon **test edilebilir bir öngörü** veriyor: örnek araç açık
döngüde yön kararsız ve **kritik hız 0.060 m/s** (büyüme oranı
`2.287·u − 0.137`, baskın özvektör `r`, `yaw`, `v`). Bu, havuzda
doğrudan sınanabilir: kontrolcü kapatılıp araç düz bir itkiyle
bırakıldığında 0.06 m/s üstünde kendiliğinden sapmaya başlaması
gerekiyor. Sapma büyüme oranı ölçülürse modelin dönme sönümü
doğrulanmış olur.

Öngörü yanlış çıkarsa bu bir **kusur değil bulgu**: dönme sönümü
katsayıları yanlış demektir ve hangi yönde yanlış olduğunu da söyler.

### B5. Kontrol basamak yanıtları

Oto İrtifa ve Oto Kerteriz için basamak yanıtları ölçülüp simülasyonla
karşılaştırılır. Simülasyonun verdiği sayılar: derinlik kalıcı hata
1.1 mm, aşım 2.53 cm, kerteriz kalıcı hata 0.04°, irtifa kalıcı hata
1.1 mm. Gerçek araçta bunların **daha kötü** çıkması beklenir; ne kadar
kötü çıktığı modelin eksiğini ölçer.

---

## C. İzmir'e ve denize özel üç ayar

1. **Yoğunluk.** `configs/environments/sea.yaml` ρ = 1025 kg/m³
   kullanıyor; gerçek değer sıcaklık ve tuzlulukla değişir ve yarışma
   günü ölçülmeli. Havuzda (1000) kalibre edilen `rho_assumed` denizde
   10 m'de 25 cm hata demek (karar 83).
2. **Manyetik alan.** `field_ned()` varsayılanı 47000 nT, eğim 57°,
   sapma 5.5° — "Türkiye kıyısı" yaklaşımı. İzmir için güncel IGRF/WMM
   değerleri girilmeli; sapmadaki 1°'lik hata, 200 m'lik bir ölü hesap
   yolunda ~3.5 m yan hata demek.
3. **Dalga.** Model **artık var** (`environment/waves.py`, T44–T46):
   Airy doğrusal dalga, sonlu derinlik, JONSWAP/PM spektrumu.
   Ölçülen etki değişmedi, yalnızca simülasyona girdi: yüzeyde basınç
   dalgalanması derinlik okumasını ±0.14–0.25 m salıyor ve yüzeye
   çıkış eşiği 0.35 m — yani eşiğin %40–70'i. Puanın 70'i (2 × 20
   kare yüzeyi + 30 varış) bu karara bağlı. Uzun periyotlu ölü deniz
   derine işliyor: 6 s periyotta 5 m derinlikte yörüngesel hız seyir
   hızının **%25.7'si**, kısa rüzgar dalgasında %5.6.

   **Sahada ölçülmesi gereken:** Hs, Tp ve baskın dalga yönü.
   `configs/environments/sea_wave.yaml` şu an Hs = 0.5 m, Tp = 4 s ve
   yön 0° ile **TBD** işaretli; üçü de yarışma sabahı deniz durumu
   gözlenerek güncellenmeli. Dalga yönü araç baş açısına göre fark
   yaratır: baş veya kıç dalgasında yalpa az, yan dalgada çok.

---

## Öncelik sırası

Zaman kısıtlıysa sıra şu (ölçülen etkiye göre):

1. **A2** manyetometre kalibrasyonu — yatay hatayı 12 kat düşürüyor.
2. **A7** hacim/net kaldırma — derinlik belirsizliğinin %99'u.
3. **A1** IMU Allan varyansı — bütün kestirim sonuçlarının temeli.
4. **A4** itki eğrisi — hız ve manevra kabiliyetinin temeli.
5. **A3** derinlik + ρ ayarı — 25 cm sistematik hata, puana doğrudan etki.
6. **A8** HIL — modelde hiç olmayanı sınar.
7. **B2** ek kütle — M5'in birinci sıradaki yatay belirsizliği.
8. Kalanı.

İlk beşi tüpü açmadan ve suya girmeden yapılabilir.
