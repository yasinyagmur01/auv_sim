# Şartname bulguları — TEKNOFEST 2027 İnsansız Su Altı, İleri Kategori

Kaynak: `2027_İnsansız_Su_Altı_Şartnamesi_nihai_TR` (nihai sürüm, 43 sayfa).
Tarama 2026-12-24'te yapıldı ve şartnamenin **tamamı** okundu.

Bu belge iki iş görür:

1. İleri Kategori ile ilgili **her bağlayıcı maddeyi** madde numarasıyla
   kaydeder ve her birinin repoda **hangi dosyadaki hangi değeri**
   belirlediğini söyler. Her bulgunun sonunda bir `Değiştirir:` satırı
   vardır. "Değiştirmez" yazanlar bilerek yazılmıştır: bir maddenin
   repoda karşılığının **olmaması** da bir bulgudur.
2. Şartnameden **çıkmayan** belirsizlikleri resmî Soru&Cevap'a
   sorulacak biçimde listeler (§S).

Düzeltmelerin kod tarafı `docs/DECISIONS.md` karar 227-231'dedir.

---

## 1. Saha ve görev alanları (Madde 7.2.1)

### 1.1 Kare boyu: en az 4 m × 4 m

> "Her kare **en az 4 m x 4 m** büyüklüğündedir ve dört köşesi yüzeyde
> şamandıralarla işaretlenir." (Madde 7.2.1)

Repo 10.0 m varsayıyordu. 4 m, hedefleme hata bütçesini **2.5 kat**
sıkılaştırır: kare içinde yüzeye çıkmak için yatay konum hatasının
yarım kenardan (2 m) küçük kalması gerekiyor, 5 m'den değil. Ölçülen
yatay konum hatası (karar 200 sonrası, dalgasız) 0.55 m; dalgalı
koşuda 1.57 m'ye kadar çıkabiliyor (karar 214). Yani **dalgalı denizde
pay 0.43 m'dir**.

"En az" ifadesi tavanı açık bırakıyor; 4 m **alt** sınır olduğu için en
karamsar değerdir ve simülasyon onu kullanmalıdır.

Değiştirir: `configs/fields/teknofest_2027.yaml` -> `squares[*].size`
(10.0 -> 4.0), `squares[*].source` (`TBD — şartname` ->
`Madde 7.2.1 (en az 4 m x 4 m)`)

### 1.2 Kare merkez koordinatları yarışmadan önce veriliyor

> "Karelerin orta noktalarının koordinatları hakemler tarafından ölçülür
> ve yarışmadan önce takımlara verilir." (Madde 7.2.1)

Yani `squares[*].x/y` **duyurulacak** bir değerdir, tahmin edilmesi
gereken değil. Simülasyondaki 40/-15 ve 80/15 keyfî kalmaya devam
ediyor ama artık belirsizliğin **türü** biliniyor: maç öncesi
öğrenilecek, maç sırasında değil.

Değiştirir: `configs/fields/teknofest_2027.yaml` -> `squares[*].x`,
`squares[*].y` (TBD kalır; kaynak artık "maç öncesi hakem ölçümü")

### 1.3 Tespit objesi: tek, kurayla, önceden söylenmiyor

> "Her maçta karelerden **birinin** içinde, deniz dibine sabitlenmiş bir
> tespit objesi bulunur. (...) Objenin hangi karede olacağı her maçtan
> önce **kurayla** belirlenir; iki sahada da aynı numaralı karededir. Bu
> bilgi takımlara **önceden söylenmez**." (Madde 7.2.1)

Reponun en büyük modelleme hatası buydu: `kare1_tespit` + `kare2_tespit`
diye **iki** tespit kalemi vardı. Obje tektir. Araç yine iki kareyi de
aramak zorundadır (hangisinde olduğunu bilmiyor), ama puan bir kez
verilir.

Değiştirir: `uwsim/mission/scoring.py` -> `SCORE_ITEMS`
(`kare1_tespit`/`kare2_tespit` -> `tespit_gosterim`/`tespit_dogru_kare`);
`uwsim/mission/autonomy.py` -> `MissionGuidance.object_square` (yeni
alan: kura)

### 1.4 Objenin şekli, boyutu, rengi duyurulmadı

> "Objenin şekli, boyutu ve rengi **daha sonra duyurulur**."
> (Madde 7.2.1)

Kamera/görüntü işleme modeli olmadığı için bu simülasyonu şu an
bağlamıyor; tespit vekili bir **zamanlama** modelidir (HANDOVER §6
madde 2).

Değiştirir: — (kapsam dışı: kamera modeli yok)

### 1.5 Varış noktası kabul yarıçapı 4 metre

> "Varış noktası kabul yarıçapı **4 metredir**." (Madde 7.2.1)

Repo 3.0 m kullanıyordu — gereğinden karamsar. Değer iki yerde
tutuluyordu (puanlayıcı ve güdüm); artık tek yerde.

Değiştirir: `uwsim/mission/scoring.py` -> `ARRIVAL_RADIUS` (3.0 -> 4.0);
`uwsim/mission/autonomy.py` -> `ARRIVAL_RADIUS` (artık puanlayıcıdan
alınıyor, kopyası silindi)

### 1.6 Başlangıç ve varış noktası hakem tarafından belirleniyor

> "Her sahada koordinatı hakem heyetince belirlenen bir başlangıç
> noktası bulunur (...) Varış noktası başlangıç noktasının yakınında
> olup hakem tarafından takımın Komuta Kontrol sistemine **waypoint
> olarak** işlenir." (Madde 7.2.1) ve "Varış noktasını hakem, maç
> sırasında her takım için ayrı ayrı belirler." (Madde 7.3.1)

Repodaki `start == arrival == (0, 0)` varsayımı bu madde ile
**çelişmiyor** ("yakınında") ama tam da eşitliği puanlayıcıda bir tuzak
yaratıyordu: araç t = 0'da zaten varış yarıçapındaydı (karar: puan
yalnızca yarıçaptan **çıkıp dönünce** veriliyor). Önemli yeni bilgi:
varış noktası **maç sırasında** belirleniyor, yani görev planı buna
bağlı olamaz.

Değiştirir: `configs/fields/teknofest_2027.yaml` -> `sources.start`,
`sources.arrival` (TBD kalır; artık "maç sırasında hakem belirler")

---

## 2. Görev akışı (Madde 7.3.1)

### 2.1 Süre: 3 dk hazırlık + 10 dk görev

> "Her maçta 3 dakika hazırlık ve 10 dakika görev süresi vardır."
> (Madde 7.3.1)

Repo doğru tahmin etmişti.

Değiştirir: — (`uwsim/mission/scoring.py` -> `MISSION_SECONDS` = 600.0
doğrulandı; `uwsim/mission/fsm.py` -> `MissionContext.mission_timeout`
doğrulandı)

### 2.2 Yüzeye çıkış bütçesi — repoda hiç olmayan sert kısıt

> "**Araca Takılı:** GPS alıcısı araç üzerindeyse, araç konumunu
> düzeltmek için **en fazla 5 kez** ve toplamda **en fazla 60 saniye**
> yüzeye çıkabilir. Yüzeye çıkışların sayısını ve süresini parkur
> gözlemcisi hakem kaydeder ve onun kaydı esas alınır. Bunun dışındaki
> bütün hareketler su altından yapılmalıdır. Bu sınırlar aşılırsa takım
> **parkura baştan başlar**; süre işlemeye devam eder."
>
> "**Şamandıraya Takılı:** GPS alıcısı su yüzeyinde duran bir
> şamandıranın üzerinde olabilir. Bu durumda araç dalıştan sonra
> **sadece** Kare 1, Kare 2 ve varış noktasına ulaştığında yüzeye
> çıkabilir; bunun dışında görev bitene kadar yüzeye çıkamaz."
> (Madde 7.3.1)

Bu iki seçenek **farklı araç tasarımı** demektir ve seçim
yapılmamıştır. Repo hiçbirini modellemiyordu.

Yapılan: puanlayıcı artık her koşudan **yüzeye çıkış sayısını** ve
**toplam yüzeyde kalma süresini** çıkarıyor ve bütçe aşımını
işaretliyor. Yapılmayan: aşımın cezası ("parkura baştan başlar") ve
bütçeye göre yeniden tasarlanmış görev durum makinesi — §4.1.

Değiştirir: `uwsim/mission/scoring.py` -> `MAX_SURFACINGS` (5),
`MAX_SURFACE_SECONDS` (60.0), `ScoreCard.surfacings`,
`ScoreCard.surface_seconds`, `ScoreCard.surface_budget_exceeded`,
`surface_budget()`

### 2.3 Karelere su altından gidilir

> "Karelere su yüzeyinden gidilemez. Araç karelere **su altından**
> gitmeli ve karenin içine gelince yüzeye çıkmalıdır." (Madde 7.3.1)

Durum makinesinin faz sırası zaten böyle (`DIVE -> TRANSIT -> SQUARE ->
SURFACE`). Ancak seyir fazında **istemeden** yüzeye çıkmak (dalga,
kontrol hatası) artık bir ihlaldir ve ölçülüyor (§2.2).

Değiştirir: — (`uwsim/mission/fsm.py` -> `default_plan` doğrulandı)

### 2.4 Görev sırası takımın seçimi

> "Karelerin hangi sırayla ziyaret edileceğine **takım karar verir**.
> Görev planı maçtan önce hazır olmalıdır." (Madde 7.3.1)

Repodaki sabit kare1 -> kare2 sırası bir **seçimdir**, kısıt değil.
Kareler arası mesafe ve varış noktası bilindiğinde sıra bir
optimizasyon sorusudur.

Değiştirir: — (`uwsim/mission/fsm.py` -> `default_plan` tek sıra
kodluyor; sıra seçimi kapsam dışı, §4.3)

### 2.5 Tespit otomatik olmak zorunda

> "Bu tespit, **görüntü işleme yazılımıyla otomatik** yapılmalıdır;
> operatörün elle işaretlemesi kabul edilmez." (Madde 7.3.1)

Değiştirir: — (kapsam dışı: kamera/görüntü işleme modeli yok;
HANDOVER §6 madde 2)

### 2.6 Harita işareti doğru karede olmalı, sınır kabul

> "Haritadaki işaret, objenin bulunduğu karenin içinde olmalıdır;
> **karenin sınır çizgisi üzerindeki işaretler de kabul edilir**.
> Objenin olmadığı karede yapılan tespit puan almaz." (Madde 7.3.1)

Puanlayıcı bu maddeyi ölçülebilir hale getirdi: haritaya işaretlenen
koordinat, objenin gerçek konumu artı **filtrenin o andaki konum
hatasıdır**. Sapmış bir filtre işareti kare dışına taşır ve 15 puanı
kaybettirir. Sınır dahil (`<= 0`).

Değiştirir: `uwsim/mission/scoring.py` -> `_nav_offset()`,
`score_run` -> `earned["tespit_dogru_kare"]`

### 2.7 Varışta izin son noktası farklı işaretlenir

> "Araç varış noktasına gelince, geçtiği yolun izindeki son noktayı
> diğerlerinden farklı şekilde işaretlemelidir; bundan sonra ekrana yeni
> nokta çizilmemelidir. Hakem, bu son nokta ile planlanan varış noktası
> arasındaki mesafeyi Komuta Kontrol ekranında ölçer." (Madde 7.3.1)

Yani varış puanı **ekrandan** ölçülüyor, gerçek konumdan değil: hakemin
gördüğü mesafe aracın **kestirdiği** son konum ile planlanan varış
arasındadır. Filtre hatası doğrudan puan kaybıdır. Simülasyonun
puanlayıcısı varışı **gerçek** konumdan okuyor ve bu artık bilinen bir
ayrışmadır.

Değiştirir: — (kapsam dışı, §4.2)

### 2.8 Canlı veri akışı zorunlu alanlar

> "Görev başlayınca Komuta Kontrol ekranında en az şu bilgiler
> görünmelidir: İrtifa, Yön (kerteriz) açısı, Aracın hesapladığı anlık
> konum, Seyir izi, Kamera görüntüsü." (Madde 7.3.1)

Simülasyonun kayıt kanalları bu beşinden dördünü zaten üretiyor
(`est.altitude`, `est.yaw`, `nav.p_n`, yörünge). Kamera yok.

Değiştirir: — (`uwsim/autonomy/stack.py` -> kanal kümesi doğrulandı;
`uwsim/io/bridge.py` -> konu eşlemesi doğrulandı)

### 2.9 Seyir izi gösterilmeyen denemede her şey geçersiz

> "Seyir izi gösterimi yapılmayan denemelerde gerçekleştirilen **tüm
> görevler geçersiz** sayılır." (Madde 7.3.2)

Yazılım tarafı; simülasyonda karşılığı yok.

Değiştirir: — (kapsam dışı, §4.4)

---

## 3. Puanlama (Madde 7.3.2, Tablo 3 ve Tablo 4)

### 3.1 Tablo 3 — görev puanı kalemleri

| kalem | puan |
|---|---|
| 1. Karede Yüzeye Çıkış | 20 |
| 2. Karede Yüzeye Çıkış | 20 |
| Objenin Kamera ile Tespiti ve Komuta Kontrol Yazılımında Gösterimi | 15 |
| Obje Konumunun Haritada Doğru Karede İşaretlenmesi | 15 |
| Varış Noktasında Yüzeye Çıkış | 30 |
| Herhangi başka bir yerde su yüzeyine çıkış | 0 |
| **Maksimum Görev Puanı** | **100** |

Repo toplamı (20+20+15+15+30) doğru tahmin etmişti; **dağılımı** yanlış
eşlemişti (iki tespit kalemi). Son satır ("başka bir yerde yüzeye çıkış
0 puan") bir **ceza değil**: o çıkışlar puan getirmez, puan götürmez —
götüren şey Madde 7.3.1'in bütçesidir (§2.2).

Değiştirir: `uwsim/mission/scoring.py` -> `SCORE_ITEMS`,
`ScoreItem.source` (`TBD — şartname` ->
`Şartname Tablo 3/Tablo 4, Madde 7.3.2`)

### 3.2 Süre puanı yalnızca tam tamamlamada

> "Görev Puanı (GP) = Tablo 3'te tamamlanan görevlerin puanları toplamı.
> Süre Puanı (SP) = GP × (Kalan süre (saniye) / 600). Parkur Puanı =
> Görev Puanı + Süre Puanı + Bonus Puanı (BP). **Süre puanını yalnızca
> Tablo 3'teki bütün görevleri bitiren takımlar alır.** Bonus puanları
> Tablo 4'tedir ve süre puanı hesabına katılmaz. Bir takım bir maçta en
> fazla 220 puan alabilir." (Madde 7.3.2, sayfa 34)

Repo SP'yi **her zaman** `GP × kalan/600` hesaplıyordu. Kısmi başarıda
SP sıfırdır. 220 = 100 GP + 100 azami SP + 20 BP; repo bunu
100 GP + 120 bonus diye bölmüştü.

**Bu düzeltme ölçülmüş bütün SP sayılarını geçersiz kılar** — eski
tanımda 80/100 GP alan bir koşu da SP alıyordu, artık almıyor.
`docs/VALIDATION.md` ve `docs/HANDOVER.md` bu uyarıyı taşıyor.

Değiştirir: `uwsim/mission/scoring.py` -> `ScoreCard.sp`,
`ScoreCard.all_items_earned`

### 3.3 Tablo 4 — bonuslar, azami 20 puan

| bonus | puan | koşul |
|---|---|---|
| Kusursuz Seyir Bonusu | +10 | Tablo 3'ün tamamı, Kare 1 ve Kare 2 dışında (varıştaki bitiş yüzeye çıkışı hariç) hiç yüzeye çıkmadan. **Yalnızca araca takılı GPS** ile yarışan takımlar. |
| Tespit Kaydı Bonusu | +5 | Tespit anının kamera görüntüsü veya komuta kontrol ekranı üzerinde tespit **zamanı** ve objenin **tahmini koordinatı** yazılı. |
| Kare Giriş Bildirimi Bonusu | +5 | Araç Kare 1 ve Kare 2'ye girdiğinde ekranda kare adı + giriş zamanı otomatik bildirimi, **her iki kare için de**. Puan araç başarıyla yüzeye çıktığında verilir. |

Repodaki `otonom` 60 + `sure` 60 kalemleri **tamamen uydurmaydı**.
Üçü de komuta kontrol **yazılımının** yeteneğine bağlı; `score_run`
bunları işaretlemiyor. `kusursuz_seyir` yörüngeden ölçülebilir olanıdır
ve §4.1 ile birlikte yapılmalı.

Değiştirir: `uwsim/mission/scoring.py` -> `BONUS_ITEMS`, `TOTAL_BONUS`
(120.0 -> 20.0)

### 3.4 Ceza puanları (Madde 7.3.2.3)

| ihlal | ceza |
|---|---|
| Aracın rakip sahaya geçmesi | 20 puan / geçiş |
| Rakip araca, kabloya veya şamandıra sistemine temas | 50 puan |
| Bilerek yapılan müdahale | maç puanı 0; tekrarında diskalifiye |
| Kablo çekerek aracı yönlendirme (hakem uyarısına rağmen) | 20 puan / ihlal |
| Otonom görev esnasında araca manuel komut veya veri | görev sonlandırılır, **süre puanı verilmez** |
| **Komuta Kontrol ekranında simüle edilmiş veri** | maç puanı 0; tekrarında diskalifiye |

Son satır bu reponun varlık koşuludur: `uwsim` ayrı bir pakettir ve
yarışma yazılımına **import edilmez**; her çıktı `source: sim` etiketi
taşır (HANDOVER §1).

"Aracın rakip sahaya geçmesi" saha sınırı ihlalinin **puanlanabilir**
karşılığıdır; güdüm bunu şu an iptal nedeni sayıyor (saha sınırı
dışında -> ABORT), yani 20 puanlık bir ceza yerine koşu bitiyor. Bu
karamsar tarafta bir ayrışmadır.

Değiştirir: — (kapsam dışı: ceza modeli yok, §4.5)

---

## 4. Araç teknik şartları (Madde 7.2.2) ve emniyet (Madde 4.1)

### 4.0 Doğrulananlar

| madde | şart | repodaki değer | durum |
|---|---|---|---|
| 7.2.2 | ağırlık ≤ 25 kg (kablo hariç her şey dahil) | `example_auv.yaml` -> `mass` 23 kg | doğrulandı |
| 7.2.2 | hiçbir boyut > 120 cm | araç geometrisi | doğrulandı |
| 7.2.2 | batarya ≤ 50 V DC, akım/kapasite sınırsız | `battery` 16 V | doğrulandı |
| 7.2.2 | acil durdurma butonu (manyetik/mekanik) | — | donanım |
| 7.2.2 | bütün karar ve kontrol yazılımı **araç üzerinde** | `ControlAutonomy` | doğrulandı |
| 7.2.2 | kamera + ışık + irtifa sensörü + IMU/manyetometre + GPS/GNSS | `configs/sensors/*` (kamera hariç) | kısmi |
| 7.2.2 | Oto İrtifa ve Oto Kerteriz zorunlu | `MissionProfile.cruise_altitude`, yaw kontrolü | doğrulandı |
| 4.1.1 | 20 m **basınç dayanımı** | — | donanım |

Değiştirir: — (hepsi doğrulama; `docs/DONANIM_HAZIRLIK.md` kapsamı)

### 4.1 Kablo zorunlu — repo onu isteğe bağlı sayıyor

> "Araçlar **kablolu olmalıdır**. Kablo sadece aracın bilgilerini ekrana
> aktarmak (telemetri) için kullanılır; otonom görev sırasında kablodan
> araca komut gönderilemez. Kablo gerilerek araç yönlendirilemez. Kablo
> **en az 50 metre** olmalıdır." (Madde 7.2.2)

Repo kablo modelini (`uwsim/environment/cable.py`) isteğe bağlı bir
**bozucu** gibi tutuyor. Şartnameye göre kablo **her koşuda** vardır:
kablosuz koşu gerçek bir maçı temsil etmez. Bu bir varsayılan
değişikliğidir ve bütün mevcut koşuları etkiler, o yüzden bu görevin
kapsamına alınmadı (§5.2).

Değiştirir: — (kapsam dışı, §5.2; `configs/environments/sea.yaml` ->
`cable` bloğu varsayılan olmalı)

### 4.2 Mekanik emniyet (Madde 4.1.1)

Pervaneler **koruyucu nozül içinde** olmalı; keskin köşe yasak;
düşebilecek sabitlenmemiş parça yasak; hidrolik yasak. Nozül **itki
eğrisini değiştirir**, yani tezgah ölçümü nozüllü yapılmalıdır — aksi
halde `configs/vehicles/*.yaml` içindeki itki eğrisi yanlış araca ait
olur.

Değiştirir: — (donanım; `docs/DONANIM_HAZIRLIK.md` -> itki tezgahı
maddesi "nozüllü ölçüm" notu almalı)

### 4.3 Deniz derinliği hâlâ bilinmiyor (Madde 4.3.1)

> "Yarışmanın yapılacağı yerin deniz derinliği **daha sonra
> duyurulur**." (Madde 4.3.1)

Reponun `bottom_depth: 20.0` değeri bir **tahmindir** ve öyle kalıyor.
20 m sayısı Madde 4.1.1'in **basınç dayanımı** şartıdır, dip derinliği
değil; `source` alanı bunu yanlış söylüyordu.

Ayrıca: **takımlara test alanı verilmiyor** (Madde 4.3.1) — sahada
deneme yok. Bu, simülasyonun değerini doğrudan artıran maddedir.

Değiştirir: `configs/fields/teknofest_2027.yaml` ->
`sources.bottom_depth` (madde 4.2.1 -> madde 4.3.1 + 20 m'nin ne
olduğu); `bottom_depth` değeri **TBD kalır**

---

## 5. Komuta Kontrol Yeterlilik Testi (Madde 7.1.4) ve yazılım (Madde 7.2.3)

> "İlk lig maçından önce (...) Bu testte hakemler, Madde 7.2.3'te
> istenen yazılım bölümlerinin çalıştığını görmek ister." Geçilmezse
> takım maçlara alınmaz; **oynanmayan maçlar 0 puan**. (Madde 7.1.4)

Madde 7.2.3'ün zorunlu bölümleri:

1. **Harita** — yarışma sahası harita üzerinde (çevrimiçi veya çevrimdışı)
2. **Mesafe cetveli** — haritada iki nokta arası metre cinsinden ölçülebilmeli
3. **Rota noktaları** — koordinat yazarak veya tıklayarak **en az 3 noktalık** rota
4. **Görevi Başlat / İptal Et butonları** — otonom görevi başlatan ve **hemen durduran**
5. **Canlı bilgi ekranı (telemetri)** — anlık konum, seyir izi, irtifa ve yön **ayrı bir pencerede**
6. **Kamera** — görüntü ayrı bir alanda
7. **Hedef tespit gösterimi** — obje görüntü üzerinde çerçeveli **ve** haritada farklı simgeyle

Reponun bunların hiçbirine karşılığı yok ve olması da gerekmiyor:
`uwsim` bir simülasyondur, komuta kontrol yazılımı değil. Ama **bu test
geçilmeden maç oynanmıyor**, yani proje planında simülasyondan önce
gelir. Bu, bu reponun değil ama projenin en yüksek öncelikli işidir.

Simülasyonun ona verebileceği şey: `uwsim/io/bridge.py` kanal -> ROS 2
konu eşlemesi ve CSV kayıt biçimi, yani yazılımın **besleneceği veri
sözleşmesi**. Tek kural: simüle veri yarışma ekranına **asla**
bağlanmaz (Madde 7.3.2.3).

Değiştirir: — (bu repo kapsamı dışı; `docs/HANDOVER.md` §9'a girdi)

---

## 6. Ödül ve eşitlik bozma

### 6.1 Minimum başarı kriteri (Madde 8.5)

Ödül sıralamasına girebilmek için en az bir maçta **en az 50 puan**
gerekiyor. Bu, kampanyanın anlamlı eşiğidir: "ortalama SP" değil,
`P(maç skoru ≥ 50)` sorulmalı.

Değiştirir: `uwsim/verify/campaign.py` ->
`ScoreDistribution.probability_sp_at_least` çağrıları (eşik 50;
kampanya **maç skoru** üzerinden sorulmalı, yalnızca SP değil) — §5.3

### 6.2 Eleme eşitliği

Eşitlikte sırasıyla: (1) objeyi doğru karede işaretleyen, (2) daha fazla
karede yüzeye çıkan, (3) son noktası varışa daha yakın olan.

Yani `tespit_dogru_kare` 15 puandan **fazlasını** belirliyor: eşitlik
bozmada birinci ölçüt.

Değiştirir: — (bilgi; `docs/DECISIONS.md` karar 229'un gerekçesi)

### 6.3 Prestij ödülleri (Madde 8.1-8.2)

Masa başı sunum kalktı; jüri **takımın kendi çalışma alanını** ziyaret
ediyor (en fazla 30 dk). "Test ve Doğrulama Altyapısı Ödülü"
kriterlerinde **simülasyon açıkça sayılıyor** (Madde 8.2.4) — bu repo o
ödülün doğrudan kanıtıdır. "Özgün Tasarım Ödülü"nde **T3 Gemstone O1**
veya başka bir yerli kartın görevlerde aktif kullanımı ön planda
(Madde 8.2.1).

Değiştirir: — (bilgi)

---

## 7. Artık kaldırılan ve hâlâ duran `TBD — şartname` işaretleri

### Kalkanlar

| işaret | yeni kaynak |
|---|---|
| `SCORE_ITEMS[*].source` (5 kalem) | Şartname Tablo 3, Madde 7.3.2 |
| `BONUS_ITEMS[*].source` (3 kalem; eskiden 2 uydurma kalem) | Şartname Tablo 4, Madde 7.3.2 |
| `squares.kare1.source`, `squares.kare2.source` | Madde 7.2.1 (en az 4 m × 4 m) |

`unknown_scoring_values()` artık **boş** dönüyor. İşlev kaldırılmadı:
rapor bölümü bu listeden üretiliyor ve yeni bir tahmin eklenirse
kendiliğinden görünmesi gerekiyor.

### Duranlar

| işaret | neden duruyor |
|---|---|
| `sources.bottom_depth` | Madde 4.3.1: deniz derinliği **duyurulmadı**. 20 m basınç dayanımıdır (Madde 4.1.1), dip derinliği değil. |
| `sources.start`, `sources.arrival` | Koordinatları hakem belirliyor; varış noktası **maç sırasında** veriliyor (Madde 7.2.1, 7.3.1). |
| `sources.bounds` | Saha sınırları şartnamede yok; "rakip saha" kavramı var (Madde 7.3.2.3) ama ölçü yok. |
| `squares[*].x`, `squares[*].y` | Maç öncesi hakem ölçümüyle veriliyor (Madde 7.2.1); hangi değer olduğu bilinmiyor. |

Kare **boyu** artık TBD değil ama `size: 4.0` bir **alt sınırdır**:
şartname "en az 4 m" diyor, tavan açık. Karamsar olan alt sınırdır.

---

## 8. Bu görevde yapılmayan, şartnamenin gerektirdiği işler

### 8.1 Yüzeye çıkış bütçesinin görev mantığına girmesi

Ölçüm eklendi, **karar** eklenmedi. `uwsim/mission/fsm.py` şu an üç
zorunlu yüzeye çıkış (Kare 1, Kare 2, varış) için `surface_timeout`
başına 60 s veriyor; yani tek başına zorunlu çıkışlar bütçenin tamamını
(60 s) harcayabiliyor. Gereken: durum makinesinin yüzeyde kalma
süresini **bütçeden düşmesi**, kalan bütçeye göre yüzeye çıkıp
çıkmamaya karar vermesi ve aşımda "parkura baştan" halini üretmesi.
Önce §S1 ve §S2 cevaplanmalı: zorunlu çıkışlar bütçeye dahil mi ve süre
nasıl ölçülüyor.

### 8.2 Varışın ekrandan ölçülmesi

Madde 7.3.1 varış mesafesini **kestirilen** son noktadan ölçüyor;
puanlayıcı **gerçek** konumdan okuyor. Doğrusu `nav.p_n`in son
noktasıdır. Aynı düzeltme kare içinde yüzeye çıkış için de
tartışılmalı — hakem orada aracı **gözle** görüyor, yani gerçek konum
doğru ölçüttür; varışta ise ekranı okuyor.

### 8.3 Kablonun varsayılan olması

Madde 7.2.2 kabloyu zorunlu kılıyor; repo onu isteğe bağlı tutuyor.
Varsayılanı değiştirmek bütün mevcut koşu sonuçlarını ve
karşılaştırmaları değiştirir (karar 224'ün `sea_wave.yaml` gerekçesiyle
aynı sorun), o yüzden ayrı bir iş.

### 8.4 Kare ziyaret sırasının seçilmesi

Madde 7.3.1 sırayı takıma bırakıyor; `default_plan` tek sıra kodluyor.

### 8.5 Ceza modeli

Madde 7.3.2.3'ün hiçbir kalemi modellenmiyor. En yakını saha sınırı:
güdüm onu iptal nedeni sayıyor, şartname 20 puan/geçiş diyor.

### 8.6 Komuta Kontrol Yeterlilik Testi

§5. Bu reponun kapsamı dışı ama **projenin** en yüksek öncelikli işi:
geçilmezse maç oynanmıyor ve oynanmayan maç 0 puan.

### 8.7 Kampanya eşiğinin maç skoruna çevrilmesi

§6.1. Kampanya şu an SP dağılımı raporluyor; ödül eşiği **maç skoru**
üzerinden (GP + SP + BP − ceza) ve 50 puan.

---

## §S. Resmî Soru&Cevap'a sorulacak belirsizlikler

Aşağıdakiler şartnameden **çıkmıyor** ve her biri bir tasarım kararını
bekletiyor.

**S1.** Kare 1, Kare 2 ve varış noktasındaki **zorunlu** yüzeye
çıkışlar, araca takılı GPS seçeneğindeki "en fazla 5 kez / toplam 60
saniye" bütçesine **dahil mi**? Dahilse konum düzeltmesi için yalnızca
2 çıkış ve çok kısıtlı süre kalıyor; bu, bütün navigasyon stratejisini
belirler.

**S2.** "Toplam 60 saniye" nasıl ölçülüyor: anten su üstünde geçen süre
mi, yoksa bir derinlik eşiğinin üstünde geçen süre mi? Eşikse eşik
nedir?

**S3.** Şamandıraya takılı GPS seçeneğinde şamandıra aracın **kendi
kablosuna** bağlanabilir mi, yoksa ayrı bir yüzer sistem mi olmalı?

**S4.** Kare boyu "en az 4 m x 4 m" — maç başına **gerçek ölçü**
önceden duyurulacak mı, yoksa 4 m alt sınırına göre mi tasarlanmalı?

**S5.** Deniz derinliği (Madde 4.3.1) ne zaman duyurulacak?

**S6.** Tespit objesinin şekil, boyut ve renk duyurusu (Madde 7.2.1) ne
zaman yapılacak?
