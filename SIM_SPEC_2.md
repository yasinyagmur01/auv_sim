# Sualtı Aracı Simülasyon Platformu — Aşama 2: Otonomi Yığını

**Belge türü:** Uygulama spesifikasyonu (bağlayıcı), `SIM_SPEC.md`'nin devamı
**Kapsam:** M6–M13 → ayrık zaman omurgası, sensörler, aktüatör gerçekçiliği,
kontrol, kestirim, güdüm/görev, puanlama, bozucular, performans
**Kapsam dışı:** gerçek donanım, gerçek kamera görüntüsü/render, CFD, HIL

> `SIM_SPEC.md` (Aşama 0–2) **bitti**: M0–M5, 252 test. Bu belge "donanım
> gerektirmeyen en kapsamlı simülasyon" hedefini kilometre taşlarına böler.
> `SIM_SPEC.md`'nin bütün kuralları (SI birimler, NED/gövde çerçeveleri,
> işaret kuralları, `source: sim` etiketi, determinizm, kuvvet dökümü,
> analitik doğrulama zorunluluğu) **aynen geçerlidir**.

---

## 0. Claude Code için talimatlar

1. Bu belgeyi baştan sona oku. Bölüm 1'deki mimari önkoşul (**M6a**) bütün
   diğer taşların önündedir; atlanırsa sonraki her katman yanlış temele oturur.
2. Taşları sırayla uygula (M6 → M13). Bir taşı bitirmeden sonrakine geçme.
   Bölüm 7'deki bağımlılık grafiği hangi işlerin paralel yürüyebileceğini söyler.
3. Her taşta **önce testleri yaz**. Taş, kabul kriterlerindeki bütün testler
   geçince biter.
4. Her taş `docs/DECISIONS.md`'ye numaralı karar ekler ve
   `docs/HANDOVER.md`'yi günceller; sonra `python tools/make_devir.py`.
5. **M5'in dört doğrulama yolu her yeni katman için uzatılır** (Bölüm 6).
   Yeni bir katmanı doğrulamasız eklemek, bu projenin tek gerçek
   farklılaştırıcısını çöpe atmaktır.
6. Gürültü büyüklükleri, itki eğrileri, batarya eğrileri datasheet
   gerektirir. **Sayı uydurma.** Konfigürasyonda `source: "YER TUTUCU —
   datasheet gerekli"` yaz, yapıyı kur, sayı sonra girilsin. Yapı doğruysa
   sayıyı değiştirmek tek satırdır.
7. Donanımsız bir simülasyonun dürüst sınırı vardır: Bölüm 8'deki "neyi
   iddia etmiyoruz" listesini her taşta güncelle.

---

## 1. Mimari önkoşul: ayrık zaman omurgası (M6a)

### 1.1 Bugünkü durum ve neden yetmediği

`Simulator.run()` sabit adımlı sürekli zaman RK4 döngüsüdür. Komut kancası
`derivative()` içinden çağrılır:

```python
# uwsim/core/simulator.py, derivative()
f_cmd = self.thrusters.commanded_thrust(self._command(t, state), self._voltage(t))
```

Bunun üç sonucu var ve üçü de bir otonomi yığını için **kabul edilemez**:

1. **RK4 türevi adım başına 4 kez çağırır**, ara zamanlarda ve ara
   durumlarda. `command` saf bir zaman fonksiyonuysa sorun yok. Ama bir
   kontrolcü **durum taşır** (integral terimi, filtre durumu, görev durum
   makinesi); ara adımlarda 4 kez "ilerletilirse" kontrolcü yanlış, hatta
   `dt`'ye bağımlı davranır. Gerçek araçta kontrolcü sabit periyotla koşar ve
   çıkışını periyot boyunca **tutar** (zero-order hold).
2. **Komut gerçek durumu görüyor** (`state`). Bu, sensörsüz ve kestirimsiz
   mükemmel bir geri besleme demektir — yani kontrolcü, gerçek araçta asla
   sahip olmayacağı bilgiyle test edilir. Böyle bir test geçer, araç batar.
3. **Rastgelelik türevin içine giremez.** Gürültü `derivative()` içinde
   çekilse RK4'ün dört değerlendirmesi dört farklı gürültü görür; bu hem
   integrasyonu bozar (türev artık `dt`'den bağımsız bir fonksiyon değildir)
   hem determinizmi `dt`'ye bağlar hem de `verify/reference.py`'nin DOP853
   çapraz doğrulamasını anlamsız kılar (değişken adımlı integratör farklı
   sayıda değerlendirme yapar).

### 1.2 Hedef mimari: iki oranlı (multi-rate) döngü

```
dış döngü, kontrol periyodu T_c (ör. 0.02 s = 50 Hz):

    1. due_sensors = kendi oranı gelmiş sensörler
    2. bus.publish( s.sample(t, truth_state, vehicle, env, rng_s) )   # her s
    3. bus.deliver(t)              # gecikme kuyruğu: t_s + τ_lat olanlar
    4. est   = estimator.update(t, bus)          # yalnızca bus'ı görür
    5. ref   = mission.step(t, est)              # güdüm + görev durum makinesi
    6. tau_c = controller.step(t, est, ref)      # yalnızca est ve ref'i görür
    7. pwm   = allocator.allocate(tau_c, voltage, f_thr_est)
    8. ZOH: pwm bu periyot boyunca sabit

    iç döngü, N = T_c / dt kez:
        rk4_step(derivative, ...)      # derivative SAF: RNG yok, yan etki yok
```

**Değişmez kurallar (teste bağlanacak):**

* `derivative()` saf kalır: RNG yok, mutasyon yok, ayrık durum ilerletme yok.
  Böylece RK4 geçerliliği, DOP853 çapraz doğrulaması ve M5'in yakınsama
  çalışması **olduğu gibi çalışmaya devam eder**.
* `T_c` tam katı olarak `dt`'ye bölünür; bölünmezse hata (M5'te bu tuzağa
  bir kez düşüldü: `duration/dt` tam sayı değilken yakınsama mertebesi
  sessizce 2 çıkıyordu — bkz. karar 7 ve HANDOVER §10).
* Otonomi yığını (`estimator`, `mission`, `controller`, `allocator`) gerçek
  `State` nesnesine **erişemez**. Yapısal olarak engellenir ve T16 ile
  kanıtlanır.
* Gürültü yalnızca dış döngüde, örnek başına bir kez çekilir. Her sensörün
  kendi RNG akışı vardır: `np.random.SeedSequence(seed).spawn(n)`. Sensör
  listesine yeni sensör eklemek, var olanların akışını **kaydırmamalıdır**
  (akışlar sensör adının hash'inden türetilir, sıradan değil).

### 1.3 Ölçüm veri yolu (`MeasurementBus`)

```
@dataclass(frozen=True)
class Measurement:
    name: str              # "imu.gyro", "depth", "dvl.velocity_b", ...
    t_sample: float        # ölçümün ALINDIĞI an (gecikmeden önce)
    value: np.ndarray
    valid: bool            # False: kilit kaybı, yüzey altı GPS, menzil dışı
    sigma: np.ndarray      # sensörün BEYAN ETTİĞİ belirsizlik (kestirim bunu kullanır)
```

`sigma` alanı bilinçli olarak ayrı: kestirimci sensörün **beyan ettiği**
belirsizliği kullanır, gerçek gürültüyü değil. İkisini farklı ayarlayıp
filtre tutarlılığını (NEES) bozmak bir test senaryosudur — gerçek hayatta
en sık yapılan hata budur.

`t_sample` ile teslim anı ayrı tutulur: gecikmeli bir ölçüm kuyruğa girer ve
`t_sample + τ_lat` anında teslim edilir. Kestirimcinin `t_sample`'ı kullanıp
kullanmaması (out-of-sequence measurement işleme) kendi tasarım kararıdır.

### 1.4 Sinyal kanalları ve log

`SimResult` şu anda yalnızca durum, ivme ve kuvvet dökümünü taşıyor. Ayrık
katmanlar kendi oranlarında kendi sinyallerini üretir. Genel bir kanal
mekanizması gerekir:

```
result.channels["depth.measured"]     # (N_s, 1) + kendi t dizisi
result.channels["est.p_n"]            # (N_c, 3)
result.channels["ctrl.tau_cmd"]       # (N_c, 6)
result.channels["mission.phase"]      # (N_c,) int kodu
```

Logger bunları CSV'ye yazarken oranlar farklı olduğu için **tek tablo
yetmez**: ya kanal başına ayrı dosya, ya en yavaş orana göre ileri-doldurma
(forward fill) + hangi satırın gerçek örnek olduğunu söyleyen bir bayrak.
Karar `docs/DECISIONS.md`'ye yazılacak. `source: sim` etiketi ve
determinizm kuralı (duvar saati yok) **her** yeni çıktı için geçerli.

### 1.5 Sınır ve sağlık denetimi

Şu anda araç zeminin içinden geçebilir ve kimse fark etmez. Görev
simülasyonunda bu, "başarılı" ama fiziksel olarak imkânsız koşular üretir.
Omurga şu olayları saptar ve kaydeder:

| olay | koşul | davranış |
|---|---|---|
| zemin teması | `env.altitude(z) ≤ 0` | olay kaydı; politika: `stop` / `clamp` / `warn` |
| yüzey ihlali | `z < −h_hull` (araç tamamen havada) | olay kaydı + uyarı |
| ıraksama | `‖ν‖` eşik üstü ya da NaN/Inf | koşu derhal hata ile durur |
| PWM aralık dışı | komut `[1100, 1900]` dışında | hata (sessiz kırpma yok) |
| kuaterniyon normu | `|‖q‖ − 1| > 1e-6` | hata |

Olay zamanları sabit adımlı integrasyonda `O(dt)` hatalıdır (1 ms'de 1 ms).
Görev fazı geçişleri için bu yeterlidir; gerekirse adım içi lineer
interpolasyonla iyileştirilir ve bu bir karar olarak yazılır.

**M6a kabul kriterleri:** T13, T14, T16 (Bölüm 5).

---

## 2. Sensör katmanı (M6b)

`SensorSource` protokolü, `ForceSource`'un aynası:

```
class SensorSource(Protocol):
    name: str
    rate_hz: float
    def sample(self, t, state, vehicle, env, rng) -> list[Measurement]: ...
```

### 2.1 IMU (ivmeölçer + jiroskop)

Jiroskop, gövde orijininden `r_imu` kadar ötede:

```
ω_m = (I₃ + M_g)·(ω_b + b_g) + n_g
ḃ_g = w_g                              # rastgele yürüyüş (bias instability)
```

İvmeölçer **özgül kuvvet** ölçer, ivme değil. Gövde orijininde:

```
f_b = v̇_b + ω_b × v_b − R(q)ᵀ·g_n ,     g_n = [0, 0, g]   (NED, z aşağı)
```

`r_imu ≠ 0` ise kol etkisi eklenir:

```
f_imu = f_b + ω̇_b × r_imu + ω_b × (ω_b × r_imu)
a_m   = (I₃ + M_a)·(f_imu + b_a) + n_a
```

`ω̇_b` türev fonksiyonundan gelir (`accel()` zaten `ν̇` üretiyor); sayısal
türev **alınmayacak**.

**Datasheet dönüşüm tuzağı (zorunlu):** datasheet'ler gürültüyü spektral
yoğunluk olarak verir — jiro için ARW `°/√h`, ivmeölçer için VRW `m/s/√h`.
Örnek başına standart sapma `σ_sample = σ_c / √Δt`'dir. Bu dönüşüm tek bir
yerde, belgelenmiş olarak yapılır ve T15 onu sınar. Yanlış yapılırsa gürültü
örnekleme oranıyla sessizce ölçeklenir ve kestirimci oranı değiştirince
bozulur.

Ayrıca: doyma (`±2000 °/s`, `±16 g`), kuantizasyon (LSB), eksen
hizalanmasızlığı (`M_g`, `M_a` köşegen dışı), ölçek faktörü hatası
(köşegen), sıcaklık sürüklenmesi (kapsam dışı, yer tutucu).

### 2.2 Derinlik (basınç) sensörü

```
p_m = p_atm + ρ_true·g·z_sensor + ½·ρ_true·u_r² ·k_dyn + b_p + n_p
z_est = (p_m − p_atm) / (ρ_assumed · g)
```

Üç ayrı hata kaynağı ve hepsi gerçek:

1. **ρ uyumsuzluğu:** araç `ρ_assumed = 1000` ile programlanıp denizde
   (`ρ_true = 1025`) koşarsa derinlik **sistematik olarak %2.5 yanlış** okur.
   10 m'de 25 cm. Bu, kare içinde yüzeye çıkma puanını etkileyecek
   büyüklükte ve tamamen yazılımsal bir hata — simülasyonun yakalaması
   gereken tam olarak budur.
2. **Dinamik basınç:** sensör portu akışa bakıyorsa `½ρu²` eklenir; 1 m/s'de
   ~5 cm. `k_dyn` konfigürasyondan (0 = ideal statik port).
3. **Sensör ofseti** `r_depth`: sensör CoG'de değilse pitch/roll'da derinlik
   okuması değişir.

### 2.3 Altimetre / iskandil (Oto İrtifa'nın girdisi)

Tek huzmeli echo sounder, huzme yarı açısı `α`, menzil `[r_min, r_max]`:

* Düz zeminde ve araç yataysa `r = altitude / cos(θ_tilt)`.
* **Eğimli zeminde en kısa dönüşü ölçer**, dikey mesafeyi değil. Huzme
  konisi içindeki en yakın zemin noktası aranır. Bu M12'de eğimli zeminle
  birlikte anlam kazanır ama arayüz şimdi doğru kurulmalı.
* Menzil dışında `valid=False` (sıfır ya da son değer **değil**).
* Yanlış dönüş (false bottom), yumuşak çamurda kilit kaybı: olasılıksal
  dropout oranı konfigürasyondan.

`EnvParams.altitude()` zaten var ve docstring'i zemin düzlüğü varsayımını
yazıyor; sensör onun üstüne kurulur.

### 2.4 DVL

Dört huzmeli Doppler. Kritik ayrım, çoğu simülasyonun atladığı yer:

* **Bottom lock:** yere göre hız `v_ground = R(q)ᵀ·ṗ_n` ölçülür. Geçerlilik:
  `r_min ≤ altitude ≤ r_max`.
* **Water track:** zemin menzil dışındaysa suya göre hız `ν_r` ölçülür.
  Akıntı varken bu **farklı bir büyüklüktür** ve kestirimci hangisini
  aldığını bilmezse konum hatası akıntı hızı × süre kadar birikir.
* Huzme geometrisi hatayı **yönsel** yapar: dört huzme 30° eğimliyse dikey
  hız bileşeninin belirsizliği yataydan farklıdır. Köşegen σ ile taklit
  etmek yanlıştır; huzme bazında gürültü üretip geometriden geri çözülür.
* Yüzeye yakın kilit kaybı, eğimli zeminde huzme başına farklı menzil.

### 2.5 GPS/GNSS

Yalnızca anten su üstündeyken çalışır. Anten gövdede `r_gps`:

```
z_antenna = (p_n + R(q)·r_gps)[2]
valid     = z_antenna < 0                      # NED: negatif z = su üstü
```

* **TTFF (fix süresi):** yüzeye çıktıktan sonra `t_fix` saniye geçmeden fix
  yok. Görev senaryosunda bu doğrudan puan kaybı: yüzeyde beklenen süre
  `SP = GP × (kalan/600)` çarpanını düşürür.
* Konum hatası **beyaz değil**: Gauss-Markov korelasyonlu bileşen
  (`τ_corr` ~ onlarca saniye) + beyaz bileşen. Beyaz varsayımı kestirimciyi
  iyimser yapar — bu, NEES testinin yakalayacağı bir hatadır.
* Dalga etkisiyle antenin suya girip çıkması (M12) → fix kesintileri.

### 2.6 Manyetometre (Oto Kerteriz'in girdisi)

```
m_m = S_soft·(R(q)ᵀ·m_n + b_hard) + n_m
```

* Manyetik sapma (declination) ile gerçek kuzey–manyetik kuzey farkı.
* **Hard/soft iron** kalibrasyon hatası: araçtaki demir ve akım taşıyan
  kablolar. İticiler çalışırken akıma bağlı bozulma gerçek ve büyüktür;
  akımla orantılı bir bozucu terim eklenir (yer tutucu katsayı).
* `SIM_SPEC` Bölüm 5'te `mag_field` şemada yer tutuyor; artık kullanılacak.

### 2.7 Konfigürasyon

Her sensör kendi YAML dosyasında, `SIM_SPEC` 7.1 biçiminde (`value`,
`unit`, `source` zorunlu, en fazla bir belirsizlik alanı):
`configs/sensors/*.yaml`. Gürültü büyüklükleri `source: "YER TUTUCU"`
ile başlar; yapı datasheet'ten bağımsız doğrudur.

**M6b kabul kriterleri:** T15, T17, T18.

---

## 3. Aktüatör gerçekçiliği ve ters dağıtım (M7)

### 3.1 Ölü bant, doyma, kuantizasyon

İtki eğrisi zaten tablo dışında kırpıyor ve ölü bandı tablonun içinde
kodluyor (karar 38 çevresi). Eklenecekler:

* PWM kuantizasyonu (1 µs çözünürlük) — kontrol çıkışını ayrıklaştırır ve
  ölü bantla birleşince **limit çevrimi** üretebilir. T27 bunu arar.
* İtici başına doyma sınırları ve ileri/geri asimetrisi (gerçek iticilerde
  geri itki ileri itkinin ~%80'i).
* İtki oranı sınırı (slew) — birinci derece gecikme `T` var ama komut
  sıçramasının elektriksel sınırı ayrı.

### 3.2 Batarya modeli — kapalı bir döngü kurar

```
V_bat = V_oc(SOC) − I_total · R_int
I_i   = P_i(f_i) / V_bat                  # itki → güç → akım (eğriden)
SOC   = SOC₀ − ∫I_total dt / Q_nominal
```

Bu **geri besleme halkasıdır**: itki çek → gerilim düşer → itki eğrisi
aşağı kayar → aynı PWM daha az itki verir. Mevcut `ThrustCurve` zaten
PWM×voltaj iki boyutlu; tek eksik gerilimi durumun fonksiyonu yapmak.

Çıktısı doğrudan yarışma sorusu: **10 dk görev enerji bütçesine sığıyor mu,
ve görev sonuna doğru itki ne kadar düşüyor?** ≤50 V DC kısıtı ve araç
ağırlığı (≤25 kg) batarya boyutunu sınırlar.

### 3.3 Ters dağıtım (allocation)

Şu anda yalnızca `pseudo_inverse` ve `achievable_wrench` var ve docstring'i
"doyma ve ölü bant dikkate alınmaz, ürettiği `f` fiziksel olarak
ulaşılamaz olabilir" diyor. Kontrolcü bunu olduğu gibi kullanamaz.

```
min ‖W·(B_thr·f − τ_cmd)‖² + λ‖f‖²
s.t.  f_min,i ≤ f_i ≤ f_max,i
      f_i ∉ (−f_dead, +f_dead)      # ölü bant: dışbükey DEĞİL
```

* Ölü bant kısıtı dışbükey olmadığı için ya gevşetilir (ölü bant içinde 0'a
  yuvarla) ya da ayrık seçim yapılır. Seçim bir karar olarak yazılır.
* Doyma durumunda **artık bildirilir** (`τ_residual`), sessizce yutulmaz.
  Kontrolcü artığı görüp integral terimini dondurabilmelidir (anti-windup).
* Eksen ağırlıkları `W`: örnek 8 iticili yerleşimde roll momenti sınırlı;
  roll'u feda edip derinlik ve kerteriz korunur.

**M7 kabul kriterleri:** T19, T20, T21, T22.

---

## 4. Kontrol, kestirim, güdüm, görev

### 4.1 Kontrol katmanı (M8) — önce gerçek durumla

Kontrolcü **ilk olarak gerçek durumla** test edilir (`estimator = Truth()`).
Sebep yöntemsel: kontrolcü ile kestirimci aynı anda devreye girerse bir
salınımın hangisinden geldiği ayırt edilemez. Katmanlar tek tek açılır.

Kademeli yapı:

| halka | girdi | çıktı | şartname |
|---|---|---|---|
| **Oto İrtifa** | altimetre → irtifa | hedef dikey hız → `τ_Z` | Madde 7.2.2 **zorunlu** |
| derinlik tutma | basınç → z | hedef dikey hız → `τ_Z` | — |
| **Oto Kerteriz** | manyetometre/IMU → ψ | hedef yaw hızı → `τ_N` | Madde 7.2.2 **zorunlu** |
| hız tutma | DVL → u | `τ_X` | — |
| roll/pitch sönümleme | IMU | `τ_K`, `τ_M` | örnek araç pitch'te kararsız! |

**İleri besleme — duyarlılık bulgusunun doğrudan cevabı.** M5 şunu ölçtü:
derinlik sapmasının σ'sının %99'u ağırlık/kaldırma belirsizliğinden geliyor
ve net kuvvetin (≈ −2 N) **işareti bile belirsiz** (hacimdeki %3 → B'de
±6.8 N). Kontrolcüde bunun karşılığı:

* Sabit bir ileri besleme terimi net kaldırmayı dengeler — ama değeri
  bilinmiyor.
* O yüzden **net kaldırma çevrimiçi kestirilir** (integral terimi ya da ayrı
  bir bias gözlemcisi). Oturma süresi, ±6.8 N bandının her yerinde
  kalıcı derinlik hatasının sıfıra gitmesi şartıyla sınanır (T28).
* Bu, M5'in en önemli bulgusunu bir tasarım şartına çeviren adımdır.

**Sayısal doğrusallaştırma — `verify/linearize.py`.** Denge noktasında
türev fonksiyonunun sayısal Jacobian'ı:

```
A = ∂f/∂x |_(x₀,u₀) ,   B = ∂f/∂u |_(x₀,u₀)
```

Buradan özdeğerler, kazanç/faz marjları, bant genişliği. İki işe yarar:
(a) kontrolcü kazançları deneme yanılma değil marjla ayarlanır; (b) örnek
aracın ileri seyirde pitch kararsızlığı (karar 42) **analitik olarak**
teyit edilir — şu anda yalnızca zaman serisinden görülüyor. Doğrusal model
küçük sinyalde doğrusal olmayan koşuyla karşılaştırılarak doğrulanır (T26);
bu, M5'in "kapalı form kıyası" yolunun kontrol katmanına uzantısıdır.

**M8 kabul kriterleri:** T23, T24, T25, T26, T27, T28.

### 4.2 Kestirim (M9)

Hata-durumlu EKF (ESKF), kuaterniyon için çarpımsal hata:

```
durum:  p_n(3), v_n(3), δθ(3), b_g(3), b_a(3)        → 15
IMU propagasyon (yüksek oran), ölçüm güncellemeleri:
  derinlik(1), DVL(3), GPS(2 veya 3), manyetometre(1: kerteriz), altimetre(1)
```

Ölçülecek **asıl sayı**: su altında GPS yokken 10 dakika seyirde konum
hatası ne kadar birikir? Bu, "kare 1'e varabildim mi" sorusunun
niceliksel hâlidir ve DVL'in olup olmaması arasındaki farkı gösterir (T30).

**Tutarlılık, yalnızca doğruluk değil.** Sektör ayrımı tam burada: RMSE
küçük olabilir ama filtre kendi belirsizliğini yanlış bildiriyorsa
(covariance iyimser) kontrolcü ona güvenir ve araç kaybolur. O yüzden:

* **NEES** (normalized estimation error squared) Monte Carlo üzerinden
  χ² güven aralığında kalmalı (T29).
* **NIS** (innovation squared) çevrimiçi izlenir; sensör `sigma` beyanı
  gerçek gürültüden farklıyken testin **bozulduğu** gösterilir — testin boş
  olmadığının kanıtı (M5'teki "Coriolis'i kapat, presesyon kaybolsun"
  yönteminin aynısı).
* **Gözlemlenebilirlik dürüstlüğü:** jiro bias'ı manevra sırasında
  yakınsar, araç hareketsizken yakınsamaz. Test ikisini de iddia eder
  (T31). Yakınsamadığı durumu gizlemek filtreyi olduğundan iyi gösterir.

Sonra kontrol kestirime bağlanır (**M9b**) ve M8'in bütün testleri
kestirim altında yeniden koşulur; bozulan varsa bu bir bulgudur, gizlenmez.

**M9 kabul kriterleri:** T29, T30, T31, T32.

### 4.3 Güdüm ve görev (M10)

* **Güdüm:** waypoint takibi, çapraz yol hatası (cross-track), doğru parçası
  / Dubins yolu, dalış-tırmanış profilleri, akıntıda sürüklenme açısı (crab
  angle) — akıntıda hedefe gitmek için kerteriz ≠ yol açısıdır ve bu M3'ün
  akıntı modelinden kendiliğinden çıkar.
* **Görev durum makinesi:** `hazırlık → dalış → seyir → Kare1 → yüzey →
  dalış → seyir → Kare2 → yüzey → dönüş → varış yüzeyi`. Her fazın girişi,
  çıkışı, **zaman aşımı** ve iptal (abort) davranışı tanımlı. Kilitlenme
  (deadlock) imkânsız olmalı ve bu teste bağlanmalı (T34).
* **Saha geometrisi:** `configs/fields/teknofest_2027.yaml` — Kare 1 ve
  Kare 2 konumu/boyutu, varış noktası, zemin derinliği, sınırlar. Şartname
  bazı ölçüleri sonradan açıklayacak; `source: "TBD — şartname"` ile girilir.
* **Tespit vekili (surrogate):** kamera ve görüntü **yok**. Yerine menzil,
  kerteriz ve görüş mesafesine bağlı olasılıksal tespit:
  `P_detect = f(r, |bearing|, visibility)`. Bu bir kamera modeli **değildir**
  ve öyle sunulmayacak; amacı görev zamanlamasının tespit süresine
  duyarlılığını ölçmek. Sınırı Bölüm 8'e yazılır.

**M10 kabul kriterleri:** T33, T34, T35.

---

## 5. Puanlama, kampanya, bozucular, performans

### 5.1 Puanlama ve Monte Carlo kampanyası (M11)

Puan: 20+20+15+15+30 = 100 görev puanı, `SP = GP × (kalan saniye / 600)`,
bonuslarla maç başına en fazla 220.

Kampanya koşucusu: `n_seed` tohum × parametre belirsizliği (M5'in
`sampling.py`'si zaten var) × ortam koşulları (akıntı yönü/hızı, ρ) →
**puan dağılımı**. Çıktılar:

* `P(görevi tamamlama)`, `P(SP ≥ x)`, puanın ortalaması ve yüzdelikleri.
* **Puan üzerinde** varyans tabanlı duyarlılık (Sobol). M5 duyarlılığı
  yörünge metrikleri üzerindeydi; asıl soru "hangi parametre belirsizliği
  bana kaç puana mal oluyor".
* Örnek sayısı disiplini: σ tahmininin kendi göreli hatası `1/√(2(n−1))`.
  Rapor bu sayıyı **her sıralamanın yanında** basar. Karar 53'te bu yüzden
  bir bulgu yanlışlıkla kaydedilip geri alındı; aynı hata tekrar edilmez.

**M11 kabul kriterleri:** T36, T37, T38.

### 5.2 Bozucular ve ortam derinliği (M12)

| bozucu | neden | doğrulama |
|---|---|---|
| **Kablo** (`τ_ext`) | HANDOVER §6'da "muhtemelen en büyük bozucu" ve SIM_SPEC 8.3'ün listesinde **hiç yok** — belgelenmiş bir şartname boşluğu. 50 m kablo, akıntıda. Topaklanmış kütle zinciri. | durağan hâlde zincir **analitik katenere** yakınsar (T39) |
| **Akıntı profili** | şu an üniform ve sabit (karar 31). Derinliğe bağlı profil + zamanla değişim (gust). | profil sabite indirgenince mevcut T6 birebir geçmeli (T41) |
| **Eğimli/engebeli zemin** | şartname 4.2.1. Yükseklik haritası. | altimetre huzme konisi içinde en kısa dönüşü okur (T40) |
| **Dalga** | yüzeye çıkış fazları ve GPS fix kesintisi için yörüngesel hız. | Airy alanı kapalı çözüme ve elle hesaplanmış tabloya karşı (T44), kuvvet su hattı formülüne karşı (T45), sensör etkisi (T46) |

Kablo için şablon hazır: `tests/test_extensibility.py` basit bir `τ_ext`
kaynağını `uwsim` içinde **tek satır değiştirmeden** takıyor ve kuvvet
dökümünde, CSV'de, meta veride ve güç denetiminde doğru göründüğünü
kanıtlıyor. Gerçek model o kalıba oturur.

**M12 kabul kriterleri:** T39, T40, T41 + dalga için T44, T45, T46.

### 5.3 Performans (M13) — M11'den önce gerekli

Ölçülen: **dt = 1 ms, 8 itici, tam 6-DOF → gerçek zamanın 2.85 katı**
(~2850 adım/s, tek çekirdek). Sonuçları:

* 10 dk görev ≈ 3.5 dk duvar saati.
* 200 örneklik tam görev kampanyası ≈ **12 saat** tek çekirdekte.

Bu, M11'i pratikte kullanılamaz yapar. İki yol:

1. **Topluluk vektörizasyonu (tercih edilen).** Türev fonksiyonu `(13+n,)`
   yerine `(N, 13+n)` üzerinde çalışır; N tohum tek geçişte koşar. NumPy
   zaten vektörize; yeniden yazım `cross3`/`coriolis_force`/`damping_force`
   hızlı yollarının toplu sürümleridir. Doğruluk korunur ve **tam olarak
   M5'in yöntemiyle** doğrulanır: toplu türev, tekil referans türevle 1e-12
   içinde örtüşmeli (T42) — `tests/test_m2m3_crosscheck.py` kalıbının aynısı.
2. Numba/Cython JIT. Daha hızlı olabilir ama kurulum yükü ve platform
   bağımlılığı getirir; CI'da ayrı bir eksen açar.

Ayrıca: tohum başına paralel koşu (süreç havuzu) — toplu sonuç, sıralı
koşuyla **bit düzeyinde aynı** olmalı (T43); determinizm kuralı (SIM_SPEC
2.3) paralelleştirmeyle pazarlık edilemez.

**Gerçek zamanlı kip ve köprü arayüzü.** Donanım yok ama arayüz şimdi
kapatılır: duvar saatine senkron koşum kipi, ROS 2 topic adları /
ArduSub SITL MAVLink mesaj eşlemesi için bir adaptör katmanı (`sim:=true`).
Kod çekirdeği ROS'a bağımlı **kalmaz** (SIM_SPEC 0.8).

**M13 kabul kriterleri:** T42, T43.

### 5.4 Küçük işler (herhangi bir zamanda)

* **Lognormal örnekleme** (karar 66): `sigma_pct: 50` taşıyan sönüm
  parametrelerinde normalden çekilen örneklerin ~%2.3'ü negatife düşüp
  kırpılıyor ve sonucu az miktarda yanlı yapıyor. `sampling.py`'ye parametre
  başına `distribution: normal | lognormal | uniform`.
* `DEVIR.md` "git deposu değil" diyor; artık öyle (`f951a76`).
  `docs/HANDOVER.md` §1 düzeltilecek.
* Parquet çıktısı (ertelendi, karar 23) — kampanya çıktıları büyüyünce.

---

## 6. Doğrulama testleri (kabul kriterleri)

`SIM_SPEC` Bölüm 9'daki T1–T12 **geçmeye devam eder**; hiçbir taş onları
bozamaz. Yeni testler:

| # | Test | Kurulum | Beklenen |
|---|---|---|---|
| T13 | **ZOH** | 50 Hz kontrol, 1 kHz integrasyon, komut sayacı | Komut periyot başına **tam 1 kez** hesaplanır; periyot boyunca sabit; `derivative` içinde komut hesabı yok |
| T14 | **Ayrık determinizm** | aynı tohum + config, sensörler ve kontrolcü açık, iki koşu (ayrı süreçte) | Çıktılar bit düzeyinde aynı |
| T15 | **Gürültü istatistiği** | bilinen σ, 10⁵ örnek | Örnek σ, beyan edilen σ'ya `1/√(2(n−1))` içinde; `σ_c/√Δt` dönüşümü iki farklı oranda tutarlı |
| T16 | **Otonomi gerçek durumu görmez** | kontrolcüye/kestirimciye gerçek `State` yerine tuzak nesne | Erişim denemesi **hata fırlatır**; yığın yalnızca `MeasurementBus` kullanır |
| T17 | **GPS yüzey kapısı** | araç dalgın → yüzeye çıkar | Dalgınken `valid=False`; yüzeye çıkıştan `t_fix` sonra ilk fix; anten ofseti `r_gps` dikkate alınır |
| T18 | **Gecikme** | ölçülen büyüklükte basamak değişimi, τ_lat = k·Δt | Basamak ölçümde **tam k örnek sonra** görünür; jitter kapalıyken sapma sıfır |
| T19 | **Dağıtım doğruluğu** | ulaşılabilir τ_cmd | `B_thr·f = τ_cmd` tolerans içinde; sınır dışı komut yok |
| T20 | **Doymada artık bildirimi** | ulaşılamaz τ_cmd (ör. saf roll) | `f` sınırların içinde; `τ_residual` sıfırdan farklı ve **bildirilmiş**; sessiz yutma yok |
| T21 | **Batarya çökmesi** | sabit tam komut, SOC düşerken | İtki SOC ile **monoton** azalır; V_bat = V_oc − I·R_int ile tutarlı |
| T22 | **Enerji denetimi (2. yasa)** | herhangi bir itkili koşu | İntegre elektrik enerjisi ≥ aktarılan mekanik iş; verim ∈ (0,1] |
| T23 | **Derinlik tutma** | 5 m → 8 m basamak | Oturma süresi ve kalıcı hata eşik altında; aşım sınırlı; limit çevrimi yok |
| T24 | **Oto Kerteriz, akıntıda** | 0.3 m/s yan akıntı, kerteriz tut | Kalıcı kerteriz hatası ≈ 0; sürüklenme açısı (crab) **sıfırdan farklı** ve akıntıdan hesaplanan değerle uyumlu |
| T25 | **Oto İrtifa** | düz zemin, 2 m irtifa tut | Kalıcı irtifa hatası eşik altında; altimetre menzil dışına çıkınca güvenli davranış |
| T26 | **Doğrusallaştırma geçerliliği** | denge noktası, küçük basamak | Doğrusal model cevabı doğrusal olmayan koşuyla %x içinde; A'nın özdeğerleri pitch kararsızlığını (karar 42) teyit eder |
| T27 | **Limit çevrimi yok** | ölü bant + PWM kuantizasyonu açık, derinlik tut | Kalıcı salınım genliği eşik altında; ölü bant büyütülünce çevrim **görünür** (testin boş olmadığının kanıtı) |
| T28 | **Kaldırma ileri beslemesi** | net kaldırma ±6.8 N bandında Monte Carlo | Kalıcı derinlik hatası bandın **her yerinde** sıfıra gider; kestirilen bias gerçek değere yakınsar |
| T29 | **Filtre tutarlılığı (NEES)** | N tohumlu Monte Carlo | NEES χ² %95 bandında; sensör `sigma` beyanı kasten bozulunca test **başarısız olur** |
| T30 | **DVL'in değeri** | 10 dk dalgın seyir, DVL açık / kapalı | Konum RMSE'si DVL ile belirgin düşük; iki durumun sayısı raporlanır |
| T31 | **Gözlemlenebilirlik dürüstlüğü** | manevralı / hareketsiz koşu | Jiro bias'ı manevrada yakınsar, hareketsizken **yakınsamaz**; test ikisini de iddia eder |
| T32 | **Kestirim altında kontrol** | M8'in bütün testleri, `estimator=ESKF` | Hepsi geçer ya da bozulan **bulgu olarak** kaydedilir |
| T33 | **Görev tamamlanır** | nominal parametreler, akıntısız | Durum makinesi varış yüzeyine ulaşır; her faz girilir |
| T34 | **Durum makinesi kilitlenmez** | her fazda zaman aşımı zorlanır | Her fazdan çıkış var; iptal yolu çalışır; sonsuz döngü yok |
| T35 | **Kare içi kararı** | sınırda ve sınır dışında noktalar | Geometrik karar doğru; sınırda kararlı (histerezis tanımlı) |
| T36 | **Puan aritmetiği** | elle hesaplanmış vakalar | `SP = GP × (kalan/600)` birebir; bonuslar doğru |
| T37 | **Kampanya yinelenebilir** | aynı tohum kümesi iki kez | Puan dağılımı birebir aynı |
| T38 | **Sıralama kararlılığı** | kullanılan örnek sayısında | Her duyarlılık sıralamasının yanında `1/√(2(n−1))` basılır; sıra o hatanın içinde ayırt edilebilir |
| T39 | **Kablo kateneri** | durağan hâl, akıntısız | Zincir biçimi analitik katener çözümüne yakınsar (eleman sayısıyla) |
| T40 | **Eğimli zeminde altimetre** | bilinen eğim | Okuma, huzme konisi içindeki **en kısa** geometrik mesafe; düz zeminde eski davranışa indirgenir |
| T41 | **Akıntı profili geriye uyum** | profil sabit | Mevcut T6 birebir geçer; üniform akıntı özel hâl olarak korunur |
| T42 | **Toplu türev = tekil türev** | 300 rastgele durum, N'li toplu | Bağıl fark < 1e-12 (M5 çapraz doğrulama kalıbı) |
| T43 | **Paralel = sıralı** | N tohum, süreç havuzu / tek süreç | Çıktılar bit düzeyinde aynı |

---

## 7. Kilometre taşları ve bağımlılıklar

| Taş | Kapsam | Kabul | Boyut | Bağımlı |
|---|---|---|---|---|
| **M6a** | Ayrık zaman omurgası, `MeasurementBus`, ZOH, RNG disiplini, sinyal kanalları, sınır/sağlık denetimi | T13, T14, T16 | orta | — |
| **M6b** | Sensör katmanı: IMU, derinlik, altimetre, DVL, GPS, manyetometre | T15, T17, T18 | **büyük** | M6a |
| **M7** | Ölü bant/doyma/kuantizasyon, batarya modeli, kısıtlı ters dağıtım | T19–T22 | orta | M6a |
| **M8** | Kontrol (gerçek durumla): Oto İrtifa, Oto Kerteriz, derinlik, hız, roll/pitch; `verify/linearize.py` | T23–T28 | **büyük** | M7 |
| **M9** | ESKF + NEES/NIS + ölü hesap sürüklenmesi | T29–T31 | **büyük** | M6b |
| **M9b** | Kontrolü kestirime bağla | T32 | küçük | M8, M9 |
| **M10** | Güdüm + görev durum makinesi + saha + tespit vekili | T33–T35 | orta | M9b |
| **M13** | Performans (topluluk vektörizasyonu), paralel koşu, gerçek zamanlı kip + köprü arayüzü | T42, T43 | orta | M6a |
| **M11** | Puanlama + Monte Carlo kampanyası + puan üzerinde Sobol | T36–T38 | orta | M10, M13 |
| **M12** | Kablo, akıntı profili, eğimli zemin, dalga | T39–T41, T44–T46 | **büyük** | M6b |

**Kritik yol:** M6a → M6b → M9 → M9b → M10 → M11.
M7 → M8 kolu M6b ile paralel yürüyebilir (M8 gerçek durumla çalıştığı için
sensörleri beklemez). **M13, M11'den önce bitmelidir**; yoksa kampanyalar
12 saat sürer ve M11 pratikte kullanılamaz. M12 en pahalı ve en belirsiz
taş; M10 bittikten sonra, gerçek bozucu önceliklerine göre budanabilir.

**Her taşın bitiş ritüeli:** kabul testleri geçer → `ruff check` +
`ruff format --check` temiz → `docs/DECISIONS.md`'ye numaralı kararlar →
`docs/HANDOVER.md` güncel → `python -m uwsim.verify.report` →
`python tools/make_devir.py` → commit.

---

## 8. Neyi iddia etmiyoruz (her taşta güncellenir)

Donanımsız bir simülasyonun dürüst sınırı. Bu liste kısaldıkça değil,
**doğru kaldıkça** değerlidir.

1. **Gürültü büyüklükleri datasheet gerektirir.** Yapı doğru, sayılar yer
   tutucu. Bir sensör modelinin biçimi doğru olup büyüklüğü 10 kat yanlış
   olabilir; bu, kestirim sonuçlarını niteliksel olarak doğru, niceliksel
   olarak güvenilmez yapar.
2. **Kamera ve görüntü yok.** Tespit vekili bir zamanlama modelidir, bir
   algılama modeli değildir. 30 puanlık nesne tespiti simülasyonda **temsil
   edilmiyor**.
3. **Hidrodinamik katsayılar hâlâ köşegen ve "örnek".** Ek kütle ve sönüm
   bağlaşımı yok; BEM/CFD türetmesi yapılmadı. M5 ek kütlenin yatay yolda
   birinci sırada olduğunu ölçtü (SIM_SPEC 8.3 onu 5. sıraya koyuyor) ve
   mekanizma **kesinleştirilmedi**.
4. **İtki ilerleme hızından bağımsız** (karar 38) → ileri seyir hızı
   iyimser. M7 batarya çökmesini ekler ama advance ratio etkisini eklemez.
5. **Metasantrik etki yok** (karar 32): batmış hacim tablosu φ=θ=0'da
   üretiliyor. Yüzeydeki salınım fazları için bu gerçek bir eksiklik.
6. **Donanım-yazılım etkileşimi yok:** gerçek saat kayması, veri yolu
   doygunluğu, görev süresi aşımı, yazılım çökmesi/yeniden başlaması. M13
   köprü arayüzünü kapatır ama HIL yapmaz.
7. **Simülasyon en iyi hâlde kendi parametrelerine sadıktır.** Gerçeğe
   uygunluk ancak havuz ve deniz ölçümüyle doğrulanır. Bu belgedeki bütün
   doğrulama, *modelin kendi içinde tutarlı ve belgeye sadık olduğunu*
   gösterir — *gerçeği temsil ettiğini* göstermez. İkisini karıştırmak bu
   projenin yapabileceği en büyük hatadır.

---

## 9. Kaynaklar (SIM_SPEC 12'ye ek)

- T. I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*
  (kontrol ve güdüm bölümleri; ters dağıtım).
- J. Sola, *Quaternion kinematics for the error-state Kalman filter* (ESKF).
- Y. Bar-Shalom, X.-R. Li, T. Kirubarajan, *Estimation with Applications to
  Tracking and Navigation* (NEES/NIS tutarlılık testleri).
- IEEE Std 952 (jiroskop gürültü terimleri, Allan varyansı ve `σ_c/√Δt`
  dönüşümü).
- ASME V&V 20 / NASA-STD-7009 (doğrulama ve geçerleme disiplini; M5'in
  zaten izlediği çerçeve).
- TEKNOFEST 2027 İnsansız Su Altı Sistemleri Teknik Şartnamesi: Madde 4.2.1
  (zemin), 7.2.2 (zorunlu Oto İrtifa / Oto Kerteriz), 7.3.1 ve 7.3.2.3
  (simüle veri yasağı), 8.2.4 (Test ve Doğrulama Altyapısı Ödülü).
