# uwsim — devir belgesi (tek dosya)

> **Yeni bir sohbete bu dosyayı ver.** İçinde projenin durumu, mimarisi,
> ölçülmüş doğrulama sonuçları ve bütün tasarım kararları var. Başka bir
> dosyayı okumadan devam edilebilir.
>
> Bu dosya **üretilir**: `python tools/make_devir.py`. Elle düzenleme;
> değişiklik `docs/HANDOVER.md`, `docs/VALIDATION.md` ya da
> `docs/DECISIONS.md` dosyalarına yapılır.

Proje kökü: `C:\Users\yasin\OneDrive\Desktop\auv_sim`

- 616 test fonksiyonu (235 tasarım kararı, ~20454 satır kod). Parametreli testler birden çok koşu ürettiği
  için `pytest` daha yüksek bir sayı bildirir.
- Üretildiği an: `python tools/make_devir.py`

---

## İçindekiler

- [Bölüm A — Durum, mimari, sıradaki iş](#bölüm-a--durum-mimari-sıradaki-iş) — Projenin o anki durumu: ne yapıldı, nasıl çalışıyor, ne kaldı.
- [Bölüm B — Doğrulama sonuçları (ölçülmüş)](#bölüm-b--doğrulama-sonuçları-ölçülmüş) — `python -m uwsim.verify.report` ile üretilen rapor. Buradaki her sayı o koşuda gerçekten ölçülmüştür.
- [Bölüm B2 — Donanım hazırlık planı](#bölüm-b2--donanım-hazırlık-planı) — Tezgah ve havuz ölçüm planı: her `YER TUTUCU` değeri hangi ölçümle değişir, hangi sırayla.
- [Bölüm C — Tasarım kararları](#bölüm-c--tasarım-kararları) — Neden böyle yapıldığının numaralı kaydı. Bir kararı değiştirmeden önce gerekçesini burada oku.

---

## Bölüm A — Durum, mimari, sıradaki iş

> Kaynak: `docs/HANDOVER.md`

### Devir belgesi — uwsim

> **Yeni bir sohbete bu dosyayı okut, aynı yerden devam edilebilir.**
> Bu dosya projenin o anki durumunu, nasıl çalıştığını, nelerin
> doğrulandığını ve sıradaki işi anlatır. Tasarım gerekçeleri
> `docs/DECISIONS.md`'de (216 numaralı karar), ölçüm sonuçları
> `docs/VALIDATION.md`'de, şartname `SIM_SPEC.md` ve `SIM_SPEC_2.md`'de.
> Donanım geldiğinde yapılacak ölçümler `docs/DONANIM_HAZIRLIK.md`'de:
> her `YER TUTUCU` değerin hangi ölçümle değişeceği, ölçülen etkiye göre
> sıralanmış.

Son güncelleme: 2026-12-26 (§0); §1-§11 büyük ölçüde 2026-12-11 tarihlidir.

---

#### 0. Güncel durum (2026-12-26)

§2'den sonra eklenenler: DVL'siz navigasyon (Faz 1, 3), su optiği ve
kamera modeli (Faz 2), görev gerçekliği düzeltmeleri, görsel ikiz.

| Konu | Nerede |
|---|---|
| DVL alınmayacak; hız ve konum itki modeli + kamera + şamandıra ya da GPS ile | `docs/ARASTIRMA_FAZ1.md`, `docs/ARASTIRMA_FAZ3_GORSEL_DVL.md` |
| Kamera ve su optiği (arama irtifası artık 0,5 m: karar 424) | `docs/ARASTIRMA_FAZ2_RENDER.md`, `docs/VALIDATION_FAZ2_EK.md` |
| Puanı şişiren hataların düzeltilmesi (kararlar 414-426) | `docs/DECISIONS_FAZ2_EK.md` |
| Güncel görev kampanyası | `tools/kampanya.py`, `docs/VALIDATION_GOREV.md` |
| Görsel ikiz | `python -m tools.gorsel_ikiz --kip samandira --seed 1 --ac` |
| Mekanik ve elektrik ekiplerinden istekler | `docs/ekip/istekler.html` |

**Kampanya sonucu** (920 koşu, 100 üzerinden görev puanı): şamandıra 92,
araca takılı GPS 77; gerçek optik modelle ve 6 NTU suda şamandıra 79.
Sonra obje arama düzeltildi (kararlar 424-426): 6 NTU'da tespit 16 koşuda
8'den 11'e, 1 NTU'da 8 koşuda 4'ten 7'ye çıktı. Kalan sınır konum hatası.
Koşulların hepsi varsayımdır.

> **2026-12-26'dan önceki bütün görev puanları şişkindir** (bu belgenin
> §5'i ve `docs/VALIDATION.md` dahil): tespit aracın sandığı konumdan
> yapılıyordu, yüzeyden yüzen araç puan alıyordu. Fizik, sensör ve
> kontrol ölçümleri bundan etkilenmez.

---

#### 1. Proje nedir

`C:\Users\yasin\OneDrive\Desktop\auv_sim` — TEKNOFEST 2027 İnsansız Su Altı
Sistemleri Yarışması **İleri Kategori** için bir su altı aracı (AUV)
simülasyonu. Git deposu (`main`; ilk commit `f951a76`, M0-M5).

Girdi belgeleri (okundu, değiştirilmedi):

* `2027_İnsansız_Su_Altı_Şartnamesi_nihai_TR__jj1nd.pdf` — 43 sayfa yarışma
  şartnamesi.
* `SIM_SPEC.md` — simülasyonun **bağlayıcı** teknik şartnamesi. Bölüm 0-12,
  T1-T12 doğrulama testleri, M0-M4 kilometre taşları. Bütün tasarım
  kararları bu belgeye dayanır.
* `SIM_SPEC_2.md` — **Aşama 2 şartnamesi** (bağlayıcı, yazıldı 2026-12-11):
  otonomi yığını. Ayrık zaman omurgası, sensörler, aktüatör gerçekçiliği,
  kontrol, kestirim, güdüm/görev, puanlama, bozucular, performans.
  M6-M13 taşları ve T13-T43 kabul testleri. Donanımsız yapılabilecek
  kapsamın tamamı orada.

##### Şartnameden kritik kısıt

> Madde 7.3.1 ve 7.3.2.3: Komuta Kontrol ekranında **simüle veri** tespit
> edilirse o maçın puanı **sıfır**; tekrarı **diskalifiye**.

Bu yüzden `uwsim` ayrı bir pakettir ve **yarışma yazılımına asla import
edilmez**. Her çıktı dosyası `source: sim` etiketi taşır (CSV'nin ilk
satırı ve meta veri JSON'u).

##### Görevin özeti (İleri Kategori)

Deniz ortamı (liman/korunaklı koy). 3 dk hazırlık + **10 dk görev**. Araç
otonom olarak su altından Kare 1 ve Kare 2'ye gidip her birinin içinde
yüzeye çıkacak, kamerayla nesne tespit edip ekranda gösterecek, sonra
varış noktasına dönüp yüzeye çıkacak. Puan: 20 (Kare 1 yüzeye çıkış) +
20 (Kare 2) + 15 (tespit ve gösterim) + 15 (doğru karede işaretleme) +
30 (varış) = 100. `SP = GP × (kalan saniye / 600)` ve **yalnızca
Tablo 3'ün tamamını** bitiren takımlara verilir; bonuslar azami 20.
Maç başına en fazla 220 = 100 GP + 100 azami SP + 20 BP.

Obje **tektir**, karelerden birinin içindedir, hangisinde olduğu
kurayla belirlenir ve takıma önceden söylenmez (Madde 7.2.1). Araca
takılı GPS seçeneğinde araç konum düzeltmesi için en fazla **5 kez** ve
toplam **60 saniye** yüzeye çıkabilir (Madde 7.3.1).

Maddelerin tamamı ve her birinin hangi dosyadaki hangi değeri
belirlediği: `docs/SARTNAME_BULGULAR.md`. Kare boyu **4 m x 4 m**
(Madde 7.2.1), varış kabul yarıçapı **4 m**.

Araç kısıtları: ≤25 kg, hiçbir boyut >120 cm, ≤50 V DC, 20 m basınç
dayanımı, bağlı kablo ≥50 m (otonomi sırasında yalnızca telemetri),
zorunlu donanım: kamera + ışık + altimetre/iskandil/DVL + IMU veya
manyetometre + GPS/GNSS, zorunlu **Oto İrtifa** ve **Oto Kerteriz**.

---

#### 2. Durum: hepsi tamam

| Taş | Kapsam | Kabul testleri | Durum |
|---|---|---|---|
| M0 | İskelet + parametre sistemi | T8, T9 | tamam |
| M1 | 1-DOF dikey model | T2, T5 | tamam |
| M2 | Tam 6-DOF | T1, T3, T4, T11, T12 | tamam |
| M3 | Akıntı ve yüzey | T6, T7a, T7b | tamam |
| M4 | İticiler | T10 | tamam |
| M5 | Doğrulama altyapısı (çift doğrulama) | — | tamam |
| M6a | Ayrık zaman omurgası, `MeasurementBus`, ZOH, RNG disiplini | T13, T14, T16 | tamam |
| M6b | Sensör katmanı (IMU, derinlik, altimetre, DVL, GPS, mag, AHRS) | T15, T17, T18 | tamam |
| M7 | Aktüatör gerçekçiliği: ölü bant, doyma, batarya, ters dağıtım | T19-T22 | tamam |
| M8 | Kontrol: Oto İrtifa, Oto Kerteriz, derinlik, hız, roll/pitch | T23-T28 | tamam |
| M9 | ESKF + NEES/NIS tutarlılık + ölü hesap sürüklenmesi | T29-T31 | tamam |
| M9b | Kontrolü kestirime bağla | T32 | tamam |
| M10 | Güdüm + görev durum makinesi + saha + tespit vekili | T33-T35 | tamam |
| M11 | Puanlama + Monte Carlo kampanyası + puan üzerinde duyarlılık | T36-T38 | tamam |
| M12 | Kablo, akıntı profili, eğimli zemin, dalga | T39-T41, T44-T46 | tamam |
| M13 | Toplu türev, paralel koşu, gerçek zamanlı kip + köprü arayüzü | T42, T43 | tamam |

**M5 SIM_SPEC'te yoktur.** Kullanıcı "çift doğrulamayla simülasyonun
doğruluğunu garantileyecek adımları uygula, donanım gerektirmeyen her şeyi
yapalım" dediği için tanımlandı. Şartname 8.2.4'teki *Test ve Doğrulama
Altyapısı Ödülü*'ne de hizmet eder.

**580 test, 580 geçti, 0 başarısız, 0 atlandı** — son tam koşu 51 dk 52 s
(`python -m pytest -q --no-header -rs`, 2026-12-11), birleşik ağacın
tamamı: M0-M13 ve dalga modeli dahil. `ruff check .` ve
`ruff format --check .` temiz.

**Aynı klasörde iki oturum çalıştı.** Biri M11/M12'nin kablo-akıntı-zemin
parçalarını, üretim görev yolunu ve hard-iron kestirimini yazdı; öteki
dalga modelini (`uwsim/environment/waves.py`, `tests/test_t44_t46_waves.py`,
kararlar 217-226). Bugün çakışmadılar çünkü biri yeni dosyalar açtı,
öteki mevcut dosyaları düzenledi; kararlar 1-226 sıralı, boşluk ve tekrar
yok. **Devam edilecekse ikinci oturum ayrı bir worktree'de çalışmalı:**
aynı dosyaya iki taraftan yazmayı hiçbir şey engellemiyor ve bugünkü
tertemiz sonuç şansın eseri.

Atlanan test olmaması önemli: `importorskip` ile atlanan bir kabul testi
geçen bir teste benzer. `-rs` hiçbir şey bildirmedi, yani mesh tabanlı
T7b dahil her kabul testi gerçekten koştu.

---

#### 3. Fizik modeli (SIM_SPEC 4)

Fossen 6-DOF deniz aracı modeli.

**Çerçeveler.** NED dünya çerçevesi (x Kuzey, y Doğu, **z aşağı** =
derinlik pozitif); gövde çerçevesi x ileri, y sağ, z aşağı.

**Durum.** `x = [p_n, q, ν, f_thr]`, uzunluk `13 + n_itici`.
`p_n = [x,y,z]`, `q = [qw,qx,qy,qz]` birim kuaterniyon (gövde→NED),
`ν = [u,v,w,p,q,r]` gövde çerçevesinde **mutlak** hız (yere göre),
`f_thr` itici itkileri (gecikmeli olduğu için durumun parçası).

**Hareket denklemi** (akıntının tam formu):

```
v_c_b = R(q)ᵀ · v_c_n
ν_r   = ν − [v_c_b; 0, 0, 0]
a_c   = [S(ω_b) · v_c_b; 0, 0, 0]

(M_RB + M_A)·ν̇ = τ_hs + τ_thr + τ_ext
                  − C_RB(ν)·ν        ← mutlak hız
                  − C_A(ν_r)·ν_r     ← bağıl hız
                  − D(ν_r)·ν_r       ← bağıl hız
                  − M_A·a_c
```

`a_c` terimi `d/dt(Rᵀ·v_c_n) = −S(ω_b)·v_c_b`'den gelir ve yalnızca araç
dönerken sıfırdan farklıdır. Ayrı bir kuvvet kaynağı (`current_accel`)
olarak loglanır.

**İşaret kuralı.** Bütün dış kuvvetler sağ tarafta toplam bir wrench
olarak. NED'de yerçekimi `[0,0,+W]`, kaldırma `[0,0,−B]`.

**Coriolis** (Fossen Teorem 3.2):
`C = [[0₃, −S(M₁₁ν₁+M₁₂ν₂)], [−S(M₁₁ν₁+M₁₂ν₂), −S(M₂₁ν₁+M₂₂ν₂)]]`,
skew-simetrik, dolayısıyla iş yapmaz.

**İticiler** (SIM_SPEC 4.7): `B_thr[:,i] = [d_i; r_i × d_i]`,
`f_cmd = eğri(pwm, V)` (PWM×voltaj iki boyutlu interpolasyon),
`ḟ = (f_cmd − f)/T`, `τ_thr = B_thr · f`.

**Birimler.** İçeride her zaman SI. Dönüşüm yalnızca parametre
yükleyicide, `pint` ile.

---

#### 4. Repo yapısı

```
uwsim/
  __init__.py          __version__, SOURCE_TAG = "sim"
  cli.py               python -m uwsim.cli --vehicle ... --env ... --pwm ...
  core/
    frames.py          R(q), S(a), cross3 (hızlı), kuaterniyon, Euler
    state.py           State(p_n, q, nu, f_thr), önbellekli rotation
    integrator.py      rk4_step
    simulator.py       ForceSource protokolü, 6 kaynak, adım döngüsü, SimResult
  params/
    units.py           tek pint dönüşüm noktası, boyut kontrolü
    schema.py          Param (value+unit+source+belirsizlik), ParamSpec
    loader.py          YAML→SI (load_*_spec) + türetilmiş matrisler (build_*)
    sampling.py        tohumlu Monte Carlo örnekleme
    bus.py             MeasurementBus — otonominin gördüğü **tek** yüzey (M6a)
    signals.py         Channel, Event, ChannelRecorder
    scheduler.py       iki oranlı kapalı döngü, ZOH, TruthView, sağlık denetimi
    parallel.py        süreç havuzu; işçilere nesne değil **tarif** gider (M13)
  physics/
    rigid_body.py      M_RB, C, check_inertia
    added_mass.py      M_A, C_A
    damping.py         D(ν_r), ½ρCdA
    hydrostatics.py    W, B(h), r_b(h), τ_hs, SubmergedTable
    thrusters.py       B_thr, ThrustCurve, ThrusterBank, pseudo_inverse
    battery.py         V_oc(SOC) − I·R, pervane disk teorisi, BatteryPlant (M7)
    batch.py           toplu türev (N, 13+n); 115 kat hızlı (M13)
  sensors/             ← M6b; hepsi `SensorSource` protokolü
    base.py            sensor_rng, BiasRandomWalk, kuantizasyon, doyma
    imu.py depth.py altimeter.py dvl.py gnss.py magnetometer.py ahrs.py
    config.py          YAML'dan sensör takımı
  autonomy/            ← M7-M9b; gerçek durumu **görmez** (T16)
    base.py            ConstantCommand, ScriptedCommand, RecordingAutonomy
    allocation.py      kutu kısıtlı WLS, artık bildirimi, ölü bant (M7)
    control.py         kademeli PID, Oto İrtifa, Oto Kerteriz (M8)
    estimator.py       DirectEstimator (doğrudan ölçüm)
    eskf.py            hata durumlu Kalman filtresi, Solà formülasyonu (M9)
    nav.py             EskfEstimator — DirectEstimator ile aynı arayüz
    guidance.py        bakış-mesafeli LOS, çapraz yol, Dubins (M10)
    stack.py           ControlAutonomy: kestirim→güdüm→kontrol→dağıtım
  mission/             ← M10-M11
    field.py           saha geometrisi, Chebyshev kare kararı, histerezis
    fsm.py             görev durum makinesi + **kilitlenmezlik kanıtı**
    detection.py       tespit vekili (kamera modeli DEĞİL)
    autonomy.py        MissionGuidance: fsm + yol takibi + tespit
    scoring.py         GP/SP, puan dökümü; yörüngeden ölçülür (M11)
    run.py             konfigürasyondan tam görev koşusu + puan dökümü
  environment/
    environment.py     EnvParams (ρ, g, akıntı, zemin), altitude()
    seabed.py          düz/eğimli zemin, koni içinde en kısa dönüş (M12)
    current.py         üniform / kayma profili / gust (M12)
    cable.py           durağan zincir, analitik katenere yakınsar (M12)
    waves.py           Airy dalga alanı (JONSWAP/PM) + dalga kuvveti (M12)
  io/
    logger.py          CSV + meta veri JSON (source, hash, seed, run_id)
    bridge.py          ROS 2 topic + MAVLink eşlemesi, gerçek zamanlı kip (M13)
  verify/              ← M5+, simülatörün DIŞINDA durur
    reference.py       scipy solve_ivp DOP853 ile çapraz doğrulama
    convergence.py     gözlenen yakınsama mertebesi
    energy.py          güç dengesi, hidrostatik potansiyel, enerji denetimi
    benchmarks.py      7 analitik kapalı form kıyası
    sensitivity.py     Monte Carlo duyarlılık (SIM_SPEC 8.3)
    linearize.py       denge noktasında sayısal A, B; özdeğerler, marjlar (M8)
    filter_consistency.py  NEES/NIS χ² tutarlılık testleri (M9)
    campaign.py        puan dağılımı ve **puan üzerinde** duyarlılık (M11)
    scenarios.py       temsili doğrulama senaryoları
    report.py          docs/VALIDATION.md üretir
configs/
  vehicles/example_auv.yaml          SIM_SPEC 7.4'ten birebir + inertia_about
  thrusters/example_thruster.yaml    ÖRNEK VERİ (gerçek ürün değil)
  environments/pool.yaml             ρ=1000, akıntı yok, zemin 3 m
  environments/harbor.yaml           ρ aralıklı, akıntı aralıklı, zemin 8 m
  environments/sea.yaml              ρ=1025, zemin 20 m (görev ortamı)
  sensors/example_suite.yaml         tam sensör takımı (M6b)
  fields/teknofest_2027.yaml         saha; ölçüler `TBD — şartname` işaretli
tools/
  submerged_volume_table.py          STL/analitik → V_sub(h), r_b(h) CSV
examples/
  example_scenario.py                M4 örnek senaryosu + grafik
tests/                               T1-T43 kabul testleri + değişmezlik
docs/
  DECISIONS.md                       216 numaralı tasarım kararı
  DONANIM_HAZIRLIK.md                tezgah ve havuz ölçüm planı
  VALIDATION.md                      ÜRETİLİR (python -m uwsim.verify.report)
  HANDOVER.md                        bu dosya
```

##### Parametre sistemi

Her YAML parametresi `value` + `unit` + `source` (zorunlu) taşır, ve en
fazla bir belirsizlik alanı: `sigma`, `sigma_pct` ya da `range`. Eksik
`source` hata verir — parametrenin nereden geldiği bilinmeden simülasyon
anlamsızdır. Konfigürasyon sha256 ile hash'lenir ve çıktı meta verisine
yazılır.

##### Determinizm (SIM_SPEC 2.3)

Aynı tohum + aynı konfigürasyon → **bit düzeyinde aynı** çıktı. Çıktıda
duvar saati **yoktur** (determinizm, köken bilgisinden önceliklidir).
`tests/test_t12_determinism.py` bunu ayrı süreçte de sınar.

---

#### 5. Neler doğrulandı (ölçülmüş sayılar)

Doğruluk **dört bağımsız yolla** sınanır; her biri farklı bir hata sınıfı
yakalar:

| yol | ne denetler | ölçülen |
|---|---|---|
| **İkinci uygulama** `tests/test_m2m3_crosscheck.py` | türev fonksiyonunu belgeye karşı; hızlı yolların (cross3, coriolis_force, damping_force) fiziği bozmadığını | 300 rastgele durumda **1e-12** bağıl |
| **İkinci integratör** `verify/reference.py` | zaman integrasyonunu, adım boyu seçimini. **Türevi denetlemez** (iki yol da onu çağırır) | 5 s'de konum **1.9e-9 m**, açı **3.0e-8 rad** |
| **Kapalı form** `verify/benchmarks.py` | türev fonksiyonunun kendisini | 7/7 geçti, en kötüsü %0.017 |
| **Değişmezlik** `tests/test_invariance.py` | yapısal özellikleri, referanssız | 15/15 geçti |

##### Analitik kıyaslar (7/7)

| kıyas | bağıl hata | neyi denetler |
|---|---|---|
| `terminal_velocity` | 6.1e-14 | hidrostatik + lineer/kuadratik sönüm |
| `linear_drag_relaxation` | 9.3e-16 | M⁻¹, kapalı üstel form |
| `quadratic_drag_decay` | 6.1e-14 | kuadratik sönüm kapalı formu |
| `roll_pendulum_period` | 1.7e-4 | hidrostatik moment kolu + atalet + A |
| `constant_body_rate` | 2.3e-15 | kuaterniyon kinematiği |
| **`torque_free_precession`** | **3.0e-14** | **C_RB ve C_A'nın dönme bloğu** |
| `current_drift` | 6.5e-8 | akıntının tam formu, ν_r |

`torque_free_precession` en değerlisidir: `Ω = ω₃·(J₁−J₃)/J₁` yalnızca
Coriolis teriminden doğar. Yanlış bir C matrisi enerjiyi de, açısal
momentumu da koruyabilir ama presesyon hızını tutturamaz. Kıyasın boş
olmadığı, Coriolis kapatılınca presesyonun hiç olmamasıyla gösterilir.

##### Değişmezlik testleri (referanssız)

* **Sapma kovaryansı:** bütün problemi NED z ekseni etrafında ψ kadar
  döndürmek (başlangıç yönelimi *ve* akıntı) yörüngeyi aynı miktarda
  döndürür ve gövde hızlarını **hiç** değiştirmez (1e-9).
* **Yatay öteleme değişmezliği:** x, y kaydırmak hiçbir şeyi değiştirmez.
* **Zaman tersinirliği:** sönüm kapalıyken ileri koş → hızları ters çevir
  → aynı süre koş → başa dön (1e-7 m). Sönüm açıkken tutmaz (kanıt).
* **Akıntıda tersinirlik akıntının da ters çevrilmesini gerektirir** —
  `ν_r = ν − [v_c_b;0]` olduğundan. Bu bir kusur değil, akıntının tercihli
  bir yön tanımlamasının sonucudur ve akıntının denklemlere tam olarak bir
  akış yönü gibi girdiğini doğrular.

##### Sayısal nitelik

| ölçüm | sonuç |
|---|---|
| gözlenen yakınsama mertebesi (ortanca) | **~4.0** (RK4 beklendiği gibi) |
| güç dengesi artığı `νᵀMν̇ − νᵀτ` | **5.7e-15** (göreli) |
| mekanik enerji sapması (60 s, korunumlu) | **1.5e-10** |
| `P_coriolis_rb` (iş yapmamalı) | **1.2e-16** |
| mesh vs analitik hacim (kutu / silindir) | 1.4e-16 / 1.0e-4 |

> **Uyarı:** serbestlik maskesi (`dof_mask`) varken güç dengesi artığı
> sıfır **değildir** ve bu doğrudur: kilitli serbestlikte kısıt kuvveti iş
> yapar. Tam 6-DOF'ta 1.5e-16, heave kilitliyken ≈1 W. Enerji denetimi tam
> 6-DOF koşularla yapılır.

##### Aşama 2 ölçümleri (M6-M13)

**Kontrol (M8, gerçek durumla):**

| ölçüm | sonuç |
|---|---|
| derinlik basamağı kalıcı hata | 1.1 mm |
| derinlik aşımı | 2.53 cm |
| kerteriz kalıcı hata | -0.0403° |
| kerteriz salınımı | 0.0608° |
| irtifa kalıcı hata | -1.1 mm (min irtifa 1.977 m) |
| yan kayma açısı β ölçülen / kapalı form | 20.55° / 20.54° |

**Açık döngü kararsızlık (M8, `verify/linearize.py`):** 0.8 m/s'te baskın
mod **yön** kararsızlığı, +1.692 1/s, özvektörü `r`, `yaw`, `v` ile
baskın (pitch modu 0.121 ± 1.644j ile ikinci sırada). Büyüme oranı
`2.287·u − 0.137` → **kritik hız 0.060 m/s**. Karar 42'nin
"pitch kararsızlığı" ifadesi bu ölçümle düzeltildi.

**Kestirim (M9, ESKF):** NEES Monte Carlo 12 koşu, ortalama **14.398**,
χ² bandı [12.062, 18.254] → **tutarlı**. Kanal başına NIS: derinlik
1.064, DVL 2.979, manyetometre 1.949 — hepsi bandında. Konum RMSE
0.013 m. Testin boş olmadığı **iki yönde** gösterildi: beyan edilen
kovaryans 10 kat küçültülünce NEES 146.121 ("iyimser"), 10 kat
büyütülünce 7.512 ("karamsar").

**Gözlemlenebilirlik (M9, ölçüm):** yaw jiroskop sapması
**manyetometreyle** gözlemlenebilir, manevrayla değil. σ_bg,z/σ₀:
0.052 (dururken + mag), 0.052 (süpürme + mag), **0.958** (dururken,
mag yok), **0.639** (süpürme, mag yok). Roll/pitch sapmaları her
durumda ~0.05.

**DVL'nin değeri (M9, 180 s):** DVL açıkken yatay RMSE 0.035 m
(σ 0.729 m); DVL kapalıyken 164.859 m (σ 554.292 m) — 4700 kat.

> **UYARI — aşağıdaki SP sayıları geçersiz.** Süre puanı artık yalnızca
> Tablo 3'ün **tamamını** bitiren koşulara veriliyor (Madde 7.3.2,
> sayfa 34; karar 228). Eski tanım kısmi başarıya da SP veriyordu, yani
> buradaki ve `docs/VALIDATION.md`'deki bütün SP sayıları (36.47,
> 33.67, 29.91) **şişkindir** ve yeniden koşulmalıdır. Özellikle
> karar 226'nın dalgalı koşusu (80/100 GP) yeni tanımda **SP = 0**
> alır. GP sayıları etkilenmedi. Puan **kalemleri** de değişti
> (`kare1_tespit`/`kare2_tespit` -> `tespit_gosterim`/
> `tespit_dogru_kare`), yani kalem bazlı eski ölçümler de yeniden
> okunmalı.
>
> **Görev süreleri de geçersiz.** Kare boyu 10 m varsayımından 4 m'ye
> indi (Madde 7.2.1, karar 227) ve arama deseni döngüsel oldu
> (karar 233); aşağıdaki 397.62 s ve 370.66 s bitiş süreleri eski
> geometriye ait. Düzeltmeden sonra ölçülen tek koşu (tohum 1, 600 s,
> dalgasız, test takımı): Kare 1 tespiti t = 86.04 s, Kare 2 tespiti
> t = 211.16 s, varış t = 349.88 s, GP 100/100. Kampanya sayıları
> yeniden koşulmadı.
>
> **Hard-iron tablosu da yeniden ölçüldü** (karar 234): 4 m'lik karedeki
> sıkı döngüsel desen aracı sürekli döndürdüğü için hard-iron çok daha
> gözlemlenebilir oldu. Yatay hatalar ~2 kat düştü (kestirim 0.105 ->
> 0.0485 m, kalibre 0.091 -> 0.0526 m) ve **yatay konumdaki sıralama
> ters döndü**: kestirim artık kalibreden %8 iyi. Karar 214'ün
> çekirdeği yaw'da ayakta (kalibre 0.1242° < kestirim 0.1653°).
>
> **Kilitlenme testi sessizce boşalmıştı; artık iki test var**
> (karar 235). `test_ignoring_the_declared_bias_reproduces_the_lock_out`
> HEAD'de (42f98c2) geçiyordu, çalışma ağacındaki **commit edilmemiş**
> T47/T48 işiyle düşüyordu (DVL red oranı 0.0575, eşik > 0.30). Sebep
> `uwsim/autonomy/nav.py`in yeni **yeniden kilitlenme** mekanizması:
> bir kanalda kabul edilen son güncellemeden beri geçen boşluk
> `reacquire_gap` (1.0 s) aştıkça o blok `max_inflation`a (50×) kadar
> şişiriliyor, NIS kapısı genişliyor ve güncellemeler yeniden kabul
> ediliyor. Ölçüldü: aynı koşuda `n_inflated = {"dvl": 20}`. Yani
> mekanizma tam da testin üretmeye çalıştığı kilitlenmeyi kırıyordu ve
> test, sapma disiplini bozulsa bile sessiz kalır hâle gelmişti.
> Sebep dosya düzeyinde `nav.py`e (+ onu çağıran `mission/run.py`)
> daraltıldı; `sensors/*` ve `eskf.py` tek başlarına yetmiyor.
> `velocity_from_thrust` `nav.py`de yeni olduğu için ikisi ayrılamıyor.
>
> Çözüm: kilitlenme testi artık `reacquire_gap = inf` ile koşuyor
> (ölçtüğü olgu o yol olmadan tanımlı) ve yeniden kilitlenmenin
> kilitlenmeyi kırdığı **ayrı** bir testle ölçülüyor
> (`test_the_reacquire_path_breaks_the_lock_out`). İki anahtar da test
> tarafında çevriliyor; `nav.py` ve `run.py` değişmedi.

**Görev (M10, tam 600 s koşu):** görev **397.62 s**'de tamamlandı,
Kare 1 tespiti 121.0 s, Kare 2 tespiti 253.36 s, bitiş konumu
(2.5, 0.3, 0.1), **202 s kaldı**. Puan: 100/100 GP,
SP = 100 × 202/600 = **33.67**.

**Performans (M13):** toplu türev referans türevle 300 durumda
mutlak **1.42e-14**, bağıl **1.38e-13** farkla örtüşüyor; hız
0.047 s'ye karşı 5.440 s → **114.9 kat**. Hızlanma yalnızca fiziği
kapsar (karar 164).

**Kablo (M12):** ayrık zincir analitik katenere **ikinci mertebeden**
yakınsıyor (50 m kablo, 40 m açıklık, analitik sarkma 13.2719 m):
n=10 → 7.1e-2 m, 20 → 1.8e-2, 40 → 4.4e-3, 80 → 1.1e-3, 160 → 2.8e-4.
Eleman boyu yarıya inince hata dörde bölünüyor.

**Üretim görev yolu (karar 200-207):** konfigürasyon dosyalarından
koşan görev **370.66 s**'de tamamlanıyor, 218.8 s kalıyor,
GP **100/100**, SP **36.47**, yatay konum hatası 0.55 m. NIS kapısında
red oranı derinlik %0.0, DVL %0.2, manyetometre %0.0.

Beyan edilen sapmalar ölçüm kovaryansına katılmadan önce aynı koşu
**178. saniyede saha sınırı dışına çıkıp iptale gidiyordu**: red oranı
DVL %85 / derinlik %30 / manyetometre %26, yatay hata 210 saniyede
104 m, puan 30/100. Kapı eşiği (30) değişmedi; yalnızca doğru beslendi.

**Yatay hata bütçesi (karar 208, 209):** tam görev koşusunda yatay
konum hatası 0.552 m. Dört seçenek ölçüldü:

| değişiklik | yatay hata (son / maks / ort) | yaw rms |
|---|---|---|
| taban (dosyadaki beyanlar) | 0.552 / 0.578 / 0.439 m | 0.337° |
| **manyetometre kalibre** | **0.045 / 0.061 / 0.031 m** | **0.069°** |
| derinlik sensörü merkezde + kalibre | 0.561 / 0.589 / 0.447 m | 0.331° |
| yüzeyde GPS açık | 0.400 / 1.572 / 0.537 m | 0.337° |

| hard-iron kestirimi (18 durum) | 0.141 / 0.183 / 0.105 m | 0.115° |
| kalibre + kestirim | 0.143 / 0.185 / 0.106 m | 0.113° |
| kalibre **ve** kuplaj giderilmiş | 0.045 / 0.061 / 0.031 m | 0.069° |

Bütçenin **tamamı** manyetometrede. Üç sonuç (karar 213-215):

1. **Kalibrasyon kestirimden iyi** (0.111 vs 0.141 m) ve **ikisi
   birlikte ikisinden de kötü** (0.143 m): kestirim kalibrasyonun yerine
   geçer, yanına gelmez. Gereksiz durum bedava değildir.
2. **Kalibrasyondan sonra kalan hatanın %60'ı itici akımı kuplajı.** Bu
   bir donanım önerisi: manyetometreyi güç kablolarından uzaklaştırmak,
   yazılımla elde edilebilecek her şeyden fazla kazandırıyor.
3. **GPS hatayı azaltmıyor** (dosyadaki alıcı 1.5 m sınıfı, ölü hesaptan
   kötü; maksimum hata 0.58 -> 1.57 m) ama `σ_p`'yi 1.428 -> 0.262 m
   indiriyor: filtre nerede olduğunu **biliyor**. Görev kararı σ'ya
   baktığı için değersiz değil.

**Örnekleme (karar 195-197):** lognormal örneklerde ölçülen standart
sapma beyanla örtüşüyor (beyan 10/30/50 → ölçülen 9.98/29.93/49.88) ve
negatif örnek oranı **%0**; normal dağılımda `sigma_pct = 50` ile
örneklerin **%2.26**'sı kırpılıyor.

##### Duyarlılık analizi (SIM_SPEC 8.3)

8.3 şu sırayı iddia eder: ağırlık/kaldırma → itici eğrileri → kuadratik
sönüm → akıntı → ek kütle → lineer sönüm.

**Sonuç: kısmen doğrulanır, ve sıra metriğe bağlıdır.**

* **Derinlik sapmasında** ağırlık/kaldırma ezici biçimde birinci
  (σ/nominal ≈ **%99**). Nedeni: net kaldırma kuvveti iki büyük sayının
  küçük farkıdır (W ≈ 225.6 N, B ≈ 227.6 N, fark ≈ −2 N); hacimdeki %3
  belirsizlik B'de ±6.8 N demektir, yani net kuvvetin **işareti bile**
  belirsizdir. 8.3'ün en önemli iddiası burada net biçimde doğrulanır.
* **Yatay yolda ve hızda** sıra tersine döner: ağırlık/kaldırma sondan
  ikinci olur (σ/nominal %2.6), birinci sıraya **ek kütle** geçer
  (%17.1), ikinci kuadratik sönüm (%10.1). Ek kütlenin bu kadar yukarı
  çıkması SIM_SPEC 8.3'ün onu 5. sıraya koymasıyla çelişir; muhtemel
  mekanizma C_A'daki Munk momentinin pitch salınımını, onun da dikey ve
  yatay hareketi birbirine bağlaması. **Kesinleştirilmedi; incelenmeye
  değer.**

**Pratik sonuç — ölçüm önceliği:** hacim ve ağırlık merkezi en küçük
belirsizlikle bilinmelidir (suda asılı tartım), çünkü derinlik tutma
(zorunlu Oto İrtifa ve kare içinde yüzeye çıkma puanları) buna bağlıdır.
Yatay hız tahmini için ek kütle (havuzda ivmelenme testi) ve kuadratik
sönüm (süzülme testi) ölçülmelidir.

> Zaman ufkuna **bağlı değildir.** İlk ölçümde 3-4 örnekle aksi
> görünmüştü; bu örnekleme gürültüsüydü (σ tahmininin kendi göreli hatası
> `1/√(2(n−1))`, 3 örnekte %50). 8 örnekle her iki ufukta da
> ağırlık/kaldırma birinci. Bkz. `docs/DECISIONS.md` 53.

---

#### 6. Bilinen model sınırları (bilinçli, belgelenmiş)

Bunlar kusur değil, kapsam kararıdır; her biri `docs/DECISIONS.md`'de
numaralı. Bu liste **kısaldıkça değil, doğru kaldıkça** değerlidir.

1. **Gürültü büyüklükleri datasheet gerektirir.** Sensör modellerinin
   **biçimi** doğru, sayıları yer tutucu. Bir modelin biçimi doğru olup
   büyüklüğü 10 kat yanlış olabilir; bu, kestirim sonuçlarını niteliksel
   olarak doğru, **niceliksel olarak güvenilmez** yapar.
2. **Kamera ve görüntü yok.** Tespit vekili bir **zamanlama** modelidir,
   algılama modeli değildir (karar 149-152). 30 puanlık nesne tespiti
   simülasyonda temsil edilmiyor.
3. **Hidrodinamik katsayılar köşegen ve "örnek".** Ek kütle ve sönüm
   bağlaşımı yok; BEM/CFD türetmesi yapılmadı. M5 ek kütlenin yatay
   yolda birinci sırada olduğunu ölçtü (SIM_SPEC 8.3 onu 5. sıraya
   koyuyor) ve mekanizma **kesinleştirilmedi**.
4. **İtki ilerleme hızından bağımsızdır** (karar 38) → ileri seyir hızı
   **iyimser**. M7 batarya çökmesini ekledi ama advance ratio etkisini
   eklemedi.
5. **Metasantrik etki yok** (karar 32): batmış hacim tablosu φ = θ = 0'da
   üretiliyor. Tam batmış fazlarda etkisi yok, **yüzeydeki salınım
   fazları için gerçek bir eksiklik**.
6. **Dalga modeli var ama metasantrik cevap yok.** Dalga artık
   modellenmiş durumda (`environment/waves.py`, T44-T46, kararlar
   217-225): Airy doğrusal dalga, sonlu derinlik, düzenli ya da
   JONSWAP/PM spektrumundan N bileşen. Kuvvet üç parçadır (bağıl
   batma, Froude-Krylov + ek kütle, sürükleme artışı), derinlik
   sensörü dalga basıncını okur ve GPS kapısı o andaki serbest yüzeye
   göre açılır. Aşağıdaki tablo bu kod yazılmadan önce elle
   hesaplanmıştı ve model onu **birebir** üretiyor (T44) -- M5'in
   çift doğrulama kalıbı:

   | dalga | z=0.15 m | z=4 m | z=5 m | derinlik okuması salınımı |
   |---|---|---|---|---|
   | H=0.3 m, T=3 s (rüzgar) | 0.294 m/s (%49) | 0.053 (%9) | 0.034 (%6) | ±0.14 m |
   | H=0.5 m, T=4 s | 0.378 m/s (%63) | 0.144 (%24) | 0.112 (%19) | ±0.24 m |
   | H=0.5 m, T=6 s (ölü deniz) | 0.263 m/s (%44) | 0.172 (%29) | 0.154 (%26) | ±0.25 m |

   **Kritik olan yörüngesel itme değil, derinlik ölçümü:** yüzeye çıkış
   eşiği 0.35 m ve basınç dalgalanması okumayı eşiğin %40-70'i kadar
   salıyor. Puanın 70'i (2 × 20 kare yüzeyi + 30 varış) bu karara bağlı.
   Stokes sürüklenmesi önemsiz (10 s'de 0.07-0.23 m) ve modellenmiyor.
   Ve "dalga sadece yüzeyde" **yanlış**: periyot uzadıkça derine
   işliyor -- bu yüzden sonlu derinlik formu kullanılıyor.

   **Ölçülen etki (tek tohum, tam 600 s görev):** dalgalı denizde
   puan **100 GP'den 80'e**, SP 36.47'den 29.91'e düşüyor; kaybedilen
   kalem "Kare 2 içinde yüzeye çıkış". Mekanizma karar 226'da
   ayrıntılı: araç kare 2'nin içinde en sığ **0.384 m**'ye çıkabiliyor,
   eşik 0.35 m, yani **3.4 cm**'le kayıp. Yüzey penceresinde gerçek
   derinlik 0.384 m, ölçülen 0.352 m, kestirilen 0.319 m -- eşik tam
   üçünün arasında. Görev durum makinesi yüzeye çıkışı kestirime göre
   tamamlanmış sayıyor, puan gerçeğe bakıyor. Yüzeye çıkış hedefini
   0.15'ten 0.05 m'ye indirmek **işe yaramıyor** (0.384 -> 0.367 m):
   kaldıraç hedef değil, karar kuralı.

   **Kalan eksik:** su hattı doğrultma momenti (madde 5). Eski uyarı
   "dalga eklenirken metasantrik etki de gerekir" diyordu; dalga
   eklendi, metasantrik etki eklenmedi. Yani dalganın **kuvveti**
   doğru, yüzeydeki **yalpa cevabı** yaklaşık: moment yalnızca
   `r_b × f` üzerinden geliyor, su hattı alanından gelen doğrultma
   yok (karar 32, 221). Dalga eğiminin doğrudan açısal zorlaması da
   modellenmiyor. Tam batmış fazlar bundan etkilenmiyor; etkilenen
   yüzeydeki salınım fazları.
7. **Kablo modeli durağandır** (karar 184-188). Zincir gerçek kuvvet
   dengesiyle çözülüyor ve analitik katenere ikinci mertebeden
   yakınsıyor, ama dinamik kablo (salınım, gerginlik dalgası) yok;
   teğetsel sürükleme ihmal edildi (~%2).
8. **Donanım-yazılım etkileşimi yok.** M13 köprü arayüzünü kapattı (ROS 2
   topic adları, ArduSub MAVLink eşlemesi, gerçek zamanlı kip) ama HIL
   yapmıyor: gerçek saat kayması, veri yolu doygunluğu, görev süresi
   aşımı, yazılım çökmesi/yeniden başlaması modellenmiyor.
9. **Sensör sapmaları IMU dışında kestirilmiyor** (karar 202, 203).
   Manyetometrenin hard-iron'ı, derinlik sensörünün kalibrasyon artığı
   ve kol kolu, DVL'nin gecikmesi: hepsi beyan ediliyor ama filtre
   onları **ölçüm kovaryansına** katıyor, duruma eklemiyor. Sapmayı
   beyaz gürültü gibi saymak kısa vadede iyimser (sapma ilintili,
   gürültü değil), uzun vadede karamsar (sapma kestirilebilirdi).
   Pratik sonuç: manyetometre kerterizi 0.015° yerine ~0.9°'ye
   indirgenmiş durumda. Doğru çözüm durumu büyütmek; derinlik kol kolu
   içinse yönelimi `H`'ye katmak, çünkü o terim ölçülebilir.
10. **Toplu türevin 115 katlık hızlanması yalnızca fiziği kapsar** (karar
   164). Kapalı döngü (sensör + kestirim + kontrol) vektörize edilmedi;
   görev kampanyaları tohum başına Python yükünü ödemeye devam ediyor ve
   onlar için doğru araç süreç düzeyinde paralellik.
11. **Puan kalemleri artık tahmin değil; saha ölçülerinin bir kısmı
    hâlâ öyle.** Şartname okundu (`docs/SARTNAME_BULGULAR.md`,
    kararlar 227-232): kalemler ve bonuslar Tablo 3/Tablo 4'ten birebir
    alındı, `unknown_scoring_values()` **boş** dönüyor. Kare boyu da
    bilindi (4 m x 4 m, Madde 7.2.1). Duran varsayımlar: `bottom_depth`
    (Madde 4.3.1: deniz derinliği duyurulmadı; 20 m yalnızca Madde
    4.1.1'in basınç dayanımı şartıdır), `start`, `arrival`, `bounds` ve
    kare merkez koordinatları. `FieldGeometry.unknown_values()` listeyi
    basmaya devam ediyor (karar 159).

    **Şartnamenin gerektirip modellenmeyenler:** yüzeye çıkış
    bütçesinin görev mantığına girmesi (ölçülüyor, cezası
    uygulanmıyor -- karar 230), varışın **ekrandan** (kestirimden)
    ölçülmesi (Madde 7.3.1), kablonun zorunlu olması (Madde 7.2.2;
    repo onu isteğe bağlı bozucu tutuyor), kare ziyaret sırasının
    seçimi, ceza puanları (Madde 7.3.2.3) ve Komuta Kontrol Yeterlilik
    Testi'nin yazılım gereksinimleri (Madde 7.1.4/7.2.3 -- bu reponun
    değil, projenin işi). Listenin tamamı
    `docs/SARTNAME_BULGULAR.md` §8'de.
12. **Örnek araç ileri seyirde yön kararsızdır** (karar 42, M8'de
    düzeltildi). Baskın mod pitch değil **yön** kararsızlığı: 0.8 m/s'te
    +1.692 1/s, özvektörü `r`, `yaw`, `v` ile baskın. Büyüme oranı
    `2.287·u − 0.137`, yani **kritik hız 0.060 m/s**. Fizik doğru,
    parametreler yetersiz; kontrolcü bunu kapatıyor (`yaw_kp = 4.0` bu
    ölçümden türetildi) ama **araç açık döngüde kararsız kalıyor**.
13. **`example_thruster.yaml` uydurma veridir** — gerçek bir ürünün
    verisi değil, yalnızca iki yönlü bir iticinin tipik biçimini taklit
    eder.
14. **Simülasyon en iyi hâlde kendi parametrelerine sadıktır.** Buradaki
    bütün doğrulama, *modelin kendi içinde tutarlı ve belgeye sadık
    olduğunu* gösterir — *gerçeği temsil ettiğini* göstermez. İkisini
    karıştırmak bu projenin yapabileceği en büyük hatadır.

---

#### 7. Nasıl çalıştırılır

Kurulum:

```powershell
python -m pip install -e ".[dev,mesh,plot]"
```

Parametre raporu (koşmadan):

```powershell
python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml --env configs/environments/harbor.yaml --check --seed 7
```

İticili koşu + CSV/meta veri:

```powershell
python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml --env configs/environments/pool.yaml --duration 30 --depth 5 --pwm "1700,1700,1700,1700,1500,1500,1500,1500" --voltage 16 --out runs/surge.csv
```

Örnek senaryo + grafik:

```powershell
python examples/example_scenario.py
```

Tam görev koşusu + puan dökümü (~88 s):

```powershell
python -c "from uwsim.mission.run import run_mission; print(run_mission().summary())"
```

Tek parametre değiştirerek görev koşusu:

```powershell
python -c "from uwsim.mission.run import run_mission; print(run_mission(seed=7, overrides={'d_lin[2]': 95.0}).summary())"
```

Doğrulama raporu (yavaş, ~15-25 dk):

```powershell
python -m uwsim.verify.report
```

Hızlı rapor:

```powershell
python -m uwsim.verify.report --quick
```

Testler:

```powershell
python -m pytest -q
```

Hızlı yineleme (uzun kabul koşuları hariç):

```powershell
python -m pytest -q -m "not slow"
```

Lint:

```powershell
python -m ruff check . ; python -m ruff format --check .
```

Batmış hacim tablosu üret:

```powershell
python tools/submerged_volume_table.py --stl hull.stl --out configs/vehicles/hull_table.csv --slices 201
```

---

#### 8. Çalışırken öğrenilen tuzaklar

Yeni oturumun tekrar düşmemesi için:

1. **`ruff format` çok satırlı çağrıları tek satıra indirir.** Bir dosyayı
   betikle düzenlerken `old_text`'i önce `grep` ile dosyadan oku; yoksa
   `replace` sessizce hiçbir şey yapmaz. Bu oturumda üç kez oldu ve bir
   kez *düzeltme uygulanmadan* test koşuldu.
2. **Her `replace` için `assert t.count(old) == 1` yaz.** Uygulanmamış bir
   düzeltme, uygulanmış gibi görünür.
3. **Tam test koşusu ~5 dk sürer** (slow dahil ~10 dk). Arka planda koştur.
4. **Testin varsayımı koddan daha sık yanlış çıkar.** Bu oturumda beş test
   varsayımım yanlıştı: tekil kütle matrisi, diferansiyel yaw eşleşmesi,
   "roll üretilemez" (aslında tam tahrikli), tekrarlanan kaynak adı
   (zaten engelliymiş), akıntıda zaman tersinirliği. Her seferinde kod
   haklıydı. Testi düzeltmeden önce kodun gerçekten yanlış olduğunu
   doğrula.
5. **Az örnekli Monte Carlo sıralaması okunamaz.** σ tahmininin kendi
   göreli hatası `1/√(2(n−1))`: 3 örnekte %50. Bu oturumda bu yüzden bir
   "bulgu" yanlışlıkla kaydedildi ve geri alındı.
6. **`importorskip` ile atlanan bir kabul testi, geçen bir teste benzer.**
   CI'nin `mesh` ekini kurmaması yüzünden T7b uzun süre sessizce
   atlanıyordu. CI artık bağımlılıkları ayrı bir adımda doğruluyor ve
   `pytest -rs` ile atlananları raporluyor.
7. **Windows'ta Türkçe çıktı için** `cli.py` stdout/stderr'i UTF-8'e
   ayarlar.
8. **Testlerde `tmp_path / "altdizin"` kullanacaksan önce `mkdir`.**
9. **NumPy skalerinin `repr`'i geçerli YAML değildir** (`np.float64(...)`);
   YAML'a yazarken `float()` ya da `{:.17g}`.

---

#### 9. Sırada ne var

`SIM_SPEC.md` (Aşama 0-2) ve `SIM_SPEC_2.md` (Aşama 2, M6-M13)
kapsamlarının **ikisi de bitti**. Donanım gerektirmeyen her şey yapıldı;
kalan her iş ya donanım ya da gerçek veri istiyor.

##### Taşların durumu

| Taş | Kapsam | Kabul | Durum |
|---|---|---|---|
| M6a | Ayrık zaman omurgası, `MeasurementBus`, ZOH, RNG disiplini | T13, T14, T16 | tamam |
| M6b | Sensörler: IMU, derinlik, altimetre, DVL, GPS, manyetometre, AHRS | T15, T17, T18 | tamam |
| M7 | Ölü bant/doyma/kuantizasyon, batarya, kısıtlı ters dağıtım | T19-T22 | tamam |
| M8 | Kontrol: Oto İrtifa, Oto Kerteriz, derinlik, hız, roll/pitch; `verify/linearize.py` | T23-T28 | tamam |
| M9 | ESKF + NEES/NIS + ölü hesap sürüklenmesi | T29-T31 | tamam |
| M9b | Kontrolü kestirime bağla | T32 | tamam |
| M10 | Güdüm + görev durum makinesi + saha + tespit vekili | T33-T35 | tamam |
| M11 | Puanlama + Monte Carlo kampanyası + puan üzerinde duyarlılık | T36-T38 | tamam |
| M12 | Kablo, akıntı profili, eğimli zemin, dalga | T39-T41, T44-T46 | tamam |
| M13 | Toplu türev, paralel koşu, gerçek zamanlı kip + köprü arayüzü | T42, T43 | tamam |

**M12'nin dalga parçası da tamamlandı** (T44-T46, kararlar 217-225):
kapsam "yalnızca yüzeye yakın" sınırından çıkarıldı, çünkü ölçüm o
sınırın yanlış olduğunu gösterdi (6 s periyotta 5 m derinlikte
yörüngesel hız seyir hızının %25.7'si). Metasantrik etki **hâlâ yok**,
bu yüzden yüzeydeki salınım fazlarının yalpa cevabı yaklaşıktır
(§6 madde 6, karar 32, 221).

##### Sırada: donanım ve gerçek veri

Bundan sonraki her adım ölçüm istiyor:

1. **Datasheet gürültüleri ve sapmaları.** Sensör modellerinin
   **biçimi** doğru, sayıları yer tutucu. Gerçek IMU/DVL/basınç
   datasheet'leri girildiğinde kestirim sonuçları niceliksel olarak
   güvenilir hale gelir. Şu an niteliksel olarak doğru, niceliksel
   olarak değil. Sapma beyanlarının ne kadar kritik olduğu ölçüldü:
   `example_suite.yaml`'ın beyan ettiği 390 nT hard-iron, filtreye
   doğru bildirilmeden görevi tamamen kaybettiriyordu (karar 202).
2. **İtki eğrisi ölçümü.** Mevcut eğri örnek; gerçek pervane-motor
   kombinasyonunun havuzda ölçülmesi gerekiyor. İlerleme hızı etkisi
   (advance ratio) de modellenmedi (karar 38), bu yüzden ileri seyir
   hızı **iyimser**.
3. **Hidrodinamik katsayılar.** Köşegen ve "örnek". M5 ek kütlenin yatay
   yolda birinci sırada olduğunu ölçtü (SIM_SPEC 8.3 onu 5. sıraya
   koyuyor) ve mekanizma kesinleştirilmedi. BEM/CFD ya da havuz testi.
4. **Saha ölçüleri.** `configs/fields/teknofest_2027.yaml`'daki her
   `TBD — şartname` işareti şartname açıklandığında güncellenecek;
   `FieldGeometry.unknown_values()` listeyi basıyor.
5. **Puan kalem dağılımı.** Toplam şartnameden (100 GP, maç başına 220),
   kalem dağılımı görev tarifinden **çıkarım** ve `TBD` işaretli
   (karar 176).
6. **HIL.** M13 köprü arayüzünü kapattı (ROS 2 topic adları, ArduSub
   MAVLink eşlemesi, gerçek zamanlı kip) ama donanım-yazılım etkileşimi
   hâlâ modellenmiyor: gerçek saat kayması, veri yolu doygunluğu,
   yazılım çökmesi/yeniden başlaması.
7. **Kamera ve algılama.** Tespit vekili bir **zamanlama** modelidir,
   algılama modeli değildir. 30 puanlık nesne tespiti simülasyonda
   temsil edilmiyor ve edilemez (karar 149-152).

##### Donanımsız yapılabilecek, yapılmamış işler

Bunlar şartname kapsamında değildi ama donanım da gerektirmiyor:

* **Sensör sapmalarını duruma ekle** (karar 202, 203). Şu an
  manyetometre hard-iron'ı, derinlik kalibrasyon artığı ve derinlik kol
  kolu ölçüm kovaryansına katılıyor; kestirilmiyor. Pratik maliyeti
  ölçüldü: manyetometre kerterizi 0.015° yerine ~0.9°. Filtre 15'ten
  18-21 duruma büyür. Derinlik kol kolu için doğru çözüm farklı:
  yönelimi `H`'ye katmak, çünkü o terim ölçülebilir, rastgele değil.
* **Su hattı doğrultma momenti** (karar 32, 221). Dalga modellendi ama
  batmış hacim tablosu fi = teta = 0'da üretiliyor; yüzeyde yalpa
  cevabı eksik. Dalga kuvveti artık var olduğu için bu eksik **daha**
  görünür hâle geldi: itilen ama yalpa cevabı yaklaşık olan bir araç.
  Çözüm tablonun açıya göre de üretilmesi (fi, teta ekseni eklemek) ya
  da su hattı alanından doğrultma katsayısı türetmek.
* **Yüzeye çıkış kararına dalga payı** (karar 226). Ölçüldü: dalgalı
  denizde görev 20 puan kaybediyor ve neden tam olarak budur -- karar
  kestirime, puan gerçeğe bakıyor, dalga ikisini 6.5 cm ayırıyor.
  Çözüm görev mantığında: eşiğin altında bir dalga periyodu kalmayı
  şart koşmak ya da karara ~0.2 m pay eklemek. Dalga modelinin parçası
  değil, bu yüzden yapılmadı.
* **Dalganın toplu (batch) karşılığı** (karar 219). Toplu yol dalgayı
  tanımıyor ve görünür biçimde duruyor; vektörleştirilmesi M13'ün
  kalıbına oturur.
* **Kapalı döngüyü vektörize et** (karar 164): toplu türev fiziği 115
  kat hızlandırdı ama sensör + kestirim + kontrol vektörize değil, bu
  yüzden görev kampanyaları tohum başına Python yükünü ödüyor.
* **Parquet çıktısı** (karar 23): kampanya çıktıları büyüyünce.

#### 10. Bu oturumda bulunup düzeltilen gerçek kusurlar

Yeni oturum bunların tekrar etmediğini varsayabilir; hepsi teste bağlandı.

**M0/M1 denetiminde:**

1. `range` + bileşen başına birim listesi sessizce `unit[0]`'ı kullanıyordu.
2. Atalet tensörü üçgen eşitsizliği (`I₁+I₂ ≥ I₃`) kontrol edilmiyordu.
3. ρ uyumsuzluğu sessizdi: havuzda kurulan araç denizde bayat `d_quad` ile
   koşabiliyordu.
4. `State.rotation` önbelleği `q` yeniden atanınca bayatlıyordu.
5. Coriolis simetri toleransı mutlaktı, ölçeğe göreli yapıldı.

**M5'te (doğrulama araçlarının kendisinde):**

6. `quaternion_angle` `2·arccos(|a·b|)` kullanıyordu; küçük açılarda
   ~2e-8'in altını ölçemiyor, sonra tam sıfıra düşüyordu — yakınsama
   mertebesini 4 yerine 2 gösteriyordu. `2·atan2(‖vec‖,|w|)` ile düzeltildi.
7. Yakınsama çalışması `duration/dt` tam sayı değilken **farklı anlara ait
   durumları** karşılaştırıyordu; mertebe sessizce ~2 çıkıyor, hata 1e5 kat
   büyük görünüyordu. Artık reddediliyor, `run()` de uyarıyor.
8. Güç dengesinde sayısal türev artığı ile tam artık karıştırılıyordu
   (2e-2 vs gerçek 5.7e-15).

**M4'te:**

9. `command`/`voltage` verilip `thrusters` unutulursa komut **sessizce yok
   sayılıyordu** — fark edilmesi en zor hata türü. Artık hata veriyor.
10. Hata mesajında `g/m^3` birimi yanlıştı (`kg/m^3`).

**Altyapıda:**

11. **CI `mesh` ekini kurmuyordu**, bu yüzden T7b'nin mesh testleri
    `importorskip` ile atlanıyor ve **M3'ün kabul kriteri CI'da hiç
    sınanmıyordu.** Artık `.[dev,mesh,plot]` kuruluyor, ayrı bir adım
    bağımlılıkları doğruluyor, `pytest -rs` atlananları raporluyor.
12. `pytest` `--strict-markers` ile koşuyor (yazım hatası bir testi
    görünmez kılmasın).
13. M4 varsayılan kuvvet kaynaklarını değiştirince bayatlayan M1 meta veri
    testi, artık `default_sources()`'a bağlı.

**Analiz hatası (geri alındı):**

14. "Duyarlılık sıralaması zaman ufkuna bağlı" bulgusu 3-4 örneklik
    gürültüydü; 8 örnekle her iki ufukta da ağırlık/kaldırma birinci.
    Karar 53'te geri alındı.

---

##### Aşama 2'de (M6-M13) bulunan gerçek kusurlar

**Kendi kodunda:**

* **Manyetometre birim tuzağı.** `field_ned()` **nanotesla** döndürüyor
  (|m| = 47000) ama gürültü yoğunluğu tesla gibi yapılandırılmıştı; σ/|m|
  ≈ 1e-11 oldu ve güncelleme **sert kısıt** gibi davranıp kovaryansı tekil
  yaptı. NEES 6.4e8'e sıçradı. **ESKF doğruydu, NEES işini yaptı.** Çözüm
  yapılandırma düzeltmesi **değil**, kod düzeyinde bir muhafaza:
  `update_magnetometer` artık σ/|m| < 1e-5 ise reddediyor (karar 128).
* **Varış puanı t = 0'da veriliyordu.** Sahanın varış noktası kalkış
  noktasıyla aynı (0, 0) olduğu için 150 saniyelik bir koşu Kare 2'ye hiç
  gitmeden 30 puanlık varış kalemini alıyordu. Ölçüt yörüngeden okunacak
  şekilde yeniden yazıldı: araç varış yarıçapından **çıkmış** olmalı
  (karar 175).
* **Beyan edilen sapmalar filtrenin ölçüm kovaryansına girmiyordu.**
  Üretim görev yolu yazılınca ortaya çıktı: dosya 390 nT hard-iron,
  50 Pa derinlik artığı ve 0.1 m derinlik kol kolu beyan ederken
  filtreye "manyetometre 6.7 nT'ye kadar iyi" deniyordu. NIS kapısı
  DVL güncellemelerinin **%85'ini** reddediyor, reddetme sürüklenmeyi
  büyütüyor, filtre kilitleniyor ve görev 178. saniyede iptale gidiyordu
  (karar 202). **Hiçbir kabul testinde görünmüyordu**, çünkü hiçbiri
  konfigürasyon dosyalarından koşmuyordu.
* **Kapıda reddedilen güncelleme sayısı raporlanmıyordu** (karar 201):
  her DVL güncellemesini reddeden bir filtre, kanallarda DVL'si hiç
  olmayan bir filtreyle birebir aynı görünüyordu. Kusur yalnızca elle
  enstrümantasyonla bulundu; sayaç o yüzden eklendi.
* **DVL kol kolu filtreye bağlanmamıştı** (karar 200): 0.15 m, 0.8 rad/s
  dönüşte 0.12 m/s eder ve ölçüm σ'sı 0.0098 m/s olduğu için 12σ'dır.
* **`MissionSetup.field` alanı `dataclasses.field` adını gölgeliyordu**
  ve sınıf kurulurken `TypeError` veriyordu.
* **Dubins LSL/RSR formülleri ters işaretliydi.** "Yol ≥ düz çizgi"
  denetimi yanlış formüllerle de geçiyordu; kusuru **yalnızca uç nokta
  denetimi** yakaladı (karar 144).
* **Eğimli zeminde koni mesafesi taramalıydı** ve kapalı formdan 1.7e-4
  bağıl farkla ayrılıyordu; o fark "eğim sıfırlanınca düz zemine birebir
  indirgenir" iddiasını bozuyordu. Kapalı formla değiştirildi (karar 190).
* **Lognormal σ formülü medyan-göreli yayılımı veriyordu.** Beyan edilen
  σ = 50 iken ölçülen 55.98 çıkıyordu: beyan edilen belirsizlik %12 fazla
  uygulanıyordu (karar 197).
* **Batarya-itki cebirsel döngüsü** açıkça çözülünce salınıyordu; batarya
  otonomiden alınıp `BatteryPlant` olarak fizik tarafına taşındı.
* **Pitch'te ±9.4° limit çevrimi:** türev filtresinin faz gecikmesi.
  Çözüm türev filtresini iyileştirmek değil, **ölçülen jiroskop hızını**
  kullanmak oldu.

**Kendi testlerinde (kod doğruydu):**

* Döndürülmüş karenin köşesinin 45° yönünde olduğunu varsaydım; 45°
  döndürülmüş karede köşe **NED eksenleri üzerindedir**.
* `std_relative_error(2)` 1.0 değil 1/√2; n = 8 ±%37.8 değil **±%26.7**.
* Histerezis "çıtırtıyı sıfırlar" diye yazdım; histerezis geçişi 2.5σ'ya
  itiyor (%0.6 olasılık), sıfırlamıyor.

**Süreç kusuru:** bir düzenleme betiği üçüncü doğrulamasında (ruff'ın
satırları birleştirmesi yüzünden) başarısız oldu, **hiçbir şey yazılmadı**
ve bayat bir koşu izlendi. Artık her betik doğrulaması hangi metni kaç kez
bulduğunu basıyor.

---

#### 11. Nereye bakmalı

| soru | dosya |
|---|---|
| Neden böyle yapılmış? | `docs/DECISIONS.md` (66 karar, M0'dan M5'e) |
| Ne kadar doğru? | `docs/VALIDATION.md` (üretilir) |
| Ne yapılmalı? | `SIM_SPEC.md` (bağlayıcı şartname) |
| Yarışma kuralı ne? | şartname PDF'i, özellikle 4.x, 7.2, 7.3, 8.2 |
| Fizik nerede? | `uwsim/physics/`, `uwsim/core/simulator.py` |
| Doğrulama nerede? | `uwsim/verify/`, `tests/test_m2m3_crosscheck.py`, `tests/test_invariance.py` |

---

## Bölüm B — Doğrulama sonuçları (ölçülmüş)

> Kaynak: `docs/VALIDATION.md`

### Doğrulama raporu (VALIDATION)

> Bu dosya `python -m uwsim.verify.report` ile **üretilir**; elle
> düzenlenmemelidir. Her sayı o koşuda gerçekten ölçülmüştür.

> **UYARI — ölçülmüş SP sayıları geçersiz.** Şartname okunduktan sonra
> süre puanının tanımı değişti: `SP` artık yalnızca Tablo 3'ün
> **tamamını** bitiren koşulara veriliyor (Madde 7.3.2, sayfa 34;
> karar 228). Bu belgede ve `docs/HANDOVER.md`'de geçen bütün SP
> sayıları (36.47, 33.67, 29.91 dahil) düzeltmeden **önceki** tanıma
> aittir ve kısmi başarıda şişkindir. Kampanya ve Monte Carlo SP
> dağılımları **yeniden koşulmalıdır**; bu belge yeniden üretilince
> sayılar yeni tanımla gelir. GP sayıları etkilenmedi.

- `uwsim` sürümü: 0.1.0
- kaynak etiketi: `sim` (yarışma yazılımına asla girmez)
- Python: 3.12.10, NumPy: 2.5.1

#### 0. Bu rapor neyi garanti eder, neyi etmez

**Eder:** hareket denkleminin iki bağımsız uygulamasının örtüştüğünü,
zaman integrasyonunun beklenen mertebede yakınsadığını, korunum
yasalarının sağlandığını ve kapalı formu bilinen yedi problemin
doğru çözüldüğünü.

**Etmez:** parametrelerin gerçek araca uyduğunu. Bir simülasyon en iyi
hâlde kendi parametrelerine sadıktır; `configs/` altındaki değerler
SIM_SPEC 8.1'deki kaynaklardan (CAD, üretici verisi, literatür)
gelmelidir ve ancak havuz/deniz ölçümüyle doğrulanır. Donanım
gerektiren o adım bu raporun kapsamı dışındadır.

Bilinen model sınırları `docs/DECISIONS.md` 31, 32, 38 ve 42'de
listelenmiştir (üniform akıntı, su hattı doğrultması yok, itki
ilerleme hızından bağımsız, örnek aracın pitch kararsızlığı).

#### 1. Analitik kıyaslar (kapalı form)

Her kıyas, simülatörden bağımsız olarak elle türetilmiş bir kapalı forma
karşı ölçülür. `torque_free_precession` özellikle değerlidir: presesyon
hızı yalnızca Coriolis-merkezkaç teriminden doğar, dolayısıyla C
matrisindeki bir hata enerji ve açısal momentum korunsa bile buradan
yakalanır.

| kıyas | nicelik | ölçülen | beklenen | bağıl hata | tolerans | sonuç |
|---|---|---|---|---|---|---|
| `terminal_velocity` | son dikey hız w (m/s) | -0.297422 | -0.297422 | 6.10e-14 | 1e-04 | geçti |
| `linear_drag_relaxation` | zaman sabiti T (s) | 4.75 | 4.75 | 9.35e-16 | 1e-06 | geçti |
| `quadratic_drag_decay` | w(8 s) (m/s) | 0.0544933 | 0.0544933 | 6.06e-14 | 1e-06 | geçti |
| `roll_pendulum_period` | yalpa periyodu (s) | 1.82361 | 1.8233 | 1.71e-04 | 2e-03 | geçti |
| `constant_body_rate` | toplam dönme açısı (rad) | 0.591086 | 0.591086 | 2.25e-15 | 1e-09 | geçti |
| `torque_free_precession` | presesyon periyodu (s) | 4.56959 | 4.56959 | 3.03e-14 | 1e-05 | geçti |
| `current_drift` | yer hızı, kuzey bileşeni (m/s) | 0.35 | 0.35 | 6.48e-08 | 1e-03 | geçti |

Tümü geçti.

#### 2. Bağımsız integratörle çapraz doğrulama

Simülatörün sabit adımlı RK4'ü (dt = 1 ms) ile `scipy.integrate.solve_ivp`
DOP853 (8. mertebe, uyarlanabilir adım, rtol = 1e-11) aynı türev
fonksiyonu üzerinde karşılaştırılır. Bu, **zaman integrasyonunu**
doğrular; türev fonksiyonunun kendisini doğrulamaz (ikisi de onu
çağırır). Fiziğin bağımsız denetimi için bkz. analitik kıyaslar ve
`tests/test_m2m3_crosscheck.py`.

| senaryo | süre (s) | maks. konum hatası (m) | maks. hız hatası | maks. açı hatası (rad) | maks. itki hatası (N) |
|---|---|---|---|---|---|
| `6dof_havuz` | 2 | 1.98e-12 | 1.14e-10 | 2.91e-11 | 0.00e+00 |
| `6dof_akinti` | 2 | 2.69e-12 | 1.43e-10 | 2.73e-11 | 0.00e+00 |
| `dikey_1dof` | 4 | 2.73e-11 | 1.54e-11 | 0.00e+00 | 0.00e+00 |
| `iticili` | 2 | 1.47e-11 | 7.91e-11 | 1.79e-11 | 9.24e-10 |

#### 3. Yakınsama mertebesi

Sabit adımlı RK4'ün global hatası `O(dt⁴)` olmalıdır: adım yarıya
indiğinde hata 16 kat küçülür. Referans, bağımsız integratörden gelir.

| dt (s) | son durum hatası | gözlenen mertebe |
|---|---|---|
| 2.0e-02 | 4.391e-07 | — |
| 1.0e-02 | 4.814e-08 | 3.19 |
| 5.0e-03 | 3.100e-09 | 3.96 |
| 2.5e-03 | 8.658e-11 | 5.16 |

Gözlenen mertebe (ortanca): **3.96**.

En büyük adımda mertebe 4'ün altında görünür (yüksek mertebeli terimler
hâlâ etkili), en küçük adımda üstünde görünür (hata referansın kendi
gürültü tabanına yaklaşır); bu yüzden ortanca bildirilir.

#### 4. Enerji ve güç dengesi

Üç bağımsız özdeşlik 60 s'lik koşularda sınanır:

1. **Güç dengesi:** `νᵀ·M·ν̇ = νᵀ·τ_toplam`. Makine hassasiyetinde
   sıfır olmalı; `M·ν̇ = τ` lineer çözümünü denetler.
2. **Mekanik enerji korunumu:** yalnızca hidrostatik ve Coriolis
   etkiyorsa `KE + U_hs` sabit kalmalı. Bu, hidrostatik kuvvet **ve**
   moment kollarını (r_g, r_b) birlikte denetler.
3. **Coriolis iş yapmaz:** C skew-simetrik olduğundan `νᵀ·C(ν)·ν ≡ 0`.

| kurulum | güç dengesi artığı (göreli) | mekanik enerji sapması | maks. |P_coriolis_rb| (W) |
|---|---|---|---|
| yalnızca hidrostatik + Coriolis | 5.68e-15 | 1.50e-10 | 4.26e-14 |
| tüm kuvvetler (sönüm dahil) | 1.46e-16 | 1.60e+00 | 8.88e-16 |

Sönümün gücü her an negatif olmalı; ölçülen en büyük değer **-2.126e-01 W**.

İkinci satırdaki enerji sapmasının büyük olması **beklenen**: sönüm
açıkken mekanik enerji korunmaz, azalır. O satırda anlamlı olan güç
dengesi artığı ile Coriolis gücüdür; korunum yalnızca birinci satır
için bir kriterdir.

#### 5. Duyarlılık analizi (SIM_SPEC 8.3)

SIM_SPEC 8.3 bir etki sırası iddia eder ve bunun duyarlılık analiziyle
teyit edilmesini ister. Yöntem: tek seferde bir grup Monte Carlo — her
grup **kendi konfigürasyondaki belirsizliğiyle** örneklenirken diğerleri
nominal tutulur. Perturbasyonlar YAML'daki `sigma`/`sigma_pct`/`range`
değerlerinden gelir, çünkü 8.3'ün sorusu 'hangi parametre fizikte en
etkili' değil **'hangisinin belirsizliği sonucu en çok bozar'**.

Senaryo: dönme sönümü artırılmış örnek araç, limanda, sabit ileri
komut, 24 örnek/grup. Metrikler şartname görevinden türetilir.
σ tahmininin kendi göreli hatası bu örnek sayısında **15%**; bundan daha yakın iki grubun
sırası istatistiksel olarak anlamlı değildir.

| grup | 8.3 sırası | σ/nominal — yol | σ/nominal — derinlik_sapmasi | σ/nominal — hiz |
|---|---|---|---|---|
| `ek_kutle` | 5 | 17.10% | 98.59% | 18.03% |
| `kuadratik_sonum` | 3 | 10.11% | 58.34% | 14.60% |
| `akinti` | 4 | 5.66% | 0.59% | 10.61% |
| `itici_egrisi` | 2 | 4.13% | 7.50% | 4.36% |
| `agirlik_kaldirma` | 1 | 2.59% | 116.94% | 4.02% |
| `lineer_sonum` | 6 | 1.67% | 30.08% | 3.40% |
| `atalet` | — | 0.26% | 0.94% | 0.68% |

- SIM_SPEC 8.3 sırası: `agirlik_kaldirma` > `itici_egrisi` > `kuadratik_sonum` > `akinti` > `ek_kutle` > `lineer_sonum`

Metrik bazında ölçülen sıra ve Spearman sıra korelasyonu:

- **yol** (ρ = -0.086): `ek_kutle` > `kuadratik_sonum` > `akinti` > `itici_egrisi` > `agirlik_kaldirma` > `lineer_sonum`
- **derinlik_sapmasi** (ρ = +0.257): `agirlik_kaldirma` > `ek_kutle` > `kuadratik_sonum` > `lineer_sonum` > `itici_egrisi` > `akinti`
- **hiz** (ρ = -0.086): `ek_kutle` > `kuadratik_sonum` > `akinti` > `itici_egrisi` > `agirlik_kaldirma` > `lineer_sonum`

##### Sonuç

**8.3'ün sırası tek bir evrensel sıralama değildir; hangi görev
çıktısına baktığınıza bağlıdır.** Ölçülen birinci sıra metrik başına
şöyledir:

- **yol**: `ek_kutle` (σ/nominal 17.1%)
- **derinlik_sapmasi**: `agirlik_kaldirma` (σ/nominal 116.9%)
- **hiz**: `ek_kutle` (σ/nominal 18.0%)

En yüksek uyum `derinlik_sapmasi` metriğinde (ρ = +0.257).

**8.3'ün en önemli iddiası doğrulanır:** `agirlik_kaldirma` derinlik
sapmasında birincidir (σ/nominal 116.9%).
Nedeni, net kaldırma kuvvetinin iki büyük sayının küçük farkı
olmasıdır (W ≈ 225.6 N, B ≈ 227.6 N, fark ≈ −2 N): hacim yalnızca
%3 belirsiz olsa bile bu B'de ±6.8 N demektir, yani net kaldırma
kuvvetinin **işareti dahi** belirsizdir.

**8.3'ten en çok sapan grup `agirlik_kaldirma`:** şartname onu 1. sıraya koyarken `yol` metriğinde ölçüm 5. sırada buluyor (σ/nominal 2.6%).

Ağırlık/kaldırma belirsizliği neredeyse tamamen **dikey** kuvvet dengesine etki eder; yatay ilerlemeyi doğrudan değiştirmez. 8.3'ün onu birinci sıraya koyması derinlik davranışı için doğrudur, yatay metrikler için değil.

**Pratik sonuç — ölçüm önceliği.** Hacim ve ağırlık merkezi en küçük
belirsizlikle bilinmelidir (suda asılı tartım, SIM_SPEC 8.1), çünkü
derinlik tutma (şartnamenin zorunlu Oto İrtifa sistemi ve kare içinde
yüzeye çıkma puanları) buna bağlıdır. Yatay ilerleme tahmini için
`ek_kutle` ve `kuadratik_sonum` ölçülmelidir
(ek kütle için havuzda ivmelenme testi, sönüm için süzülme testi).

**Dağılım seçimi hakkında bir not.** `sigma_pct: 50` taşıyan sönüm
parametrelerinde normal dağılımdan çekilen örneklerin bir kısmı
negatife düşüyor ve pozitiflik tabanına kırpılıyor (koşu günlüğünde
görünür). Normal dağılım %50 göreli σ'da kütlesinin ~%2.3'ünü sıfırın
altına koyar; pozitif tanımlı fiziksel büyüklükler için lognormal daha
doğru olurdu. Kırpma sonucu az miktarda yanlı yapar; ileride
düzeltilmeli.

#### 6. Dalga alanı (M12) -- çift doğrulama

Airy doğrusal dalga, sonlu su derinliği (d = 20 m). Yörüngesel hız
genliği üç derinlikte (z = 0.15 / 4 / 5 m) ve derinlik okumasının
salınımı (z = 0.15 m):

| dalga | dalga boyu (m) | model (m/s) | elle (m/s) | derinlik salınımı (m) |
|---|---|---|---|---|
| H=0.3 m, T=3.0 s | 14.1 | 0.294 / 0.053 / 0.034 | 0.294 / 0.053 / 0.034 | ±0.140 |
| H=0.5 m, T=4.0 s | 25.0 | 0.378 / 0.144 / 0.112 | 0.378 / 0.144 / 0.112 | ±0.241 |
| H=0.5 m, T=6.0 s | 55.0 | 0.263 / 0.172 / 0.154 | 0.263 / 0.172 / 0.154 | ±0.246 |

En büyük sapma **0.0005 m/s** (elle hesap iki ondalığa yuvarlanmıştı,
yani sapmanın tamamı yuvarlamayla açıklanıyor).

Dağılım bağıntısının (`w² = g·k·tanh(k·d)`) artığı:

| T (s) | d (m) | k (1/m) | k·d | bağıl artık |
|---|---|---|---|---|
| 1 | 2 | 4.024304 | 8.05 | 0.0e+00 |
| 1 | 20 | 4.024304 | 80.49 | 0.0e+00 |
| 2 | 2 | 1.038211 | 2.08 | 0.0e+00 |
| 2 | 20 | 1.006076 | 20.12 | 1.8e-16 |
| 4 | 2 | 0.387236 | 0.77 | 1.8e-16 |
| 4 | 20 | 0.251540 | 5.03 | 0.0e+00 |
| 8 | 2 | 0.181116 | 0.36 | 1.8e-16 |
| 8 | 20 | 0.070762 | 1.42 | 0.0e+00 |
| 16 | 2 | 0.089124 | 0.18 | 3.6e-16 |
| 16 | 20 | 0.029592 | 0.59 | 0.0e+00 |

Yüzeye çıkış eşiği **0.35 m**: yukarıdaki salınımlar eşiğin
%40-70'i kadar. Puanın 70'i (2 × 20 kare yüzeyi + 30 varış) bu
karara bağlı olduğu için dalga modeli bir süs değil (karar 222).

JONSWAP ayrıklaştırması (Hs = 0.5 m, Tp = 4 s) bileşen sayısından
bağımsız olarak Hs'yi korur -- genlikler bu amaçla ölçekleniyor
(karar 218):

| bileşen | Hs (m) | bağıl hata |
|---|---|---|
| 4 | 0.500000 | 0.0e+00 |
| 8 | 0.500000 | 0.0e+00 |
| 16 | 0.500000 | 1.1e-16 |
| 24 | 0.500000 | 0.0e+00 |
| 48 | 0.500000 | 1.1e-16 |

#### 7. Varsayımlar (ölçüm olmayan her değer)

Aşağıdaki değerler **ölçüm değil varsayımdır** ve şartname
açıklandığında güncellenecektir. Liste kodun kendi `unknown_*`
işlevlerinden üretiliyor, elle tutulmuyor.

##### Saha geometrisi

`arrival`, `bottom_depth`, `bounds`, `start`

##### Puan kalemleri

| kalem | puan | tür | kaynak |
|---|---|---|---|
| Kare 1 içinde yüzeye çıkış | 20 | GP | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| Kare 2 içinde yüzeye çıkış | 20 | GP | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| objenin kamera ile tespiti ve komuta kontrol yazılımında gösterimi | 15 | GP | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| obje konumunun haritada doğru karede işaretlenmesi | 15 | GP | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| varış noktasına dönüş ve yüzeye çıkış | 30 | GP | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| Kusursuz Seyir Bonusu: Kare 1, Kare 2 ve varış dışında hiç yüzeye çıkmadan Tablo 3'ün tamamı (yalnızca araca takılı GPS ile) | 10 | BONUS | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| Tespit Kaydı Bonusu: tespit zamanı ve objenin tahmini koordinatı ekranda yazılı | 5 | BONUS | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |
| Kare Giriş Bildirimi Bonusu: her iki kareye girişte ekranda kare adı ve giriş zamanı | 5 | BONUS | Şartname Tablo 3/Tablo 4, Madde 7.3.2 |

Kalemler ve bonuslar Tablo 3 ve Tablo 4'ten **birebir** alındı; 0 kalem `TBD` işaretli (karar 227). Artakalan varsayım puanlamada değil, **saha geometrisinde**.


#### 8. Yeniden üretme

```powershell
python -m uwsim.verify.report
```

Testlerin tamamı (T1-T12 ve M5 denetimleri dahil):

```powershell
python -m pytest -q
```

Determinizm gereği (SIM_SPEC 2.3) aynı tohum ve aynı konfigürasyon
bit düzeyinde aynı çıktıyı verir; bu `tests/test_t12_determinism.py`
ile ayrı süreçte de sınanır.

---

## Bölüm B2 — Donanım hazırlık planı

> Kaynak: `docs/DONANIM_HAZIRLIK.md`

### Donanım hazırlık planı — tezgahtan havuza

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

#### A. Tezgahta — suya girmeden

##### A1. IMU statik Allan varyansı  ★ en yüksek değer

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

##### A2. Manyetometre kalibrasyonu ve itici kuplaj ölçümü  ★ en yüksek değer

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

##### A3. Derinlik sensörü kalibrasyonu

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

##### A4. İtici itki eğrisi (bollard pull)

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

##### A5. Batarya deşarj eğrisi

**Nasıl:** tam şarjlı paket sabit bir yükle boşaltılırken gerilim ve
akım kaydedilir → `V_oc(SOC)`. İç direnç için yük basamağı: akım
aniden değiştirildiğinde gerilim sıçraması `R = ΔV/ΔI`.

**Neden önemli:** batarya gerilimi çökünce itki tavanı düşer ve
dağıtıcı doyar. Bu zincir modelde var (M7) ama sayıları yok.

**Değiştirir:** araç dosyasındaki `battery` bloğu.

##### A6. Kütle, ağırlık merkezi, atalet

**Nasıl:** kütle teraziyle. Ağırlık merkezi iki eksende dengeleme ile.
Atalet momentleri bifilar (iki telli) sarkaç: aracı iki paralel telden
asıp küçük açıyla salındırarak periyottan `I` çıkarılır; her eksen için
asma yönü değiştirilir.

**Dikkat:** atalet tensörü üçgen eşitsizliğini (`I₁+I₂ ≥ I₃`) sağlamak
zorunda; yükleyici bunu zaten denetliyor (M0 denetiminde bulunan
kusurlardan biri buydu).

**Değiştirir:** `mass`, `cog`, `inertia_about`.

##### A7. Hacim ve net kaldırma  ★ en yüksek değer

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

##### A8. HIL: gerçek bilgisayar, simüle sensörler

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

#### B. Havuzda

##### B1. Trim ve serbest dalma

Ağırlık/yüzdürücü dengesi; A7'nin ölçümünü doğrular. Araç bırakıldığında
yükseliyor mu, çöküyor mu, hangi hızla — son hız doğrudan net kaldırma
ve dikey sönümü verir.

##### B2. İvmelenme testi → ek kütle  ★

M5 ek kütlenin yatay yolda **birinci** sırada olduğunu ölçtü (şartname
8.3 onu 5. sıraya koyuyor) ve mekanizma kesinleştirilmedi. İtki
basamağı uygulanıp ilk ivme ölçülür: `a = (F − D)/(m + m_a)`. İlk
anlarda sönüm küçük olduğu için ek kütle doğrudan okunur.

**Değiştirir:** `added_mass_diag`.

##### B3. Yavaşlama testi → kuadratik sönüm

Sabit hızdan itki kesilir, hız-zaman eğrisine
`v(t) = v₀/(1 + v₀·k·t)` uydurulur.

**Değiştirir:** `d_quad`.

##### B4. Dönme testi → yön kararsızlığının doğrulanması  ★ ilginç olan

Simülasyon **test edilebilir bir öngörü** veriyor: örnek araç açık
döngüde yön kararsız ve **kritik hız 0.060 m/s** (büyüme oranı
`2.287·u − 0.137`, baskın özvektör `r`, `yaw`, `v`). Bu, havuzda
doğrudan sınanabilir: kontrolcü kapatılıp araç düz bir itkiyle
bırakıldığında 0.06 m/s üstünde kendiliğinden sapmaya başlaması
gerekiyor. Sapma büyüme oranı ölçülürse modelin dönme sönümü
doğrulanmış olur.

Öngörü yanlış çıkarsa bu bir **kusur değil bulgu**: dönme sönümü
katsayıları yanlış demektir ve hangi yönde yanlış olduğunu da söyler.

##### B5. Kontrol basamak yanıtları

Oto İrtifa ve Oto Kerteriz için basamak yanıtları ölçülüp simülasyonla
karşılaştırılır. Simülasyonun verdiği sayılar: derinlik kalıcı hata
1.1 mm, aşım 2.53 cm, kerteriz kalıcı hata 0.04°, irtifa kalıcı hata
1.1 mm. Gerçek araçta bunların **daha kötü** çıkması beklenir; ne kadar
kötü çıktığı modelin eksiğini ölçer.

---

#### C. İzmir'e ve denize özel üç ayar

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

#### Öncelik sırası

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

---

## Bölüm C — Tasarım kararları

> Kaynak: `docs/DECISIONS.md`

### Tasarım kararları

SIM_SPEC Bölüm 0.7 gereği: belgede açık bırakılan her tasarım kararı burada
tek satırla kayıt altına alınır. En yeni kayıt en altta.

#### M0 — iskelet ve parametre sistemi

1. **Karışık birimli vektörler** (`added_mass_diag`, `damping.linear_diag`,
   `damping.quadratic.roll_pitch_yaw`): `unit: dimensionless` verildiğinde
   değerler **SI kabul edilir** ve boyut doğrulaması yapılmaz; `source`
   alanında bileşen birimleri yazılır. Alternatif olarak `unit` bir **birim
   listesi** olabilir (ör. `unit: [cm, m]`), o zaman her bileşen ayrı çevrilir.
   (SIM_SPEC 7.4 notu.)
2. **Boyut doğrulaması `expected=None` ile atlanabilir**; bu yalnızca karışık
   birimli vektörler ve saf sayı tabloları (PWM değerleri) içindir.
3. **`inertia` alanı varsayılan olarak referans noktasına göredir**
   (`inertia_about: origin`). `inertia_about: cog` verilirse paralel eksen
   teoremiyle `I_o = I_g − m·S(r_g)·S(r_g)` uygulanır.
4. **Kuadratik sönümde eksen düzeyindeki belirsizlik alana taşınır.**
   `d_quad = ½·ρ·Cd·A` alanda lineer olduğu için `sigma_pct` alana da d_quad'a
   da aynı yüzdeyi verir. Belirsizlik hem eksen hem alan düzeyinde tanımlıysa
   hata fırlatılır.
5. **İtici konum/yön vektörleri çıplak liste olarak yazılabilir**
   (SIM_SPEC 7.4'teki örnek böyledir); bu durumda birim SI (konum m, yön
   boyutsuz) ve kaynak araç dosyasının kendisi kabul edilir. Belirsizlik
   tanımlamak isteyen tam parametre bloğu kullanabilir.
6. **Yön vektörleri daima normalize edilir.** Norm 1'den %1'den fazla
   saparsa uyarı loglanır; sıfır vektör hatadır. (Örnek dosyadaki 0.707
   değerleri %0.015 sapar, sessizce normalize edilir.)
7. **Kuadratik sönüm su yoğunluğuna bağlı olduğundan araç ortamla birlikte
   kurulur**: `build_vehicle(spec, env)`. `VehicleParams.rho_ref`, d_quad'ın
   hangi ρ ile hesaplandığını kayıt altına alır.
8. **Atalet tensörü elemanları pozitif kırpmaya tabi değildir** (köşegen dışı
   sıfırlar bozulurdu). Bunun yerine `M = M_RB + M_A` kurulurken simetri ve
   pozitif tanımlılık doğrulanır; sağlanmazsa hata fırlatılır.
9. **Pozitif kırpma tabanı** nominalin `1e-6` katıdır (`sampling.POSITIVE_FLOOR_FRAC`);
   nominali sıfır olan bileşenin tabanı da sıfırdır. Her kırpma WARNING olarak
   loglanır.
10. **Örnekleme sırası alfabetiktir.** YAML'daki anahtar sırası değişse de aynı
    seed aynı örneği verir. Belirsizliği olmayan parametre hiç rastgelelik
    tüketmez, böylece yeni bir belirsizlik eklemek kendinden önceki çekimleri
    bozmaz.
11. **Vektör/matris parametrelerde bileşenler bağımsız çekilir**; korelasyon
    modellenmez. `sigma_pct`, bileşen başına `|nominal|·pct/100` std demektir,
    bu yüzden nominali sıfır olan bileşen sıfır kalır.
12. **`range` yalnızca `[alt, üst]` biçiminde ve bütün bileşenlere ortaktır.**
13. **Ofsetli birimler (degC, degF) desteklenmez**; bütün birimler çarpımsal
    kabul edilir.
14. **Konfigürasyon hash'i** ham YAML sözlüğünün sıralı JSON serileştirmesinin
    sha256'sıdır; yorum satırları ve biçimlendirme hash'i etkilemez.
15. **Zemin düzdür.** Şartname Madde 4.2.1 zeminin eğimli/engebeli olabileceğini
    söyler; yükseklik haritası sonraki aşamaya bırakıldı. `EnvParams.altitude(z)`
    irtifayı `flat_depth − z` olarak verir (Şartname Madde 7.2.2, Oto İrtifa).

#### M1 — 1-DOF dikey model

16. **Kilitli serbestlikler kısıt olarak çözülür.** `dof_mask` verildiğinde
    `ν̇_serbest = (M[serbest, serbest])⁻¹ · τ_serbest` hesaplanır. Bu, kilitli
    eksenlerdeki kısıt kuvvetlerinin tam karşılığıdır; M⁻¹'i alıp sonucu
    maskelemek gibi bir yaklaşım yapılmaz.
17. **Coriolis terimleri M1'de yoktur ve bu bir yaklaşım değildir.** Heave
    kipinde ν = [0,0,w,0,0,0] için C(M,ν)·ν'nin öteleme bloğu −S(a)·ν₂ = 0
    olur (ν₂ = 0). Dönme bloğundaki katkı ise kilitli serbestliklere düşer.
18. **Sönümün argümanı bağıl hız ν_r'dir** (`ν − [R(q)ᵀv_c_n; 0]`), çünkü
    sürükleme fiziksel olarak suya göre hıza bağlıdır. Akıntının kalan
    terimleri (M_A·a_c, C_A) M3'te eklenecek; ω = 0 iken ikisi de birebir
    sıfırdır, bu yüzden M1/M2'de eksiklik doğurmaz.
19. **Çıktı dosyaları duvar saati zamanı içermez.** Determinizm (SIM_SPEC 2.3,
    T12) köken kaydının önüne alındı: aynı konfigürasyon + seed iki koşuda bit
    bit aynı dosyaları verir. Koşunun ne zaman yapıldığı dosya mtime'ından
    okunur; meta verideki `run_id` ise deterministik bir özettir.
20. **CSV biçimi:** ilk satır `# source: sim`, satır sonu daima `\n`, sayılar
    `%.17g` (birebir gidiş-dönüş ve platformdan bağımsız metin).
21. **Parquet yazımı eklenmedi;** yalnızca CSV. pandas/pyarrow bağımlılığı
    çekirdek pakete girmesin diye ertelendi (SIM_SPEC 6 "CSV/Parquet" diyor,
    biri yeterli).
22. **Zaman ızgarası `t0 + k·dt` olarak yeniden hesaplanır,** adım adım
    biriktirilmez; böylece kayan nokta birikimi koşudan koşuya fark yaratmaz.
23. **`log_interval` kayıt sıklığını ayırır.** İntegrasyon daima `dt` ile
    yapılır; kayıt varsayılan olarak CLI'da 0.02 s'dir (60 s'lik koşuda
    60k yerine 3k satır). İlk ve son adım daima kaydedilir.

#### M2 — tam 6-DOF

24. **Hızlı yollar matris yollarıyla birebir aynıdır.** `coriolis_force` ve
    `damping_force`, 6×6 matris kurmadan doğrudan C·ν ve D·ν hesaplar;
    `np.cross` yerine `cross3` kullanılır (3-vektörde ~10 kat hızlı). Üçü de
    matris/NumPy karşılıklarıyla rastgele durumlarda birebir eşitlik testine
    bağlıdır -- hız için doğruluk feda edilmez.
25. **M simetrisi adım döngüsünde değil, `Simulator` kurulurken doğrulanır.**
    Simetri kontrolü göreli ölçeğe duyarlıdır (`atol·max|M|`).
26. **Atalet tensörü yüklemede fiziksel geçerlilik kontrolünden geçer:**
    simetrik, pozitif tanımlı ve asal momentler üçgen eşitsizliğini
    (I₁ + I₂ ≥ I₃) sağlamalı.
27. **Araç hangi ortamla kurulduysa o ortamda koşulur.** d_quad ½·ρ·Cd·A ile
    türetildiyse `VehicleParams.d_quad_needs_rho` True olur ve `Simulator`
    farklı ρ'lu bir ortamda açıkça hata verir.
28. **T4 yalnızca enerjiye bakmaz.** Yanlış bir C matrisi de enerjiyi
    koruyabileceği için açısal momentumun NED'de korunumu ikinci, bağımsız
    invaryant olarak ayrıca test edilir.
29. **T12 belirsizlik taşıyan konfigürasyonla koşar.** Test şablonundaki araçta
    hiç sigma yoktur; T12 onunla koşsaydı örnekleme yolunu hiç sınamadan
    geçerdi. Bunu bir koruma testi sabitler.

#### M3 — Akıntı ve yüzey

30. **Akıntı yalnızca sönüm argümanı değil, dört ayrı terime girer.**
    `ν_r = ν − [v_c_b; 0]` sönüm ve C_A'da kullanılır; C_RB mutlak hız ν ile
    hesaplanır (rijit gövde ivmesi yere göredir); buna ek olarak
    `−M_A·a_c` terimi vardır; `a_c = [S(ω_b)·v_c_b; 0]`, çünkü NED'de sabit
    akıntının gövde çerçevesindeki türevi `d/dt(Rᵀ·v_c_n) = −S(ω_b)·v_c_b`'dir.
    Bu terim yalnızca araç dönerken sıfırdan farklıdır ve ayrı bir kuvvet
    kaynağı (`current_accel`) olarak loglanır.
31. **Akıntı üniform ve zamanla sabittir.** Derinliğe göre profil, dalga
    kaynaklı yörüngesel hız ve türbülans yoktur. Şartname deniz ortamında
    koşulduğu için bu, bilinen ve belgelenen en büyük basitleştirmedir;
    kablo (τ_ext) ile birlikte en olası hata kaynağıdır.
32. **Batmış hacim tablosu φ = θ = 0'da üretilir.** `V_sub(h)` ve `r_b(h)`
    yalnızca derinliğin fonksiyonudur. Sonucu: **model su hattı alanından
    doğan doğrultma momentini (metasantrik etki) vermez.** Yüzen bir cisim
    modelde ancak r_b − r_g mesafesinden kararlı olur. Bu eksiklik
    `test_table_does_not_provide_waterplane_restoring` ile kayıt altındadır;
    tam batmış koşullarda (yarışma görevinin tamamı) etkisi yoktur.
33. **Tabloda ekstrapolasyon yapılmaz, uç değere kırpılır.** Tablonun
    altında hacim 0, üstünde `v_total` kabul edilir.
34. **`relative_velocity` akıntı sıfırken ν'nin kendisini döner (kopya değil).**
    Bilinçli bir hız kararı; hiçbir kuvvet kaynağı diziyi yerinde
    değiştirmediği için güvenlidir ve bu koşul
    `test_force_sources_do_not_mutate_the_state` ile sabitlenmiştir.
35. **Hareket denklemi ikinci, bağımsız bir uygulamayla çapraz denetlenir.**
    `tests/test_m2m3_crosscheck.py` SIM_SPEC 4.2'yi yalnızca açık matris
    çarpımlarıyla yeniden yazar ve simülatörün toplam kuvvetiyle rastgele
    300 durumda 1e-12 bağıl toleransta karşılaştırır. Her hız optimizasyonu
    ve her yeniden yapılandırma bu denetimden geçmek zorundadır.

#### M4 — İticiler

36. **İtici itkisi durumun parçasıdır.** Birinci derece gecikme
    (`ḟ = (f_cmd − f)/T`) nedeniyle `f`, durum vektörüne eklenir:
    `x = [p_n, q, ν, f_thr]`, uzunluk `13 + n_itici`. Böylece gecikme de
    RK4 ile tutarlı integre edilir; ayrı bir Euler adımı yoktur. İtici
    yoksa vektör 13 elemanlı kalır (geriye dönük uyumlu).
37. **İtki eğrisi tablo dışında ekstrapolasyon yapmaz.** PWM ve gerilimde
    iki boyutlu lineer interpolasyon; tablo sınırlarında kırpma. Ölçülmemiş
    bölgede uydurma itki üretmemek için bilinçli seçim. Ölü bant tablonun
    içinde kodlanır (ölü bant aralığında sıfır itki).
38. **İtki yalnızca PWM ve gerilime bağlıdır.** İlerleme hızının etkisi
    (advance ratio / J), pervane girdabı, itici-itici ve itici-gövde
    etkileşimi, pervane tork reaksiyonu modellenmez. Gerçek araçta ileri
    hızda itki düşer; bu, ileri seyir hızının **iyimser** tahmin edilmesi
    anlamına gelir.
39. **Varsayılan batarya gerilimi eğrideki en yüksek değerdir** (dolu
    batarya). Gerilim düşüşü senaryoya `voltage=` ile verilmelidir;
    çağrılabilir de olabilir (`voltage(t)`).
40. **Komut PWM ya da doğrudan newton olabilir.** `ThrusterBank.curve is None`
    ise komutlar newton kabul edilir; geometriyi eğriden bağımsız sınamak
    ve ters dağıtım çıktısını doğrudan uygulamak için.
41. **Ters dağıtım (kontrolcü) kapsam dışıdır.** Yalnızca `pseudo_inverse` ve
    `achievable_wrench` yardımcıları sağlanır. `pseudo_inverse` itici
    doymasını ve ölü bandı dikkate almaz, bu yüzden ürettiği `f` fiziksel
    olarak ulaşılamaz olabilir. `achievable_wrench`, istenen τ'nun gerçekten
    üretilebilen bileşenini (`B·B⁺·τ`) verir.
42. **Örnek araç ileri seyirde pitch'te kararsızdır ve bu düzeltilmemiştir.**
    C_A'dan çıkan Munk momenti `M = (A_w − A_u)·u·w` pitch'i artırır; örnek
    dosyadaki dönme sönümü (`roll_pitch_yaw: [0.5, 0.6, 0.6]`, "örnek"
    değerler) bunu bastırmaya yetmez ve araç ±80°'ye salınır. Momentin
    kapalı formla uyuştuğu `test_munk_moment_matches_closed_form` ile
    doğrulanmıştır: **fizik doğru, parametreler yetersiz.** Örnek senaryo
    (`examples/example_scenario.py`) bu hâli ve dönme sönümü artırılmış
    kararlı hâli yan yana koşar. Simülasyonun varlık nedeni tam olarak bu
    tür bir bulgunun havuza girmeden önce görülmesidir; örnek değerleri
    "düzeltmek" bulguyu gizlemek olurdu.

#### M5 — Doğrulama altyapısı (çift doğrulama)

43. **Doğrulama katmanı simülatörün dışında durur.** `uwsim/verify/` hiçbir
    şeyi simülatöre eklemez; onu kara kutu gibi kullanır. Böylece bir
    doğrulama hatası fiziği kirletmez ve tersi.
44. **"Çift doğrulama" üç ayrı anlamda uygulanır, çünkü her biri farklı bir
    hata sınıfını yakalar:**
    * **İkinci uygulama** (`tests/test_m2m3_crosscheck.py`): SIM_SPEC 4.2
      yalnızca açık matris çarpımlarıyla yeniden yazılır. Hızlı yollardaki
      (`cross3`, `coriolis_force`, `damping_force`) ve yeniden
      yapılandırmalardaki hataları yakalar. Fiziği belgeye karşı denetler.
    * **İkinci integratör** (`verify/reference.py`): aynı türev
      `scipy.integrate.solve_ivp` DOP853'e verilir. Zaman integrasyonunu
      ve adım boyu seçimini denetler. **Türev fonksiyonunu denetlemez** --
      iki yol da onu çağırır; bu sınır modülün başında yazılıdır.
    * **Kapalı form** (`verify/benchmarks.py`): yedi problem elle
      türetilmiş analitik çözüme karşı ölçülür. Türev fonksiyonunun
      kendisini denetleyen tek yol budur.
45. **Kıyasların en değerlisi momentsiz presesyondur.** Eksenel simetrik bir
    cisimde `Ω = ω₃·(J₁ − J₃)/J₁` yalnızca Coriolis-merkezkaç teriminden
    doğar. Yanlış bir C matrisi enerjiyi de, açısal momentumu da koruyabilir
    ama presesyon hızını tutturamaz. Kıyasın boş olmadığı, Coriolis
    kapatılınca presesyonun hiç olmamasıyla ayrıca gösterilir.
46. **Güç dengesi iki ayrı artıkla ölçülür.** `νᵀMν̇ − νᵀτ` (loglanan
    ivmeden, **tam**) makine sıfırı olmalı ve `M·ν̇ = τ` çözümünü denetler.
    `d(KE)/dt|sayısal − νᵀτ` ise merkezi farkın kesme hatasını taşır ve
    `log_interval²` ile küçülür; ikisi karıştırılırsa sağlıklı bir koşu
    hatalı görünür (ilk ölçümde göreli artık 2e-2 çıkmıştı, tam artık
    5.7e-15'ti).
47. **Hidrostatik potansiyel dönüşü de içerir:**
    `U = (B − W)·z − W·(R·r_g)_z + B·(R·r_b)_z`. Doğrultma momentinin
    enerjisi buradan gelir, dolayısıyla `KE + U` korunumu moment
    kollarını da denetler -- yalnızca kuvvetleri değil. Batmış hacim
    tablosu varken bu kapalı form geçersizdir ve fonksiyon hata verir.
48. **Gözlenen yakınsama mertebesi ardışık tahminlerin ortancasıdır.** En
    büyük adımda yüksek mertebeli terimler hâlâ etkili (ölçülen ≈3.2), en
    küçük adımda hata referansın gürültü tabanına yaklaşıyor (ölçülen ≈5.9);
    ortanca ikisine de dayanıklıdır. Ölçülen ortanca **4.0 civarı**, yani
    RK4 beklendiği gibi davranıyor.
49. **Yakınsama çalışmasında adım boyu süreyi tam bölmek zorundadır.**
    Bölmezse koşu `round(duration/dt)` adımda biter, son an `duration`dan
    farklı olur ve iki ayrı ana ait durumlar karşılaştırılır; mertebe
    sessizce ~2 çıkar ve hata 1e5 kat büyük görünür. Artık açıkça
    reddedilir. `Simulator.run` de bu durumda uyarır (sonucu yine doğru
    etiketler).
50. **Açı farkı `2·arccos(|a·b|)` ile ölçülmez.** a ≈ b iken arccos'un
    türevi sonsuza gittiği için açı ~2e-8'in altında ölçülemez, sonra
    birden tam sıfıra düşer; bu, 4. mertebe yakınsamanın 2'ye düşmüş gibi
    görünmesine yol açar. Bağıl kuaterniyon üzerinden
    `2·atan2(‖vec‖, |w|)` kullanılır ve 1e-12 radyana kadar doğrudur.
51. **Duyarlılık analizi parametrelerin kendi belirsizlikleriyle yapılır.**
    8.3'ün sorusu "hangi parametre fizikte en etkili" değil, **"hangisinin
    belirsizliği sonucu en çok bozar"**dır; o yüzden perturbasyonlar
    YAML'daki `sigma`/`sigma_pct`/`range` değerlerinden gelir, keyfi bir
    ±%10'dan değil.
52. **SIM_SPEC 8.3'ün sırası kısmen doğrulanır ve bu böyle raporlanır.**
    Ağırlık/kaldırma, **derinlik sapmasında** ezici biçimde birinci
    (σ/nominal ≈ %99): net kaldırma kuvveti iki büyük sayının küçük farkı
    olduğu için (W ≈ 225.6 N, B ≈ 227.6 N) hacimdeki %3 belirsizlik net
    kuvvetin **işaretini** bile belirsiz kılar. Ama **yatay yolda** sıra
    tersine döner; orada ileri hızı belirleyen kuadratik sönümdür. Yani
    8.3 evrensel bir sıralama değil, metriğe bağlı bir sıralamadır. Sonuç
    değiştirilmek yerine olduğu gibi `docs/VALIDATION.md`'ye yazılır.
53. **"Sıralama zaman ufkuna bağlı" diye kaydedilen bulgu yanlıştı ve
    geri alındı.** 3-4 örnekle koşulduğunda kısa ufukta (6 s) derinlik
    sıralaması tersine dönüyor gibi görünmüştü. 8 örnekle tekrar
    edildiğinde her iki ufukta da ağırlık/kaldırma birinci çıktı: gözlenen
    fark örnekleme gürültüsüydü. σ tahmininin kendi göreli hatası 3
    örnekte %50'dir ve bu payla sıra okunamaz -- yani 62'de yazılan uyarıya
    bu analizin kendisi takılmıştır. Geçerli olan tek bağımlılık **metrik
    bağımlılığıdır** (52). Düzeltme
    `test_weight_buoyancy_dominates_depth_at_both_horizons` ile
    sabitlenmiştir.
54. **Duyarlılık senaryosu dönme sönümü artırılmış araçla koşar.** Örnek
    aracın pitch kararsızlığı (karar 42) metrikleri kaotik yapar ve
    duyarlılık sinyalini boğar. Kararsızlığı göstermek örnek senaryonun
    işi; duyarlılık analizinin işi parametre etkisini ölçmek.
55. **`docs/VALIDATION.md` üretilir, elle yazılmaz.** İçindeki her sayı o
    koşuda gerçekten ölçülmüştür; `python -m uwsim.verify.report` ile
    yeniden üretilir. Rapor baştan neyi garanti **etmediğini** de söyler:
    parametrelerin gerçek araca uygunluğu ancak havuz/deniz ölçümüyle
    doğrulanır ve bu donanım gerektirir.
56. **Kuvvet kaynağı adları tekil olmak zorundadır.** Döküm ada göre
    anahtarlanır; iki kaynak aynı adı taşısa toplam kuvvet yine doğru
    olurdu ama döküm birini yutar ve hata ayıklamanın birincil aracı
    sessizce yanıltıcı hâle gelirdi. `Simulator` bunu kurulurken engeller.
57. **`command`/`voltage` verilip `thrusters` unutulursa hata verilir.**
    Eskiden komut sessizce yok sayılırdı; bu, fark edilmesi en zor hata
    türüdür (koşu çalışır, sonuç yanlıştır).
58. **SIM_SPEC 11'in tasarım şartı iddia edilmez, kanıtlanır.**
    `tests/test_extensibility.py` `uwsim` içinde hiçbir satır
    değiştirmeden yeni bir kuvvet kaynağı (`τ_ext` yerine basit bir kablo
    kuvveti) tanımlar ve onun kuvvet dökümünde, CSV'de, meta veride ve
    güç denetiminde doğru göründüğünü gösterir. Aynı dosya, kapsam dışı
    bırakılan gerçek kablo modeli için şablondur.
59. **Donanım gerektiren işler açıkça sınır olarak bırakılmıştır.**
    SIM_SPEC 11'in sensör katmanı (IMU/basınç/GPS gürültü modelleri
    datasheet gerektirir), kablo modeli (gerçek kablo özellikleri) ve
    havuz/deniz doğrulaması bu kapsamın dışındadır. Yapılabilen her şey
    yapılmıştır; yapılamayanın nedeni `docs/VALIDATION.md` Bölüm 0'da
    yazılıdır.
60. **Değişmezlik testleri referanssız bir dördüncü doğrulama yoludur.**
    `tests/test_invariance.py` fiziğin yapısal özelliklerini sınar: aynı
    problemi NED z ekseni etrafında döndürmek yörüngeyi aynı miktarda
    döndürmeli ve **gövde hızlarını hiç değiştirmemeli** (sapma
    kovaryansı); x, y ötelemek hiçbir şeyi değiştirmemeli; sönüm
    kapatıldığında hareket zamanda tersinir olmalı. Hiçbiri referans
    çözüme ya da kapalı forma ihtiyaç duymaz, bu yüzden bağımsızdır.
61. **Akıntıda zaman tersinirliği akıntının da ters çevrilmesini gerektirir.**
    `ν_r = ν − [v_c_b; 0]` olduğundan yalnızca `ν → −ν` yapmak
    `ν_r' = −ν − [v_c_b; 0]` verir, oysa tersinirlik `−ν_r` ister; ikisi
    ancak `v_c = 0` ise eşittir. Akıntı da ters çevrilince eşitlik sağlanır
    ve `a_c' = [S(−ω)·(−v_c_b); 0] = a_c` olur (değişmemesi gerekir, çünkü
    `M_A·a_c` terimi ν̇ ile birlikte işaret değiştirmez). Bu bir kusur değil,
    akıntının tercihli bir yön tanımlamasının sonucudur; test akıntının
    denklemlere tam olarak bir akış yönü gibi girdiğini doğrular.
62. **Sıralama iddiaları yeterli örnekle sınanır.** σ tahmininin kendi
    göreli hatası `1/√(2(n−1))`'dir: 4 örnekte %58, 12 örnekte %21. İlk
    denemede 4 örnekle koşulan sıralama testi kararsızdı (3 örnekte geçip
    4 örnekte geçmiyordu). Çözüm: `run_sensitivity`'ye grup filtresi
    eklenerek maliyet düşürüldü ve örnek sayısı iddiayı taşıyacak düzeye
    çıkarıldı. Bir testin rastgele geçmesi geçmemesinden kötüdür.
63. **Serbestlik maskesi varken güç dengesi artığı sıfır değildir ve bu
    doğrudur.** Kilitli serbestlikte ν̇ sıfırlanır ama ν sıfır olmayabilir;
    farkı kapatan kısıt kuvveti iş yapar, dolayısıyla `νᵀMν̇ − νᵀτ` artığı
    o serbestlikteki **kısıt gücüne** eşittir. Ölçülen: tam 6-DOF'ta
    1.5e-16, heave kilitliyken ≈1 W. Enerji denetimi tam 6-DOF koşularla
    yapılır; bu ayrım hem `uwsim/verify/energy.py` başında hem bir testte
    kayıtlıdır, ki ileride maskeli bir koşuda yüksek artık görüp birisi
    simülatörü bozuk sanmasın.
64. **CI isteğe bağlı bağımlılıkları da kurar.** `.[dev]` ile kurulduğunda
    `trimesh` bulunmadığı için T7b'nin mesh testleri `importorskip` ile
    sessizce atlanıyordu, yani **M3'ün kabul kriteri CI'da hiç
    sınanmıyordu.** Artık `.[dev,mesh,plot]` kurulur, ayrı bir adım
    bağımlılıkların gerçekten içeride olduğunu doğrular ve `pytest -rs`
    atlanan testleri raporlar. Atlanan bir kabul testi geçen bir teste
    benzer; en sinsi hata türü budur.
65. **Raporun sonuç düzyazısı da veriden türetilir, elle yazılmaz.**
    İlk sürümde sonuç bölümü 6 örneklik bir koşuya bakılarak elle
    yazılmıştı; örnek sayısı 24'e çıkarılınca ölçülen birinci sıra
    değişti ve rapor **kendi tablosuyla çelişen** bir cümle taşır hâle
    geldi. Artık grup adları, sıralar ve yüzdeler `SensitivityStudy`den
    okunur; 8.3'ten sapan gruba verilen açıklama da gruba özeldir
    (`_DEVIATION_NOTES`), genel bir cümle her gruba yapıştırılmaz ve
    bilinmeyen grup için hiçbir mekanizma uydurulmaz. Karar 54'ün
    ("her sayı ölçülmüştür") düzyazıya da uygulanmış hâlidir.
66. **Pozitif büyüklükler için normal dağılım yanlış seçimdir; biliniyor,
    henüz düzeltilmedi.** `sigma_pct: 50` taşıyan sönüm parametrelerinde
    normalden çekilen örneklerin ~%2.3'ü negatife düşüyor ve pozitiflik
    tabanına kırpılıyor (koşu günlüğünde görünür, karar 11). Kırpma
    sonucu az miktarda yanlı yapar. Doğrusu lognormal dağılımdır;
    `uwsim/params/sampling.py`'de parametre başına dağılım seçimi
    (`distribution: normal | lognormal | uniform`) eklenmeli. Rapor bu
    sınırı kendi sonuç bölümünde açıkça yazar.

#### M6a — ayrık zaman omurgası

67. **Komut hesabı türev fonksiyonundan çıkarıldı.** M4'te komut kancası
    `derivative()` içinden çağrılıyordu; RK4 türevi adım başına **dört kez**,
    ara zamanlarda ve ara durumlarla değerlendirir. Saf bir zaman
    fonksiyonu için bu zararsızdı, ama durum taşıyan bir kontrolcü ara
    adımlarda dört kez ilerletilince `dt`'ye bağımlı davranır. Artık komut
    dış döngüde, kontrol periyodu başına **tam bir kez** hesaplanır ve
    `ZeroOrderHold` periyot boyunca tutar. T13 bunu sayarak kanıtlar
    (sayaç periyot sayısına eşit, `4 × adım sayısı` değil).
68. **`derivative()` saf kalır: RNG yok, yan etki yok, ayrık ilerletme yok.**
    Gürültü türev içinde çekilse RK4'ün dört değerlendirmesi dört farklı
    gürültü görürdü; türev artık `dt`'den bağımsız bir fonksiyon olmaz,
    determinizm `dt`'ye bağlanır ve `verify/reference.py`'nin DOP853 çapraz
    doğrulaması anlamsızlaşır (değişken adımlı integratör farklı sayıda
    değerlendirme yapar). Bu kural, M5'in bütün doğrulama altyapısının
    M6 sonrası da geçerli kalmasının tek sebebidir.
69. **Otonomi yığını gerçek durumu göremez; yapısal olarak.**
    `autonomy.step(t, bus)` imzasında `State` yoktur, veri yolu salt
    okunurdur ve her `Measurement.value` **kopyadır** (görünüm olsa `.base`
    üzerinden bütün durum vektörüne ulaşılabilirdi). T16 bunu dört bağımsız
    yolla sınar. Mükemmel durum geri beslemesiyle test edilen bir kontrolcü
    geçer ama sahada batar.
70. **Sensör RNG akışı ada göre türetilir, liste sırasına göre değil**
    (`SeedSequence([seed, sha256(ad)])`). Sıraya bağlı olsaydı listeye bir
    sensör eklemek var olanların gürültüsünü kaydırır ve bütün eski koşular
    yeniden üretilemez hâle gelirdi. T14 bunu açıkça sınar.
71. **Koşu başında her sensör sıfırlanır** (`reset()`). Sensörler bias ve
    fix durumu taşır; aynı nesne iki koşuda kullanılırsa ikinci koşu
    birincinin bias'ıyla başlar ve determinizm (SIM_SPEC 2.3) **sessizce**
    kırılır.
72. **Kontrol periyodu `dt`'nin tam katı olmak zorunda.** Değilse hata.
    M5'te `duration/dt` tam sayı olmadığında yakınsama mertebesinin
    sessizce 2 çıktığı tuzağın (karar 7) aynısıdır: tam kat olmazsa kontrol
    anları ızgaraya düşmez ve zamanlama kayar.
73. **Kanal başına ayrı zaman dizisi; ileri-doldurma yapılmaz.** Ayrık
    katmanlar farklı oranlarda örneklenir ve tek bir geniş tabloya
    sığmazlar. 1 Hz'lik bir GPS ölçümünü 50 Hz'e doldurmak, grafikte 50 kat
    daha fazla bilgi varmış gibi gösterir ve RMSE hesabını sessizce bozar.
    Çıktı uzun (long) biçimli ayrı bir CSV'dir (`*.channels.csv`).
74. **Kanal kaydı `t_sample` taşır, teslim anını değil.** Gecikme
    `t − t_sample` farkından okunur. Kayıt teslim anını taşısa kestirim
    metrikleri (RMSE) yanlış hizalanırdı. T18 ikisini ayrı ayrı sınar.
75. **Koşu sonundaki kayıt anında teslim yapılmaz.** O anda otonomi
    koşmaz, yani teslim edilecek ölçümün tüketicisi yoktur; kuyrukta kalan
    ölçümler kaybolur. Bu doğrudur, çünkü gerçekten hiç varmamışlardır.
    Teslim edilen ölçüm sayısı `floor((T − dt − τ_lat)·r) + 1`'dir ve bu
    testte kapalı formla yazılıdır (ilk yazımda test varsayımı yanlıştı,
    kod haklıydı -- HANDOVER §8'deki dördüncü tuzağın tekrarı).
76. **Sınır ve sağlık denetimi koşuyu durdurabilir.** Zemin teması, yüzey
    ihlali, `‖ν‖` sınırı, NaN/Inf ve kuaterniyon normu denetlenir. Sessizce
    devam etmek, zeminin içinden geçen "başarılı" görev koşuları üretirdi.
    Iraksama **hata fırlatır** (`DivergenceError`), olaylar kayda geçer.
77. **PWM aralık dışı komut sessizce kırpılmaz, hata verir.** Kırpma,
    dağıtım katmanının sınırları gözetmediğini gizler; M4'teki "komut
    sessizce yok sayılıyordu" kusurunun (karar kaydı 9) aynı sınıfı.
    Reddedilen komut tutulan değeri de değiştirmez.
78. **Komutun birimi itki eğrisinin varlığına bağlıdır.** Eğri varsa komut
    PWM ve sınırlar `[1100, 1900]`; eğri yoksa komut doğrudan newton ve
    sınır ayrıdır. Tek bir sınır kümesi kullanılsa newton cinsinden bir
    komut PWM sınırına çarpardı.
79. **İvmeölçer için `TruthView.nu_dot` tembel hesaplanır.** İvmeölçer
    özgül kuvvet ölçer ve bu `ν̇`yi gerektirir; `ν̇` bütün kuvvet modelinin
    çözülmesi demektir. Her adımda çözmek yerine yalnızca ivmeölçer
    örneklediğinde çözülür. Sayısal türev **alınmaz**: gürültüyü yükseltir
    ve modelin kendi bilgisini çöpe atar.

#### M6b — sensör katmanı

80. **Beyan edilen `sigma` ile gerçek gürültü ayrı tutulur.**
    `Measurement.sigma` sensörün **beyan ettiği** belirsizliktir; kestirimci
    onu kullanır. İkisini bilinçli olarak ayırmak, beyan yanlışken filtre
    tutarlılığının bozulduğunu gösteren T29'u mümkün kılar. Gerçek hayatta
    en sık yapılan hata budur.
81. **Datasheet dönüşümü tek bir yerde.** Datasheet'ler gürültüyü spektral
    yoğunluk verir (`°/√h`, `m/s/√h`); örnek başına sapma `σ_c/√Δt`'dir ve
    yalnızca `white_sigma` içinde hesaplanır. Yanlış yapılırsa gürültü
    örnekleme oranıyla sessizce ölçeklenir. T15 doğru değişmezi sınar:
    sabit süreli pencerenin **ortalamasının** sapması orandan bağımsızdır.
82. **Gürültü yoğunlukları `dimensionless` + `source`.** `rad/s/√Hz` pint
    ile ifade edilemez. SIM_SPEC 7.4'ün `added_mass_diag` için verdiği
    kararın (karar 1) aynısı. Boyutu ifade edilebilen alanlar (`latency`,
    `position`, `min_range`, ...) ise boyut denetiminden geçer: `latency`
    yerine `kg` yazılırsa yükleme çöker (T8 disiplini).
83. **Araç yazılımının varsaydığı ρ, ortamın gerçek ρ'sundan ayrı bir
    parametredir** (`DepthSensor.rho_assumed`). Tatlı su varsayımıyla
    denize girmek 10 m'de **25 cm** sistematik derinlik hatası demektir;
    ortalaması alınarak yok edilemez ve kare içinde yüzeye çıkma puanını
    etkileyecek büyüklüktedir. Ayrı parametre olmasa bu hata simüle
    **edilemezdi**.
84. **Altimetre dikey mesafe değil eğik mesafe ölçer.** Huzme konisi
    içindeki en yakın dönüş alınır: düz zeminde `h/cos(max(tilt − α, 0))`.
    Koni dikeyi içeriyorsa (küçük eğim) okuma tam dikey mesafedir, yani
    geniş huzme küçük eğimleri **gizler**. Zemin geometrisi
    `uwsim/environment/seabed.py`'de ayrı bir arayüzdür, böylece M12'de
    eğimli zemin eklenince sensör kodu değişmez.
85. **Menzil dışı ölçüm `valid=False` döner; sıfır ya da son değer
    döndürülmez.** Kontrolcü son değeri gerçek bir ölçüm sanar ve bu en
    sinsi hata kaynağıdır. Aynı sebeple `MeasurementBus.value()` varsayılan
    değerin **açıkça** verilmesini zorunlu kılar.
86. **DVL'in yer ve su referansları ayrı kanallarda yayınlanır**
    (`dvl.ground`, `dvl.water`), biri geçerliyken diğeri açıkça geçersiz.
    Tek bir "hız" kanalı yayınlamak, kestirimcinin bu ayrımı görmesini
    imkânsız kılardı: 0.3 m/s akıntıda iki referans 10 dakikada **180 m**
    farkeder.
87. **DVL gürültüsü huzme bazında üretilir, sonra geometriden geri
    çözülür.** Böylece anizotropi kendiliğinden doğar ve beyan edilen σ da
    ondan türetilir: Janus 30°'de `(DᵀD)⁻¹ = diag(2, 2, 1/3)`, yani yatay
    belirsizlik dikeyin **2.45 katı**. Köşegen tek bir σ ile taklit etmek
    bu yapıyı yok eder ve kestirimciyi yatayda iyimser yapar.
88. **GNSS hatası beyaz değil, Gauss-Markov + beyazdır.** Gerçek GNSS
    hatası dakikalar mertebesinde ilintilidir (iyonosfer, çoklu yol).
    Beyaz varsayımı filtreyi iyimser yapar: ardışık ölçümleri bağımsız
    sanıp kovaryansını fazla düşürür. T29'un aradığı hata sınıfı tam budur.
89. **GNSS fix kapısı antene bakar, araç referans noktasına değil,**
    ve her yüzeye çıkış TTFF bedelini **yeniden öder**. Araç yatıkken
    gövde üstündeki anten suya girebilir; kapı yönelime bağlıdır. TTFF
    doğrudan puandır: `SP = GP × (kalan/600)`.
90. **GNSS dikey bileşen yayınlamaz.** GNSS'in dikey hatası yatayın 2-3
    katıdır ve araçta zaten basınç sensörü var; dikeyi GNSS'ten almak kötü
    mühendisliktir.
91. **Manyetometre ham alan vektörü yayınlar, kerteriz hesaplamaz.** Eğim
    telafisi yönelim bilgisi gerektirir ve yönelim kestirimcinin işidir.
    Sensörün kendi çıktısını yorumlaması, kestirimcinin hatasını sensöre
    taşırdı. İtici akımının alan bozulması modellenir
    (`current_coupling`): kerterizi **komutla ilintili** hâle getiren,
    pratikte en can sıkıcı gerçek hata.

#### M7 — aktüatör gerçekçiliği

92. **Kısıtlı dağıtım, aktif küme benzeri kırpmayla çözülür.**
    `min ‖W(B·f − τ)‖² + λ‖f‖²` kutu kısıtlarıyla: kısıtsız çöz, sınırı
    aşanları sınıra sabitle, kalanla artığı yeniden dağıt. Her yinelemede
    en az bir itici sabitlendiği için sonlu adımda durur. Tam bir QP
    çözücü bağımlılık ekler ve bu problem boyutunda (6×8) kazancı yoktur.
93. **Ölü bant dışbükey değildir; yuvarla ve bir kez yeniden dağıt.**
    `f ∉ (−f_dead, f_dead)` kısıtı ikili bir seçim ağacı demektir (8 itici
    için 2⁸ = 256 alt problem). Seçim: sınırlı en küçük kareleri çöz, ölü
    bant içindekileri sıfıra yuvarla, kalanla artığı **bir kez** daha
    dağıt ve orada dur. Tam optimum değil, ama hızlı ve öngörülebilir.
94. **Dağıtım artığı bildirilir, sessizce yutulmaz.** M4'te "komut
    sessizce yok sayılıyordu" kusurunun aynı sınıfı. `tau_residual`
    kontrolcünün anti-windup sinyalidir; raporlanmazsa integral doyma
    altında büyür ve araç serbest kaldığında fırlar.
95. **Eksen ağırlığını küçültmek yetmez, sıfırlamak gerekir** (ölçüm).
    Beklenti, ulaşılamaz roll'a küçük ağırlık verince en küçük karelerin
    derinliği kurtarmasıydı. Ölçüm yalanladı: `w_K = 0.01` ile derinlik
    artığı 98.0 N, `w_K = 1` ile de 98.0 N -- birebir aynı. Ağırlığın tek
    rakibi `λ‖f‖²`dir; roll'un gram matrisi 0.16, `w_K²·0.16 = 1.6e-5`,
    λ = 1e-6'dan hâlâ on kat büyük. `w_K = 0` ile derinlik tam üretilir.
    Eksen feda etmek **ikili** bir karardır.
96. **Ulaşılabilirlik sorusu düzenlileştirmesiz sorulur.** İlk yazımda
    `achievable_set_report` roll kabiliyetini 0.16 N·m sanıyordu; gerçek
    değer 32.0 N·m, yani 200 kat fazla. Sebep, λ'nın ulaşılabilir bir
    wrench'te bile bıraktığı küçük artığın, gram matrisi küçük eksenlerde
    göreli olarak büyük görünmesiydi. Rapor `lam=0` ile çalışır.
97. **İtki eğrisinin tersi, ölü bant platosunun kenarını kullanır.**
    Tabloda sıfır itki birden çok PWM'e karşılık gelir (16 V'ta 1420 ve
    1500 µs). Plato tek noktaya indirilirken sıfır olmayan bölgeye en
    yakın uç seçilir: 0⁺ itki isteyen komut, iticinin dönmeye başladığı
    PWM'i vermelidir. İlk yazımda nötr seçildiği için −5 N isteği −3.83 N
    üretiyordu; T19 gidiş-dönüş testi yakaladı.
98. **Monotonluk PWM sırasında denetlenir.** İlk yazımda itkiye göre
    sıralandıktan **sonra** bakılıyordu; sıralama monotonluğu zorla
    sağladığı için denetim hiçbir şey yakalamıyordu ve "artan değil"
    testi hata vermedi. Sıralama bir denetimi geçersiz kılabilir.
99. **İtki -> güç, pervane disk teorisinden.** `P = T^{3/2}/(η·√(2ρA)) +
    P_boş`. Üs 3/2 fizikten gelir; uydurulan tek parametre `η`dir ve yük
    hücresiyle tezgâhta doğrulanabilir. Keyfi bir polinom uydurmak, aynı
    sayıyı doğrulanamaz hâle getirirdi.
100. **Batarya çalışma noktası eş anlı çözülür (ikili arama).** `f =
    eğri(pwm, V)` ve `V = V_oc − I(P(f))·R` cebirsel bir halkadır. İlk
    yazımda sırayla güncelleniyordu ve sonuç **salındı**: sabit PWM'de
    itki farkları `[−7.58, +2.61, −1.75, +0.26, ...]` gibi işaret
    değiştiriyordu. `g(V) = V − (V_oc − I·R)` kesin artan olduğundan ikili
    arama kökü garantili bulur. T21'in monotonluk testi bunu kilitler.
101. **Batarya fizik tarafındadır, otonominin içinde değil.** Gerilim bir
    durumdur: araç ne komut ederse etsin batarya boşalır. `BatteryPlant`,
    `run_closed_loop`un `plant` kancasına verilir ve **tutulan** komutla
    her kontrol periyodunda bir kez çalışır. İlk yazımda `ControlAutonomy`
    içindeydi; bu hem komut edilen itkiyi (gerçekleşeni değil) kullanmak
    hem de otonomiye ait olmayan bir durumu ona vermek demekti.
102. **Gerilim kaynağı hem simülatöre hem otonomiye bağlanır.** Birini
    atlamak sessizce tutarsız bir koşu üretir: simülatör 16 V sabitiyle
    itki üretirken batarya kendi başına boşalır, otonomi de 16 V sanır.
    `voltage_source()` bu yüzden `t`'yi **isteğe bağlı** alır; iki
    çağıranın sözleşmesi farklıdır.
103. **İtici sınırları eğriden okunur** (`ThrusterLimits.from_curve`),
    elle yazılmaz. Elle `f_max` yazmak, eğrinin söylediğinden fazlasını
    istemeye ve dağıtımın ulaşılamaz komut üretmesine yol açar.
104. **Uç gerilim kapalı döngüde monoton değildir ve olmamalı.** Yük
    değişir, yük azalınca `I·R` küçülür ve gerilim toparlanır. Monotonluk
    yalnızca sabit PWM'de geçerlidir. Kapalı döngüde monoton olan SOC ve
    `V_oc`'tur; testler buna bakar.

#### M8 — kontrol katmanı

105. **Kontrol, kestirimden ideal sensörle izole edilir.** "Kontrolcüye
    gerçek durumu ver" seçeneği T16'yı ihlal eder ve mimariyi bozar.
    Gürültüsüz, gecikmesiz bir sensör takımı aynı bilgiyi verirken yığın
    hâlâ yalnızca veri yolunu görür. Yönelim için `Ahrs` sensörü eklendi
    -- gerçek araçlarda da bulunan bir modül, uydurma bir kanal değil.
106. **Derinlik ve irtifa halkaları kademelidir.** Konumdan doğrudan
    kuvvet değil, önce **hedef dikey hız** üretilir. İki kazanç: dikey hız
    sınırlanabilir (araç 0.2 m/s'den hızlı dalmasın; T23 bunu ölçer) ve
    hız halkasının kazançları hidrodinamik sönümden tahmin edilebilir.
107. **Kaldırma ileri beslemesi kontrolcünün içindedir ve kestirime
    dahildir.** `B − W ≈ ff + ki·I`. İlk yazımda yalnızca `−ki·I`
    döndürülüyordu; ileri besleme doğruyken integral sıfıra gittiği için
    kestirim de sıfır diyordu -- yani "net kaldırma yok". Doğru
    parçalanma: ileri besleme parametrelerin söylediği, integral
    **parametrelerin yanlış olduğu kadarı**. M5 hacimde %3 belirsizliğin
    B'de ±6.8 N ettiğini ölçtü; T28 bandın beş noktasında kestirimin
    gerçek değere 0.5 N içinde yakınsadığını gösteriyor.
108. **Yönelim halkaları ölçülen jiro hızını kullanır, açının türevini
    almaz.** Türev filtresi (`tau_d = 0.05` s) 0.8 m/s'te pitch'i ±9.4°
    genlikli kalıcı bir limit çevrimine sokuyordu ve kazancı artırmak
    **kötüleştiriyordu** (±15°, τ_M 20 N·m sınırında). Filtrenin ~5°'si ve
    iticinin 0.15 s gecikmesinin ~14°'si, kapalı döngü kazanç geçişinde
    (~6 rad/s) faz marjını tüketiyordu. Ölçülen hıza geçince çevrim her
    hızda tamamen kayboldu (0.000°). Jiro hem gecikmesiz hem türevden çok
    daha az gürültülüdür; `tau_d = 0` ise gerçek sensörle kullanılamaz.
    T27 bu mekanizmayı kasten geri getirerek testin boş olmadığını
    kanıtlar.
109. **Yönelim halkalarında integral yoktur**; `ki != 0` verilmesi hata
    verir. Referans 0'dır ve sabit moment bozucusu beklenmez (kaldırma
    merkezi ağırlık merkezinin üstünde). Sapma varsa kaynağı ağırlık
    dağılımıdır, integral değil.
110. **Anti-windup eksen başınadır ve eşiği bağıldır.** İlk yazımda tek
    küresel bayrak ve mutlak eşik (`‖artık‖ > 1e-6`) vardı. Sonuç:
    `freeze` oranı **1.000**, yani kapalı döngüdeki bütün integral
    terimleri baştan sona ölü. Derinlik yine tutuluyordu çünkü ileri
    besleme tam doğruydu; ileri beslemesi olmayan ileri hız halkası
    0.8 m/s hedefinde 0.651'de kaldı ve kerteriz hatası kapanmadı.
    `short_axes(rel_tol=1e-3, abs_floor=1e-2)` hem λ artığını eler hem de
    her halkayı yalnızca kendi eksenine bağlar. Eksen seçimi aktüatör
    grubuna göredir: pitch ve derinlik aynı dört dikey iticiyi paylaşır,
    o yüzden pitch doyduğunda Z'nin donması **doğrudur**.
111. **`yaw_kp = 4.0` ölçümden türetildi.** Araç yön olarak kararsızdır;
    doğrusallaştırma büyüme oranını `≈ 2.29·u − 0.137` 1/s verir (0.8
    m/s'te 1.69 1/s). Halka bant genişliği kararsız modun en az iki katı
    olmak zorundadır. İlk denemedeki 1.2 rad/s yetersizdi: kerteriz ±2.3°
    genlikli kalıcı salınımda kalıyordu.
112. **Doğrusallaştırma Euler açılarıyla, giriş doğrudan wrench ile.**
    Kuaterniyonun norm kısıtı `∂f/∂q`yi tekil yapar. Euler, θ = ±90°'de
    geçersizdir ve o durumda **hata verir**, sessizce yanlış `A`
    üretmez. Giriş wrench olduğundan doğrusal model dağıtımdan ve itici
    gecikmesinden bağımsız kalır.
113. **Denge artığı konum türevlerini içermez.** İleri seyirde `ṗ = R·v_b
    ≠ 0`'dır ve bu bir denge ihlali değil, serbest integratörün doğal
    davranışıdır. İlk yazımda 0.8 m/s'lik bir süzülme noktası "artık 0.8"
    diye raporlanıyor, denge bozukmuş gibi görünüyordu.
114. **Baskın kararsızlık pitch değil, yön kararsızlığıdır** (karar 42'nin
    düzeltilmesi ve genişletilmesi). 0.8 m/s'te iki kararsız mod var:
    `+1.692` (baskın bileşenler `r`, `yaw`, `v` -- weathercock) ve
    `0.121 ± 1.644j` (baskın bileşenler `q`, `pitch`, `w` -- karar 42'nin
    işaret ettiği pitch modu, salınımlı ve zayıf). Karar 42 pitch'i
    görmüştü ama daha güçlü olan yön modunu değil.
115. **Kritik hız 0.060 m/s** (yeni sonuç). Büyüme oranı `2.29·u − 0.137`
    olduğundan orijinden geçmez; kesişim dönme sönümünün payıdır. Tarama
    bunu bağımsız doğruluyor: 0.04 m/s'te hiç kararsız mod yok, 0.06'da
    +0.0028 1/s. Pratik anlamı: duraklama ve konum tutma kipi doğal olarak
    kararlıdır, kerteriz halkasının yüksek bant genişliğine yalnızca
    seyirde ihtiyaç vardır.
116. **Küçük sinyal penceresi gerçekten küçük olmalı.** Doğrusal modeli
    doğrusal olmayan koşuyla karşılaştırırken `v₀ = 1e-2` m/s ile ölçülen
    büyüme 1.86 1/s çıkıyor (modelden %10 fazla): mod o kadar güçlü
    kararsız ki bir saniyede ileri hızı düşürmeye başlıyor. `v₀ = 1e-6`
    ile yerel oran 1.6920'ye yakınsıyor ve `expm(A·t)·x₀` yörüngeyi üç
    anlamlı hanede izliyor. T26 artık büyüme oranı yerine **yörüngeyi**
    karşılaştırıyor; daha güçlü bir iddia.
117. **Faz marjı (−180°, 180°] aralığına sarılır.** `np.unwrap` fazı
    sürekli yapar ama dalı keyfidir; sarmazsanız 448° gibi anlamsız bir
    marj çıkar (ilk yazımda çıktı).
118. **Oturma süresi "bandın içinde kaldığı an"dır**, "ilk girdiği an"
    değil. Aşımla bir anlık geçiş de ikincisini sağlar ve oturmayı
    olduğundan iyi gösterir.
119. **Eksik ölçümde halka susar ve bildirir.** Altimetre menzil dışına
    çıkınca dikey halka son değeri sürdürmez; `ctrl.vertical_blind`
    kanalını kaldırır (karar 85'in kontrol tarafı). Derinlik ve irtifa
    referansı birlikte verilirse **irtifa kazanır**: zemine çarpmamak
    derinlik tutmaktan önemlidir ve bu seçim `ctrl.mode` ile kayda geçer.
120. **Altimetre eğik mesafe ölçer; dikeye çevirmek kestirimcinin
    işidir.** `h = r·cos(tilt)` yönelim bilgisi gerektirir, o yüzden
    sensör bunu yapamaz (karar 84'ün tamamlayıcısı).

#### M9 — hata durumlu Kalman filtresi (ESKF)

121. **Yönelim hatası yerel (gövde) çerçevede tutulur**, global değil.
     Solà'nın formülasyonu: `q = q̂ ⊗ δq(δθ)`, yani düzeltme sağdan
     çarpılır. Yerel seçim jiro gürültüsünü doğrudan `δθ` satırlarına
     yazmayı mümkün kılar (gürültü gövdede ölçülür) ve `F`'in yönelim
     bloğu `exp(−ω dt)` olur. Global seçimde aynı gürültü her adımda
     dönüştürülmek zorundaydı.

122. **Durum 15 boyutlu**: konum, yönelim hatası, hız, jiro bias'ı, ivme
     bias'ı. Ölçek faktörü ve eksen hizasızlığı dahil edilmedi; M6b'de
     sensör modeline konmuş olsalar da filtrede 24 duruma çıkmak
     gözlemlenebilirliği zayıflatır ve 60 saniyelik koşularda ayrışmaz.
     Modellenmemiş kalan kısım süreç gürültüsüne gider; T29 bunun
     dürüstlüğünü sınar.

123. **Kovaryans güncellemesi Joseph biçiminde**: `(I−KH)P(I−KH)ᵀ + KRKᵀ`.
     Kısa biçim (`P − KHP`) aritmetik olarak eşdeğerdir ama simetriyi ve
     pozitif tanımlılığı korumaz; 180 saniyelik koşuda binlerce
     güncelleme var.

124. **NIS kapısı her güncellemede açık** ve reddedilen ölçüm sayılır.
     Sessizce kabul etmek bir aykırı değerin filtreyi dağıtmasına yol
     açar; sessizce reddetmek ise sensörün bozulduğunu saklar. İkisi de
     kabul edilemez, o yüzden kapı var **ve** rapor var.

125. **Derinlik, DVL, manyetometre ve GNSS ayrı güncellemelerdir**,
     birleşik bir ölçüm vektörü değil. Her biri kendi hızında gelir
     (20/10/20/1 Hz) ve biri geçersizken diğerleri çalışmak zorunda.
     Ayrı güncelleme ayrıca her kanalın NIS'ini bağımsız raporlamayı
     mümkün kılıyor -- T29'un tanı gücü buradan geliyor.

126. **DVL güncellemesi yönelimi de düzeltir.** Ölçüm gövde çerçevesinde
     hız olduğu için `H_δθ = [R̂ᵀ v_n]×` sıfır değildir: NED hızı ile
     gövde hızı arasındaki tutarsızlık yönelim hatasını gösterir. Bunu
     ihmal etmek (yalnızca `H_δv = R̂ᵀ`) hızlı bir yaklaşımdır ama
     yönelim bilgisinin yarısını atar.

127. **Manyetometre ölçümü 2 serbestlik derecelidir, 3 değil.** Normalize
     edilmiş bir yön vektörü birim küre üzerindedir; `H = [m̂]×`
     matrisinin sıfır uzayı tam olarak `m̂`dir (alan ekseni etrafındaki
     dönüş manyetometreden görünmez). Üç bileşeni olduğu gibi vermek
     NIS ortalamasını 2.02'ye düşürüyordu (dof 3 beklenirken) ve filtre
     haksız yere "karamsar" damgası alıyordu. Artık ölçüm `tangent_basis`
     ile teğet düzleme yansıtılıyor: NIS 1.95, band [1.89, 2.12],
     **tutarlı**.

128. **σ/|m| < 1e-5 olan manyetometre beyanı reddedilir.** Alan vektörü
     "tutarlı herhangi bir birimde" kabul edildiği için (nT ya da T)
     σ'yı yanlış birimde vermek kolaydır ve sessizce felakete yol açar:
     nT cinsinden bir alana (47000) tesla cinsinden σ (5e-7) verdiğimde
     oran 1e-11 oldu, güncelleme katı bir kısıta dönüştü, kovaryansın
     yönelim bloğu sayısal olarak rank kaybetti (korelasyon matrisinin
     en küçük özdeğeri 2.7e-13, koşul sayısı 2e13) ve NEES 6.4e8'e
     çıktı. **Filtrenin kendisi doğruydu**; NEES de işini yaptı, aşırı
     güvenen bir beyanı yakaladı. Hata konfigürasyondaydı. Bu kadar
     sessiz bir tuzak açık bırakılmaz: `update_magnetometer` artık
     durup birim hatası olduğunu söylüyor.

129. **NEES, kovaryansın köşegeniyle ölçeklenerek (korelasyon biçiminde)
     hesaplanır.** `P`nin birim aralığı çok geniş: yatay konumda metre
     (σ 0.5), pitch hatasında 1e-4 rad mertebesi. Doğrudan `P⁻¹` almak
     çift duyarlıkta anlam kaybeder. Ölçekten arındırıp Cholesky ile
     çözmek aynı değeri verir ama koşul sayısını binlerce kat
     düşürür.

130. **NEES Monte Carlo protokolü: `x̂₀ ~ N(x₀, P₀)`.** Filtreyi gerçek
     durumda başlatmak NEES'i anlamsız kılar: başlangıç hatası sıfırken
     kovaryans σ_p = 0.5 m iddia eder ve filtre haksız yere "karamsar"
     görünür. Ölçüm: gerçek durumdan başlatınca NEES 11.1, band
     [13.5, 16.6] -> karamsar; `P₀`dan örnekleyince 14.4 -> **tutarlı**.
     Filtre ikisinde de aynıydı; yanlış olan testti.

131. **Her koşudan tek NEES örneği alınır** (son an), tek koşudan yüz
     örnek değil. Ardışık NEES örnekleri bağımsız değildir; bağımsız
     saymak χ² bandını haksız biçimde daraltır ve tutarsız bir filtreyi
     tutarlı gösterir. Karar 53'ün aynı mantığı.

132. **T29 her iki yönde de duyarlı olmak zorunda.** Beyan 10 kat
     küçültülünce NEES 146.1 (iyimser), 10 kat büyütülünce 7.5
     (karamsar), doğru beyanla 15.5 (band [11.4, 19.0]). Yalnızca
     "tutarlı" iddiasını sınayan bir test, hiçbir şeyi sınamayan bir
     testten ayrılamaz.

133. **Yaw jiro bias'ı manyetometreye bağlıdır, manevraya değil.**
     Şartname "manevrada yakınsar, hareketsizken yakınsamaz" diyordu;
     ölçüm daha ince: σ_bg,z / σ₀ hareketsiz+mag 0.052, manevralı+mag
     0.052, hareketsiz+mag yok **0.958**, manevralı+mag yok **0.639**.
     Roll/pitch bias'ı her durumda yakınsıyor (yerçekimi kaçağı
     ivmeölçer -> hız -> DVL zinciriyle görünür); yaw bias'ı kerteriz
     gözlenmeden ayrışmıyor, manevra tek başına kısmi bilgi veriyor.
     Test ölçüleni iddia ediyor, şartnamenin ifadesini değil.

134. **DVL'in değeri sürüklenmeyle ölçülür, mutlak RMSE ile değil.**
     Başlangıç durumu `P₀`dan örneklendiği için filtre 0.5 m
     mertebesinde sabit bir yatay kaymayla başlar ve GNSS olmadığı için
     o kaymayı asla düzeltemez: yatay konum dalgınken gözlemlenemez.
     İlk yazımda eşik mutlak RMSE'ye konmuştu ve test 0.548 m ölçüp
     düştü; kod haklıydı, o 0.5 m başlangıç kaymasının kendisiydi.
     Ölçüm (180 s, 0.6 m/s): DVL açık sürüklenme < 1 m, σ 0.5 -> 0.73 m;
     DVL kapalı sürüklenme > 100 m, σ 554 m.

135. **Filtrenin σ'sı gerçek hatayla aynı mertebede olmalı; "σ > hata"
     denemez.** Tek koşuda hatanın 1σ'yı aşması %32 olasılıkla
     beklenir ve DVL kapalı koşuda tam bu oldu (σ 256.7 m, hata
     276.7 m). Mertebe iddiası doğru olandır. Asıl mesele hatanın
     büyümesi değil, filtrenin bunu **bilmesi**: hatayı büyütüp
     belirsizliği küçük tutan filtre tehlikeli olandır.

136. **Dikey eksen yataydan bağımsız kaybolur.** DVL kilidi yokken
     yatay konum çöküyor ama derinlik σ'sı 0.05 m'nin altında kalıyor
     (basınç sensörü dikeyi bağımsız gözler). Bu ayrım görev tasarımı
     için belirleyici: DVL yoksa bile Oto İrtifa ve Oto Derinlik
     güvenilir, yalnızca konum tutma güvenilmez.

137. **M9b kod değişikliği gerektirmedi.** `EskfEstimator`,
     `DirectEstimator` ile aynı arayüzü sunduğu için `ControlAutonomy`
     ikisini de bilmeden kullanıyor; T32 bunu testle sabitliyor.
     Kestirim altında bozulma ölçüldü ve küçük: derinlik kalıcı hatası
     0.14 mm -> 1.1 mm, aşım 2.4 -> 2.5 cm, kerteriz hatası 0.0000° ->
     0.0403°, irtifa kalıcı hatası 0.6 -> 1.1 mm. Sürüklenme açısı
     kapalı formla uyuşmaya devam ediyor (20.55° vs 20.54°), yani hem
     kontrol hem kestirim bozulmamış.

#### M10 — güdüm, görev durum makinesi, saha, tespit vekili

138. **Görev bir güdüm nesnesidir, yeni bir otonomi değil.**
     `MissionGuidance`, `ControlAutonomy`'nin beklediği
     `step(t, estimate) -> ControlReference` arayüzünü sunuyor; kontrol
     ve dağıtım katmanı görevin varlığını bilmeden çalışmaya devam
     ediyor. `FixedReference` ile arasındaki fark çağıran için görünmez.
     Yeni bir otonomi sınıfı yazmak kontrol katmanını görevden haberdar
     etmek demekti.

139. **Bakış-mesafeli (lookahead) LOS yasası**, çevreleme (enclosure)
     yasası değil: `χ_d = π_p + atan(−e/Δ)`. Çevreleme yasası bakış
     mesafesinden küçük çapraz yol hatası gerektirir ve hata büyüdüğünde
     **tanımsız** kalır. Bakış-mesafeli biçim her hatada tanımlı ve
     büyük hatada komut en çok 90° sapar -- araç yola dik gider,
     yoldan uzaklaşmaz. Oransal bir yasa 90°'yi aşabilirdi.

140. **Sürüklenme açısı telafisi kestirimden okunur:** `ψ_d = χ_d − β`,
     `β = atan2(v, u)`. Yer üstü yolun yola oturması için kerteriz yol
     açısından sapmak zorundadır ve bu M3'ün akıntı modelinden
     kendiliğinden çıkar (karar 115'in güdüm karşılığı). Çok küçük ileri
     hızda (< 0.15 m/s) telafi uygulanmıyor: `atan2` orada gürültüye
     aşırı duyarlı.

141. **Ayak bitişi iki ölçütlüdür**: yakalama yarıçapına girmek **ya da**
     ayağı geçmiş olmak. Yalnızca yarıçap olsaydı akıntıda veya dar
     dönüşte nokta ıskalanır ve araç sonsuza kadar geri dönmeye
     çalışırdı.

142. **Yatay konum bilinmiyorsa yol takibi yapılmaz**, son kerteriz
     korunur. DVL kilidi yokken `p_xy is None` gelir; sessizce (0, 0)
     varsaymak aracı saha dışına götürür (karar 134'ün görev
     karşılığı).

143. **Dubins yolu uygulandı ama bu araçta kısıt neredeyse etkisiz.**
     `yaw_rate_limit = 0.8 rad/s` ve 0.6 m/s seyir hızıyla en küçük
     dönüş yarıçapı `R = u/r = 0.75 m`; 10 m'lik bir 90° dönüşte Dubins
     fazlalığı %15'in altında. Yine de uygulandı çünkü daha hızlı bir
     konfigürasyonda ya da dönüş sınırı düşürülürse kısıt etkinleşir --
     ama bugünkü araç için düz parçalar yeterli ve bu **belgelenmek
     zorunda**, yoksa Dubins'in bir şey kazandırdığı sanılır.

144. **Dubins kapalı formlarında LSL ve RSR işaretleri terstı.** Hata
     yalnızca **uç nokta denetimiyle** görünür oldu: örneklenen yol
     hedef x = −22.27 iken x = +6.12'de bitiyordu. "Yol düz çizgiden
     uzun" denetimi yanlış formüllerde de geçiyordu. Ders: bir yol
     üreticisini uzunlukla değil, vardığı yerle sınamak gerekir.

145. **Kare içi kararı Chebyshev (sonsuz norm) metriğiyle verilir.**
     Öklit uzaklığı köşelerde yanlış karar verir: 10 m kenarlı karede
     köşe merkezden 7.07 m uzaktır ama içeridedir.

146. **Sınır kararı histerezislidir**: girmek için `−h`, çıkmak için
     `+h`. Ölçüm: σ = 0.1 m gürültüyle sınırda 2000 örnekte histerezissiz
     karar 500'den fazla kez değişiyor, h = 0.25 m ile %5'inin altına
     düşüyor. Histerezis titremeyi **bitirmez**, 2.5σ'ya iter; sıfır
     beklemek yanlıştı ve test o iddiayla düştü.

147. **Yarım kenardan büyük histerezis reddedilir**: kareye girmek
     imkânsız olurdu ve bu sessizce bir zaman aşımı olarak görünürdü.

148. **Arama deseni biçme (lawnmower), yörünge değil.** İlk tasarım
     kare merkezi çevresinde dönen bir çokgendi ve işe yaramadı:
     yörüngede kerteriz teğetseldir, araç merkeze **hiç bakmaz** ve
     hedef 30°'lik görüş açısının dışında kalır. Ölçüm: iki kare
     fazının ikisi de 120 s zaman aşımına düştü, tespit onaylanmadı.
     Biçme deseni iki nedenle doğru olan: şeritler boyunca hedef
     pruvada kalır ve nesnenin gerçek konumu şartnamede yok (`TBD`),
     o yüzden aranan şey **kapsamadır**, belirli bir noktaya bakmak
     değil. Şerit sayısı `ceil` ile hesaplanır: `round` ile 9 m'ye 3
     şerit düşüyordu ve aralık istenen 4.0 m yerine 4.5 m oluyordu.

149. **Tespit bir orandır, olasılık değil:** `P = 1 − exp(−λ·Δt)`.
     Doğrudan "her adımda p olasılıkla tespit" dersek 1 kHz'de koşan
     bir simülasyon 50 Hz'de koşandan 20 kat hızlı tespit eder ve sonuç
     integrasyon adımına bağlı hale gelir. Oran biçiminde beklenen
     tespit süresi `1/λ`dır ve Δt'den bağımsızdır.

150. **Onay ölçütü "görüşte kalma", "ardışık isabet" değil.** İlk
     yazımda her kaçan Bernoulli denemesi sayacı sıfırlıyordu; adım
     başına olasılık 0.02 s'de yalnızca %1 olduğu için (oran 0.55/s)
     50 adım üst üste isabet beklemek pratikte imkânsızdı. Oran modeli
     doğruydu, onay ölçütü yanlıştı: gerçek bir takipçi de nesneyi her
     karede görmek zorunda değildir, görüş alanında tutmak zorundadır.

151. **Kare başına ayrı tespit takipçisi.** Tek takipçi paylaşıldığında
     `confirmed` kalıcı olduğu için Kare 2 fazı girildikten **0.02
     saniye sonra** tamamlanmış sayılıyordu: Kare 1'in tespiti Kare
     2'nin puanını veriyordu. İki kare bağımsız hedeflerdir.

152. **Kerteriz ağırlığı kosinüs biçimli.** Görüş açısı kenarında hem
     değer hem türev sıfırlanır, böylece kenarda titreyen bir kerteriz
     tespit oranını zıplatmaz.

153. **Kilitlenmezlik yapısal olarak kanıtlanır ve kanıt yalnızca zaman
     aşımı kenarlarını kullanır.** `verify_no_deadlock` nihai fazlardan
     geriye genişlik-öncelikli arama yapıyor; `guard` kenarlarına hiç
     bakmıyor, çünkü bir guard'ın "bir gün doğru olacağını" varsaymak
     kanıt değildir. Ölçüm: hazırlıktan nihaiye en çok 10 geçiş.

154. **Yapısal kanıt tek başına yetmez**: grafik doğru olabilir ama kod
     o grafiği uygulamayabilir. T34 her fazda zaman aşımını **gerçekten
     zorluyor** ve ayrıca 200 rastgele bağlamla 10 dakikalık koşum
     yapıp her koşunun nihai fazda bittiğini sınıyor.

155. **Zaman aşımı hedefleri ileriye gider**, geriye değil. Geriye dönen
     bir zaman aşımı (`dalış -> seyir -> dalış`) kilitlenmenin en kolay
     yolu; test bu kalıbı ayrıca reddediyor.

156. **Kare zaman aşımı görevi bitirmez, puan kaybıdır.** Araç yüzeye
     çıkıp sıradaki hedefe gider. Görevi erken bitirmek, kalan süreyle
     çarpılan `SP` puanını da sıfırlar.

157. **Toplam görev süresi dolunca iptale gidilir, varışa değil.** Kalan
     süre sıfırken varışa yönelmek puan getirmez (`SP` kalan süreyle
     çarpılır) ve aracın nerede olduğunu belirsizleştirir.

158. **İptalde de yüzeye çıkılır.** Araç bulunabilir olmak zorunda; iptal
     referansı yüzey referansının aynısı.

159. **Saha ölçüleri `TBD — şartname` ile işaretli ve rapor bunu basar**
     (`FieldGeometry.unknown_values`). Tahmin edilmiş bir sayının
     ölçülmüş gibi rapora girmesi, SIM_SPEC_2 §8.7'deki en büyük hatanın
     küçük ölçekli örneğidir.

160. **Tespit hedefi karenin merkezinde varsayılır.** Gerçek nesne
     konumu şartnamede yok; merkez en az bilgi içeren seçimdir ve biçme
     deseni merkezi pruvada geçer. Desenin kapsaması merkeze özel değil,
     yani konum açıklandığında yalnızca bu varsayım değişir.

#### M13 — performans, paralel koşu, gerçek zamanlı kip

161. **Toplu türev referansın yerine geçmez, karşılığıdır.** Doğruluğu
     `Simulator.derivative`a karşı ölçülür (T42: 300 rastgele durumda
     bağıl fark **1.4e-13**, mutlak 1.4e-14; eşik 1e-12). Fark sıfır
     değil ve olmamalı: toplu yol `τ @ M⁻¹ᵀ`, tekil yol `M⁻¹ @ τ`
     hesaplıyor -- matematiksel olarak aynı, kayan noktada son bitlerde
     ayrışır. Referans tanım hâlâ `Simulator`.

162. **Toplama sırası referansla aynı tutuldu** (hidrostatik, sönüm,
     C_RB, C_A, akıntı ivmesi, iticiler). Kayan nokta toplaması
     birleşmeli olmadığı için sıra sonucun son bitlerini belirler;
     sırayı değiştirmek farkı 1e-13'ten büyütürdü.

163. **Ölçülen hızlanma: N = 300 türevde 115 kat.** 200 örneklik bir
     parametre kampanyası tek çekirdekte 12 saatten dakikalara düşüyor;
     M11 bununla yapılabilir hale geliyor. Testteki eşik 20 kat, 115
     değil: ölçüm makineye bağlı ve test makineden bağımsız olmak
     zorunda.

164. **Hızlanma yalnızca fiziği kapsar.** Kapalı döngü (sensör +
     kestirim + kontrol) vektörize **edilmedi**; görev kampanyaları
     tohum başına Python yükünü ödemeye devam ediyor. Onlar için doğru
     araç süreç düzeyinde paralellik (T43). Bu sınır açıkça
     yazılmalıydı, yoksa 115 katın her şeye uygulandığı sanılır.

165. **Toplu yol tanımadığı kuvvet kaynağını reddeder.**
     `tests/test_extensibility.py` özel bir `τ_ext` kaynağının `uwsim`
     içinde tek satır değiştirmeden takılabildiğini kanıtlıyor; toplu
     yol onu hesaplayamaz. Sessizce düşürmek kampanya sonuçlarını
     kimsenin farketmeyeceği biçimde yanlış yapardı. Red, o
     genişletilebilirlik sözleşmesinin korunma biçimi.

166. **Paralel işçilere durum nesnesi değil tarif gönderilir.** Her işçi
     konfigürasyonu kendisi yükler, RNG'sini kendi tohumundan türetir ve
     hiçbir şey paylaşmaz. Sonuç işçi sayısından, işçi sırasından ve
     platformdan bağımsız; Windows'un `spawn` yöntemi bir sorun değil,
     gereklilik oluyor. Ayrıca tarif bütünüyle veriyse koşu başka bir
     makinede birebir tekrar edilebilir.

167. **T43 `array_equal` kullanır, `allclose` değil.** Determinizm kuralı
     (SIM_SPEC 2.3) yaklaşık eşitlik değil **birebir** eşitlik ister;
     test tek bitlik bir farkı (`np.nextafter`) yakalayabildiğini
     ayrıca kanıtlıyor.

168. **Sonuçlar girdi sırasıyla döner**, tamamlanma sırasıyla değil.
     Havuz tamamlanma sırasıyla döndürse aynı küme farklı sırada gelir
     ve "bit düzeyinde aynı" iddiası anlamını yitirirdi.

169. **Tanınmayan bir parametre üzerine yazması hata verir.** Sessizce
     yok saymak kampanyanın aslında hiçbir şeyi değiştirmediğini
     saklardı: bütün koşular aynı çıkar ve duyarlılık sıfır görünür.

170. **Gerçek zamanlı kip geri kalmayı gizlemez**: aşım sayılır, en
     büyük gecikme raporlanır, `feasible` yalnızca hiç aşım yoksa
     doğrudur. Gerçek zamanlı olduğunu söyleyip sessizce yavaş koşan bir
     simülatör, zamanlamaya dayanan her sonucu bozar.

171. **Köprü arayüzü yalnızca ad eşlemesi ve zamanlamadır.** ROS 2 topic
     adları ve ArduSub MAVLink mesaj eşlemesi tanımlı, ama hiçbir ROS
     ya da MAVLink paketi içe aktarılmıyor ve test bunu dosya
     içeriğinden denetliyor (SIM_SPEC 0.8: çekirdek ROS'a bağımlı
     kalmaz). Bu bir HIL altyapısı **değildir**.

172. **Bilinmeyen kanal köprüde hata verir.** Sessizce bir topic adı
     uydurmak, köprünün bir şey yayınladığı ama kimsenin dinlemediği
     bir duruma yol açar.

173. **Köprü bildiriminin her satırı `source: "sim"` taşır** (şartname
     madde 7.3.1, 7.3.2.3). Asıl savunma `uwsim`i yarışma yazılımına hiç
     sokmamaktır; bu etiket yanlışlıkla karışmayı **görünür** yapar.

#### M11 — puanlama ve Monte Carlo kampanyası

174. **Puan koşudan ölçülür, durum makinesinin iddiasından değil.**
     Durum makinesi "Kare 1 tamamlandı" diyebilir ama yüzeye kare
     **dışında** çıkmış olabilir. `score_run` yörüngeye bakıyor: o
     karenin içindeyken yüzeye çıkılmış mı.

175. **Varış puanı dönüşe verilir, başlangıçta bulunmaya değil.** Saha
     konfigürasyonunda varış noktası kalkış noktasıyla aynı (0, 0)
     olduğu için araç `t = 0`'da zaten varış yarıçapında ve yüzeyde:
     ilk yazımda 150 saniyelik bir koşu Kare 2'ye hiç gitmeden varış
     puanını (30 puan, en büyük tek kalem) alıyordu. Ölçüt tamamen
     yörüngeden okunuyor: araç varış yarıçapından **çıkmış** olmak
     zorunda, sonra geri dönmeli. Durum makinesinin fazına bakmak daha
     kolaydı ama "tamamlandı" iddiası puanlamanın girdisi olmamalı.

176. **Puan dağılımı bir çıkarımdır, alıntı değil.** Şartname toplamı
     (100 GP, maç başına 220) veriyor; hangi kalemin hangi puanı aldığı
     HANDOVER §1'deki görev tarifinden çıkarıldı ve her kalem
     `TBD — şartname` ile işaretli. İşaretlemezsek çıkarım ölçüm gibi
     rapora girer (karar 159'un puanlama karşılığı).

177. **Kalan süre negatifse sıfıra kırpılır.** Kırpmamak negatif puan
     üretirdi ve bu şartnamede yok. Bonus süre çarpanına tabi değil:
     çarpan yalnızca GP'ye uygulanıyor.

178. **Kampanyanın asıl çıktısı kalem kazanma oranları.** "Ortalama 42
     puan" bilgisi hangi kalemin kaçırıldığını söylemez; o yüzden
     dağılım her kalemin oranını ayrıca raporluyor. Hangi parametrenin
     hangi kalemi düşürdüğü ancak böyle görünür.

179. **Görev koşumu kampanyaya enjekte edilir.** `run_score_campaign`
     bir `runner` çağrılabiliri alıyor; kampanya modülü simülatörü,
     sensörleri ya da otonomiyi bilmiyor. Böylece aynı kampanya kodu
     hem gerçek koşuyla hem de sentetik bir koşucuyla sınanabiliyor --
     gerçek görev koşusu ~80 saniye duvar saati, 32 örneklik bir
     kampanya testte 40 dakika sürerdi. Gerçek koşucuyla uçtan uca
     bağlantı ayrı bir testle (tek koşu, kısaltılmış süre) sabitlendi.

180. **Parametre örneklemesi koşu tohumundan ayrı tutulur.** İkisini
     aynı tohuma bağlamak, koşu tohumunu değiştirmeden aynı parametre
     örneğini tekrar kullanmayı imkânsız yapardı.

181. **Puan eşiklidir ve bu onu yörünge metriklerinden niteliksel
     olarak ayırır.** M5'in duyarlılığı yörünge üzerindeydi (yol,
     derinlik sapması). Bir parametre yörüngeyi çok değiştirip puanı
     hiç değiştirmeyebilir (araç yine kareye varır) ya da tersine,
     küçük bir etkisi eşiği geçirip 20 puan kaybettirebilir. Kesikli
     etki korelasyonda görünmez ama aralıkta görünür; o yüzden σ,
     aralık ve korelasyon **birlikte** raporlanıyor.

182. **Sıralama, `1/√(2(n−1))` hatasının içinde ayırt edilemiyorsa öyle
     söylenir.** `ranking_is_resolvable` iki σ'nın bu hatadan az
     ayrıştığını görürse rapor o satıra "sıradakiyle ayırt edilemez"
     yazıyor. Karar 53'te bir bulgu bu sayı basılmadığı için
     yanlışlıkla kaydedilip geri alındı. n = 32 ile hata ±%12.7,
     n = 8 ile ±%26.7; ikinci sayıyla hiçbir sıralama savunulamaz ve
     kampanya bunu kendi raporuna not olarak basıyor.

183. **Boş dağılım NaN döner, sıfır değil.** Sıfır "puan alınmadı"
     demektir; hiç koşu olmaması başka bir şeydir.

#### M12 — bozucular ve ortam derinliği

184. **Kablo çözücüsü analitik katenere *oturtma* değil, ayrık kuvvet
     dengesidir.** Gerilim özyinelemesi `T_{i+1} = T_i − f_i` uçtan uca
     yürütülüyor; düğüm yönleri gerilim yönünden çıkıyor (ip moment
     taşımaz, gerilim eksene teğet). İki bilinmeyen (`T_0` vektörü) iki
     uç nokta kısıtıyla Newton'la çözülüyor. Katener formülü kuruluma
     **hiç girmiyor**, yalnızca karşılaştırmada çıkıyor; yoksa T39
     döngüsel olurdu.

185. **Yakınsama ikinci mertebeden ve test mertebeyi de sınıyor.**
     Ölçüm (50 m kablo, 40 m açıklık, analitik sarkma 13.2719 m):
     n = 10 -> 7.1e-2 m, 20 -> 1.8e-2, 40 -> 4.4e-3, 80 -> 1.1e-3,
     160 -> 2.8e-4. Eleman boyu yarıya inince hata **dörde** bölünüyor.
     Yalnızca "yakınsıyor" demek yetmez: birinci mertebe bir
     ayrıklaştırma hatasına, üçüncü mertebe şans eseri bir iptale
     işaret ederdi.

186. **Katenerde `w` batmış ağırlıktır, havadaki değil.** 8 mm çaplı,
     0.09 kg/m kablo havada 0.883 N/m, suda 0.378 N/m -- 2.3 kat fark.
     Karıştırmak gerilimi ve sarkmayı aynı oranda yanlış verir.

187. **Kablo boyu açıklıktan kısaysa gergin çözüm yok ve bu bildirilir.**
     Gevşek bir kabloyu gergin gibi çözmek sessizce yanlış bir gerilim
     üretirdi.

188. **Sürükleme yalnızca eksene dik bileşene uygulanır.** Teğetsel
     sürükleme silindirde yaklaşık %2; ihmal edildi ve modelin yazılı
     sınırı oldu. Dinamik kablo (dalga, salınım, gerginlik dalgası)
     modellenmiyor: bu **durağan** bir modeldir.

189. **Kablo `ForceSource` olarak takılır**, çekirdekte tek satır
     değiştirmeden (`tests/test_extensibility.py` sözleşmesi) ve kuvvet
     dökümünde kendi adıyla görünür. Toplu yol onu reddediyor (karar
     165): sessizce düşürmek, kablolu bir kampanyayı kablosuz koşup
     sonucu kablolu diye raporlamak olurdu.

190. **Eğimli zemin için koni mesafesi de kapalı formla çözülür.**
     `r = h_dik / cos(max(φ − α, 0))`, `φ` eksen ile zemin normali
     arasındaki açı. Taban sınıfının **taramalı** uygulaması bir
     yaklaşımdır ve bu kapalı formdan 1.7e-4 bağıl farkla ayrılıyordu;
     o fark eğimi sıfırlayınca düz zemine **birebir** indirgeme
     iddiasını bozuyordu (T40 bunu yakaladı). Girintili (çok değerli)
     zeminler için tarama hâlâ doğru araç; düzlem için değil.

191. **Eğimli zeminde en yakın nokta dikey altta değildir.** 0.3 eğimde
     (16.7°) 10 m dikey mesafe, 15° yarı açılı huzmeyle 9.578 m
     okunuyor -- tam olarak `h/√(1+s²)`. Dikey mesafeyi okumak irtifayı
     sistematik olarak **fazla** gösterir ve Oto İrtifa'yı zemine
     yaklaştırır.

192. **Akıntı profili `env.extra`da taşınır ve yokluğunda eski yol
     çalışır.** Yeni bir dal değil, **aynı** dal: `current_at` profil
     yoksa `env.current_n`'i kopyalamadan döndürüyor, yani akıntısız
     koşular tek bir ek işlem bile ödemiyor. T41 iki yolun kuvvet
     dökümünü ve yörüngesini `array_equal` ile karşılaştırıyor.

193. **Gust çarpımsaldır, toplamsal değil.** Akıntı yön değiştirmeden
     şiddet değiştirir; toplamsal bir gust **sıfır akıntıda bile**
     akıntı üretirdi. Genlik [0, 1) ile sınırlı: 1 ve üstü akıntıyı
     ters çevirir.

194. **Kayma profilinde ekstrapolasyon yok.** Tablo dışında uçlara
     kırpılıyor -- M3'ün batmış hacim tablosunda da reddedilen şey
     (karar 30'un karşılığı).

#### Küçük işler

195. **Lognormal örnekleme eklendi** (`distribution: normal | lognormal |
     uniform`), karar 66'nın kapanışı. `sigma_pct: 50` taşıyan sönüm
     parametrelerinde normalden çekilen örneklerin **%2.26'sı** negatife
     düşüp kırpılıyordu; kırpma dağılımı yanlı yapıyor ve ortalamayı
     nominalin üstüne itiyor. Lognormal'de örnekler yapısal olarak
     pozitif ve kırpma hiç devreye girmiyor.

196. **Lognormal'de medyan nominalde tutulur, ortalama değil.**
     Ortalamayı nominalde tutmak medyanı aşağı kaydırırdı; parametrenin
     "nominal değeri" tipik değer anlamında kullanıldığı için medyan
     doğru olan.

197. **Lognormal σ formülü düzeltildi.** İlk yazımda yaygın olarak
     görülen `σ_log = √(ln(1 + r²))` kullanıldı; o formül yayılımı
     **medyana** göre verir, gerçek standart sapmaya göre değil. Ölçüm:
     `sigma_pct = 50` beyan edilen bir parametrede örnek standart
     sapması 55.98 çıkıyordu, yani beyan edilen belirsizlik %12 fazla
     uygulanıyordu. Doğru çözüm `std/medyan = √(v² − v)` denkleminden
     `v = (1 + √(1+4r²))/2`, `σ_log = √(ln v)`; ölçülen std artık
     beyanla örtüşüyor (10 -> 9.98, 30 -> 29.93, 50 -> 49.88). Beyan ile
     uygulanan arasındaki sessiz fark, bu projenin kabul etmediği şey.

198. **Tanınmayan dağılım adı hata verir**, sessizce normale düşmez.
     Lognormal `range` ile birlikte kullanılamaz (biri düzgün dağılım
     sınırı, öteki sigma tabanlı) ve nominali kesin pozitif olmayan
     parametrede tanımsızdır.

#### Üretim görev yolu (M10-M11'in kapanışı)

199. **Filtre konfigürasyonu sensör dosyasından türetilir**
     (`eskf_config_from_sensors`). İki yerde ayrı ayrı yazılan bir sayı
     zamanla ayrışır ve ayrıştığı an filtre sessizce tutarsız olur; T29
     tam bunu sınıyor. Başlangıç kovaryansı (`p0_*`) sensörden
     **okunamaz**: o, ilk konumun ne kadar iyi bilindiğine dair bir
     iddiadır ve koşuyu kuran kişiye aittir.

200. **DVL'nin kol kolu filtreye bağlanmak zorunda.** Sensör gövde
     merkezinde değilse ölçtüğü hız `v_b + ω × r_dvl`. Dosyada beyan
     edilen 0.15 m, 0.8 rad/s dönüşte 0.12 m/s fark yapıyor ve ölçüm
     σ'sı 0.0098 m/s olduğu için bu **12σ** demek. Üretim koşusunda bu
     bağlanmamıştı. Bağlandıktan sonra red oranı %85.8'den %84.9'a
     indi: **kol kolu tek başına ana neden değil** (bkz. karar 202).

201. **Kapıda reddedilen güncelleme sayısı raporlanır**
     (`nav.n_rejected`). Her DVL güncellemesini reddeden bir filtre,
     kanallarda DVL'si hiç olmayan bir filtreyle **birebir aynı**
     görünüyordu. Sayaç olmadan kusur sessiz kalıyor; bu kusur zaten
     yalnızca elle enstrümantasyonla bulundu.

202. **Beyan edilmiş ama kompanze edilmeyen sistematik hata ölçüm
     kovaryansına girer** (`extra_sigma`, `σ_eff = √(σ_beyaz² + σ_ek²)`).
     Sensör dosyası 300 nT hard-iron, 50 Pa derinlik sapması ve itici
     akımı kuplajı beyan ederken filtreye "manyetometre 6.7 nT'ye kadar
     iyi" demek, beyan ile uygulanan arasında bir ayrışmadır -- karar
     128'deki birim tuzağıyla aynı aile. Sapma baskın bir artık NIS
     kapısını aşar, kapı reddeder, reddetme sürüklenmeyi büyütür ve
     filtre kilitlenir. **Ölçüm (üretim yolu, 600 s):** red oranı DVL
     %85, derinlik %30, manyetometre %26; yatay konum hatası 210
     saniyede 104 m; görev 178. saniyede saha sınırı dışına çıkıp
     iptale gidiyor; puan 30/100.

     Bu bir iyileştirme değil **dürüstlük düzeltmesidir ve tam çözüm de
     değildir**: sapmayı beyaz gürültü gibi saymak kısa vadede iyimser
     (sapma ilintili, gürültü değil), uzun vadede karamsar (sapma
     kestirilebilirdi). Doğru çözüm sapmaları duruma eklemek; o filtreyi
     büyütür ve ayrı bir iştir.

     **Düzeltmeden sonra ölçülen (aynı 600 s koşu):** red oranı
     derinlik **%0.0**, DVL **%0.2**, manyetometre **%0.0**; yatay
     konum hatası **0.55 m**; görev **370.66 s**'de tamamlanıyor,
     218.8 s kalıyor, GP **100/100**, SP **36.47**. Test takımının
     elle kurulmuş tutarlı sensörleriyle alınan sonuçtan (397.62 s,
     SP 33.67) **daha iyi**, çünkü kapı artık hiçbir kanalı dışlamıyor.

     Kapı kapatılmadı, yalnızca doğru beslendi: eşiğin kendisi (30)
     değişmedi ve gerçek aykırı değerleri reddetmeye devam ediyor.

203. **Derinlik sensörünün kol kolu da filtrede yok.** Dosya sensörü
     0.1 m önde beyan ediyor; 10° pitch'te 1.7 cm fark eder ve beyaz
     gürültü σ'sı 0.89 cm olduğu için bu 2σ. DVL'nin kol koluyla aynı
     aile; karar 202'nin `extra_sigma` yolu bunu da kapatıyor ama
     **doğru çözüm H matrisine yönelimi katmaktır**, çünkü terim
     ölçülebilir, rastgele değil.

204. **Sapma varsayımları tahmin değil ölçüm.** `extra_sigma`
     hesabındaki eğim, ivme ve itki değerleri 150 saniyelik bir görev
     koşusundan okundu: eğim p95 4.51° (rms 1.48°, maks 6.21°), ivme
     p95 0.299 m/s² (rms 0.185), itki |X| rms 13.1 N / |Z| rms 14.9 N.
     **p95 kullanılıyor**, çünkü σ terimi *çoğu zaman* kapsamak
     zorunda: rms yarı zaman yetersiz kalır, maksimum her zaman
     gereğinden karamsar olur.

205. **Beyan edilmemiş sapma için kanal hiç görünmez.** Sıfır eklemek
     de bir iddiadır ("bu sensörün sapması yok"); dosya öyle demiyorsa
     kod da dememeli. Aynı gerekçeyle beyan edilmemiş IMU gürültüsü
     hata veriyor: sıfır kabul etmek filtreye "IMU kusursuz" demek
     olurdu ve kovaryans hiç büyümezdi.

206. **Üretim yolu için ayrı test dosyası var**
     (`tests/test_production_mission.py`). Kabul testleri kendi
     tutarlı sensör takımını elle kuruyor ve bu doğru -- T29 beyan ile
     gerçeğin eşleşmesini sınarken ikisini de elinde tutmak zorunda --
     ama o yüzden **hiçbiri konfigürasyon dosyalarından koşan yolu
     görmüyordu**. Kusur orada yaşıyordu. Ders testten daha genel:
     test altyapısından çağrılabilen ama kullanıcının çağıramadığı bir
     yetenek, pratikte olmayan bir yetenektir.

207. **Testin boş olmadığı kilitlenme yeniden üretilerek gösterilir.**
     `extra_sigma` boşaltılınca DVL red oranı %30'un üstüne çıkıyor ve
     yatay sürüklenme 10 m'yi geçiyor; test bunu şart koşuyor. Eşik
     %5 seçildi: reddetmeyi tamamen yasaklamak kapıyı anlamsız yapardı,
     bir kanalın **sistematik** olarak dışlanması ise kusurdur.

208. **Yatay hata bütçesinin tamamı manyetometre kalibrasyonunda.**
     "Yatay hatayı nasıl azaltırız" sorusu dört seçenek ölçülerek
     cevaplandı (tam 600 s görev, aynı tohum):

     | değişiklik | yatay hata (son / maks / ort) | yaw rms |
     |---|---|---|
     | taban (dosyadaki beyanlar) | 0.552 / 0.578 / 0.439 m | 0.337° |
     | manyetometre kalibre | **0.045 / 0.061 / 0.031 m** | **0.069°** |
     | derinlik sensörü merkezde + kalibre | 0.561 / 0.589 / 0.447 m | 0.331° |
     | ikisi birlikte | 0.040 / 0.065 / 0.029 m | 0.068° |

     Manyetometre kalibrasyonu yatay hatayı **12 kat**, kerteriz hatasını
     5 kat azaltıyor. Mekanizma zincir hâlinde: 390 nT kompanze edilmemiş
     hard-iron -> 0.34° kerteriz hatası -> ölü hesapta yatay sürüklenme.
     Derinlik sensörünün kol kolu ve kalibrasyon artığı yatay hataya
     **hiç** dokunmuyor (0.552 -> 0.561, gürültü içinde): o terim dikey.

209. **GPS yatay hatayı azaltmıyor, belirsizliği azaltıyor.** Yüzeye
     çıkışlarda GPS bağlandığında nihai hata 0.552 -> 0.400 m iyileşirken
     **maksimum hata kötüleşiyor** (0.578 -> 1.572 m) ve ortalama da
     (0.439 -> 0.537 m). Nedeni dosyada yazılı: GPS 1.0 m beyaz + 1.5 m
     ilintili hata beyan ediyor, yani bu DVL'nin 6 dakikalık ölü
     hesabından **daha kötü**; düzeltme estimasyonu gürültülü ölçüme
     doğru çekiyor. Kazanç başka yerde ve gerçek: `σ_p` 1.428 -> 0.262 m,
     yani filtre nerede olduğunu **biliyor**. Görev kararı σ'ya baktığı
     için bu değersiz değil, ama "GPS hatayı azaltır" cümlesi bu
     konfigürasyonda yanlış. RTK sınıfı bir alıcı işareti çevirir.

210. **Kalibrasyon mu kestirim mi: ikisi de doğru, maliyetleri farklı.**
     Karar 208'in sonucuna iki yoldan varılır. (a) Göreve çıkmadan
     manyetometreyi kalibre etmek: kod değişikliği yok, ölçülen kazanç
     12 kat, ama her donanım değişikliğinde tekrarlanmak zorunda ve
     sürüklenmeyi takip etmiyor. (b) Hard-iron'ı filtrenin durumuna
     eklemek (15 -> 18 durum): kalibrasyon ritüeli gerekmez ve sürüklenme
     de takip edilir, ama filtre büyür ve gözlemlenebilirliği manevraya
     bağlıdır. Şu an (a) belgelenmiş durumda, (b) yapılmadı.

#### Hard-iron: kestirim mi kalibrasyon mu (ölçüldü)

211. **Hard-iron sapması tercihe bağlı olarak duruma eklenebilir**
     (`estimate_mag_bias`, 15 -> 18 durum). Kapalıyken filtre birebir
     eski davranışı sürdürüyor; T29'un bütün ölçümleri o yola ait ve
     geçerli kalıyor. Hata durumu boyu artık konfigürasyondan okunuyor
     (`config.n_error`), sabitten değil.

212. **Sapma kestirilirken manyetometre ölçümü normalize edilmez ve 3
     serbestlik derecelidir.** Karar 91 ölçümü 2 dof ilan etmişti, çünkü
     vektörün boyu yönelim hakkında bilgi taşımıyor. Sapma duruma
     girdiğinde durum tersine döner: boyu bozan şey **tam olarak**
     sapmadır, dolayısıyla boy artık `b_m` hakkında bilgi taşır. 2
     dof'ta kalmak, sapmanın gözlemlenebilir olduğu yönü atmak olurdu.
     Gözlemlenebilirlik dönmeye bağlı: araç yöneldikçe `Rᵀ·m_n` bir koni
     tarar, `b_m` gövdede sabit kalır.

213. **Kestirim tuttu ve ölçüldü.** Filtre sapmayı
     `[352.1, −154.4, 208.4]` nT olarak buldu; gerçek statik hard-iron
     `[300, −150, 200]` ve üstüne itici akımı kuplajı (itki |X| rms
     13.1 N, |Z| rms 14.9 N ile yaklaşık `[+26, +13, −22]` nT) var.
     Yani fazlalık `[+52, −4, +8]` kuplajın soğurulmuş kısmı.

214. **Kalibrasyon kestirimden iyi, ikisi birlikte ikisinden de kötü.**
     Tam 600 s görev, aynı tohum:

     | seçenek | yatay hata (son / maks / ort) | yaw rms |
     |---|---|---|
     | taban | 0.552 / 0.578 / 0.439 m | 0.337° |
     | yüzeyde GPS | 0.400 / 1.572 / 0.537 m | 0.337° |
     | hard-iron kestirimi (kod) | 0.141 / 0.183 / 0.105 m | 0.115° |
     | **manyetometre kalibre (tezgah)** | **0.111 / 0.156 / 0.091 m** | **0.081°** |
     | kalibre + kestirim | 0.143 / 0.185 / 0.106 m | 0.113° |
     | kalibre **ve** kuplaj giderilmiş | 0.045 / 0.061 / 0.031 m | 0.069° |

     **Kestirim kalibrasyonun yerine geçer, yanına gelmez.** Kalibre bir
     sensörde kestirimi açmak sonucu *kötüleştiriyor* (0.111 -> 0.143):
     filtre hâlâ 52 nT'lik bir sapma kestirmeye çalışıyor (kuplajı
     soğuruyor) ve ihtiyaç duyulmayan bir durumu eklemek doğruluktan
     yiyor. Gereksiz durum bedava değildir.

215. **Kalibrasyondan sonra kalan hatanın %60'ı itici akımı kuplajı.**
     Yalnızca hard-iron sıfırlanınca 0.111 m, kuplaj da sıfırlanınca
     0.045 m. Bu bir **donanım önerisidir**: manyetometreyi itici güç
     kablolarından uzaklaştırmak ya da besleme çiftlerini burmak,
     yazılımla elde edilebilecek her şeyden daha fazla kazandırıyor.
     Simülasyonun donanım tasarımına söyleyecek sözü olduğu nokta burası.

216. **Dönme yokken sapmanın yalnızca radyal bileşeni gözlemlenebilir ve
     bu karar 212'nin tam gerekçesidir.** `b_m` bloğunun kovaryansının
     özdeğerlerinin kökü dururken 0.004 / 0.944 / 0.950 çıkıyor: bir yön
     çözülüyor, iki yön çözülmüyor. Çözülen yön tam olarak gövdedeki alan
     doğrultusu -- hizalanma `|cos| = 0.999993`. Yani dönme olmadan
     bilinebilen tek şey vektörün **boyu**, ki 2 dof'lu normalize
     formülasyonun attığı bilgi tam olarak odur. Radyal bileşen 1 nT
     hassasiyetle bulunuyor (323.5'e karşı 322.6 nT), teğet düzlemdeki
     hata 180 nT kalıyor. Dönerken (0.3 rad/s yaw, 60 s) üç yön de
     çözülüyor: `σ/σ₀` 0.008 / 0.007 / 0.005 ve kestirim
     `[300.8, −150.5, 200.9]`.

     Bu, gözlemlenebilirliğin varsayılmadığının da kanıtı: filtre hangi
     yönü bilmediğini kovaryansında söylüyor ve test o yapıyı sınıyor,
     yalnızca "sapma bulundu" demiyor.

#### M12'nin kalan parçası: dalga (T44-T46)

217. **Dalga modeli Airy (birinci mertebe), uzun sırtlı ve sonlu su
     derinliğinde.** SIM_SPEC_2 §5.2 kapsamı "yalnızca yüzeye yakın,
     doğrusal dalga teorisi" olarak sınırlamıştı; sınır bir yere kadar
     doğru çıktı ve bir yerde **yanlış** çıktı. "Yüzeye yakın"
     kısıtlaması bırakıldı, çünkü ölçüm onun yanlış olduğunu gösteriyor:
     6 s periyotlu ölü denizde 5 m derinlikte yörüngesel hız seyir
     hızının %25.7'si. Sonlu derinlik formu (`cosh(k(d−z))/sinh(kd)`)
     bu yüzden kullanılıyor; derin su formu (`exp(−kz)`) yalnızca
     `k·d > 30` iken, hem gereksiz olduğu hem de `cosh` taşacağı için.

     Modellenmeyenler açıkça: yönsel yayılma (deniz tek yönlü),
     ikinci mertebe terimler (Stokes sürüklenmesi, set-down, kırılma),
     dalga-akıntı etkileşimi. Stokes sürüklenmesi ölçüldü ve önemsiz
     (10 s'de 0.07-0.23 m); T44 yörüngelerin kapalı olduğunu sınayarak
     bu kapsam kararını sabitliyor.

218. **Düzenli dalga, düzensiz denizin bir özel hâlidir; iki uygulama
     yok.** `AiryWaves` dizi tabanlıdır ve N = 1 düzenli dalgayı verir.
     Bu, karar 180'in (üniform akıntı `ShearCurrent`in özel hâli)
     aynısıdır ve aynı gerekçeyle: iki ayrı kod yolu, ikisinden birinin
     sessizce ayrışması demektir.

     Spektrum ayrıklaştırmasında iki seçim ölçüldü ve kaydedildi:

     * **Genlikler Hs'yi birebir koruyacak şekilde ölçeklenir.** Sonlu
       frekans penceresi (`0.4-3.5·wp`) kuyruk enerjisini dışarıda
       bırakır; ölçeklemeden `Hs = 0.5 m` beyan edip 0.47 m koşmak
       olurdu. Beyan ile gerçeğin eşleşmesi karar 202'nin kuralı.
       T44 bunu iki yerden sınıyor: bileşenlerden (`4·sqrt(m0)`) ve
       1200 s'lik yüzey zaman serisinin değişintisinden (%5 içinde).
     * **Frekanslar banda göre titretilir.** Eşit aralıklı frekanslar
       deniz durumunu `2·pi/dw` saniyede tekrar ettirir: 24 bileşen ve
       4 s tepe periyoduyla ~27 s, yani 600 s'lik bir görev aynı dalga
       trenini 20 kere görür. Titretme tohumdan çekilir, dolayısıyla
       determinizm kaybedilmez (T44 aynı tohumun aynı alanı verdiğini
       sınıyor).

219. **Dalga kuvveti ortam dosyasından kendiliğinden devreye girer.**
     Kablo (karar 184) elle takılan bir `tau_ext` kaynağıdır; dalga
     değildir. Fark şu: dalga aynı zamanda **sensörlerin** gördüğü bir
     şey ve onlar ortamı doğrudan okuyor. Kuvvetin elle takılmasını
     beklemek, dalgalı bir denizde basınç sensörü sallanan ama dalganın
     itmediği bir araç üretirdi -- sessiz ve yanıltıcı. `Simulator`
     yalnızca `sources` verilmediğinde ekler; elle verilen listeye
     dokunulmaz, `sources=()` birebir boş kalır (T45, genişletilebilirlik
     sözleşmesi).

     **Toplu yol (M13) dalgayı tanımıyor ve bu yüzden durur.**
     `BatchSimulator` da aynı ekleme işlemini yapıyor, ama `WaveForce`
     `SUPPORTED_SOURCES` içinde olmadığı için denetim görünür bir hata
     fırlatıyor. Dalgayı toplu yolda sessizce atlamak kampanya
     sonuçlarını kimsenin farketmeyeceği biçimde yanlış yapardı
     (karar 164'ün kuralı). Kampanyalar görev yolundan (tekil kapalı
     döngü) geçtiği için bu bir kısıt değil, bir korumadır.

220. **`waves.hs` ve `waves.tp` düz `Param`dır, nesne değil.** Deniz
     durumu Monte Carlo kampanyasında ve duyarlılık çözümlemesinde
     diğer parametreler gibi örneklenebilmek zorunda; bu yüzden
     yükleyici yalnızca birim doğrulaması yapıyor ve modeli `build_env`
     örneklenmiş değerlerden kuruyor. Spektrum adı, bileşen sayısı ve
     tohum sayısal olmadığı için `extra["waves_options"]`da kalıyor.

221. **Dalga kuvveti üç parçadır ve üçü ayrı ayrı sorulabilir.**

     | parça | ifade | nerede baskın |
     |---|---|---|
     | bağıl batma | `tau_hs(z + eta) − tau_hs(z)` | yüzeyi kesen cisim |
     | atalet (FK + ek kütle) | `(rho·V_sub·I + M_A)·a_w` | tam batık |
     | sürükleme artışı | `D(nu_r)·nu_r − D(nu_r − v_w)·(nu_r − v_w)` | yörüngesel hız seyir hızına yakınken |

     Üç ayrıntı kayda değer:

     * **Kaldırma, ortalama seviyeye göre değil o andaki yüzeye göre
       hesaplanıyor** (`h_etkin = z + eta`). Yüzeyi kesen bir cisimde
       Froude-Krylov'un baskın parçası budur ve tam batmış hâlde tablo
       doyduğu için **birebir sıfır** olur. T45 bunu su hattı alanı
       formülüne (`rho·g·A_su·eta`) karşı ölçüyor.
     * **Sürükleme bir fark olarak yazıldı.** Alternatif `Damping`
       kaynağının argümanını değiştirmekti; o yol T6'dan T41'e kadar
       her sönüm testinin anlamını değiştirirdi. Farkın bedeli fazladan
       bir çıkarma; karşılığı mevcut davranışın birebir korunması.
       T45 bunu en keskin yerden sınıyor: araç suyla birlikte
       sürükleniyorsa toplam sönüm **tam** sıfır (atol 1e-14).
     * **Atalet ve sürükleme ıslak hacim oranıyla ölçeklenir.**
       Yüzeyin üstündeki bir araca dalga kuvveti uygulamak fiziksel
       olmaz; oran tablodan gelir, tablo yoksa 1'dir (M0-M2 davranışı).

     **Modellenmeyen:** dönel yörüngesel zorlama (dalga eğiminin
     yarattığı doğrudan yalpa/baş vurma momenti). Moment yalnızca
     `r_b × f` üzerinden geliyor. Dahası, HANDOVER §6 madde 6'nın
     uyarısı **hâlâ geçerli**: su hattı doğrultma momenti yok
     (karar 32, tablo fi = teta = 0'da üretiliyor). Yani dalganın
     kuvveti doğru, yüzeydeki **yalpa cevabı** yaklaşıktır. Uyarı
     kaldırılmadı, yeri değişti: artık "dalga yok" değil, "dalga var,
     metasantrik cevap yok".

222. **Derinlik sensörü dalga basıncını okuyor ve bu modelin en önemli
     çıktısı.** `eta_din = a·cosh(k(d−z))/cosh(kd)·cos(theta)` okumaya
     doğrudan eklenir. Ölçülen (20 m su, HANDOVER §6 tablosu birebir
     üretildi):

     | dalga | z = 0.15 m | z = 4 m | z = 5 m |
     |---|---|---|---|
     | H = 0.3 m, T = 3 s | ±0.140 m | ±0.025 m | ±0.016 m |
     | H = 0.5 m, T = 4 s | ±0.241 m | ±0.091 m | ±0.071 m |
     | H = 0.5 m, T = 6 s | ±0.246 m | ±0.161 m | ±0.144 m |

     Yüzeye çıkış eşiği 0.35 m olduğu için bu, eşiğin %40-70'i kadar
     bir salınımdır ve puanın 70'i (2 × 20 kare yüzeyi + 30 varış) o
     karara bağlıdır. T46 oranı (`0.40 < salınım/eşik < 0.75`) bir
     testle sabitliyor: model değişip salınım küçülürse yüzeye çıkış
     kararı sahte bir güvenle kolaylaşır ve bunu kimse farketmez.

     Sensör gövde orijninde değilse dalga fazı **onun** konumundan
     okunuyor; dalga boyu ~25 m iken 6 m'lik bir kol 5 cm'den fazla
     fark yapıyor (T46).

223. **GPS yüzey kapısı o andaki serbest yüzeye göredir, ortalama
     seviyeye göre değil.** Kapı `z_anten < −eta(t, x, y)` oldu; dalga
     yoksa `eta = 0` ve kapı birebir eski `z_anten < 0` koşuluna iner.
     Sonucu bir **kesinti**dir: tepe geçerken anten ıslanır, fix düşer
     ve TTFF sayacı sıfırlanır. Ölçülen: H = 0.5 m, T = 4 s'de anten
     ortalama seviyenin 10 cm üstünde tutulsa bile fix kesintili ve
     TTFF = 1 s ile fix oranı %50'nin altında (T46).

     Bu, `MissionSetup.gnss`in varsayılan olarak **kapalı** olmasının
     gerekçesini de değiştiriyor. Eski gerekçe "dalga modeli olmadığı
     için yüzeyde fix beklemek iyimser olurdu"ydu; artık dalga var,
     yani gerekçe geçerliliğini yitirdi. Varsayılan yine açılmadı ama
     nedeni başka: karar 214 **ölçtü** ki yüzeyde GPS en kötü yatay
     hatayı 0.578 m'den 1.572 m'ye çıkarıyor. Yani varsayılanı kapalı
     tutan şey artık bir eksiklik değil, bir ölçüm.

224. **`sea.yaml`a dalga eklenmedi; `sea_wave.yaml` ayrı dosya.**
     Mevcut ortam dosyasına dalga eklemek, ona dayanan her koşunun ve
     karşılaştırmanın sonucunu sessizce değiştirirdi. İki dosya aynı
     rho, g ve zemin derinliğini taşıyor; aralarındaki **tek** fark
     `waves` bloğu, dolayısıyla "dalganın etkisi" ikisini koşup
     çıkarmakla ölçülebiliyor. Meta veriye deniz durumu (tohum, Hs, Tp,
     bileşen sayısı) yazılıyor; dalgasız koşularda anahtar **hiç**
     eklenmiyor, yani eski `run_id`ler birebir aynı kalıyor.

225. **HANDOVER §6'daki tablonun birebir üretilmesi bir çapraz
     doğrulamadır.** O tablo bu kod yazılmadan önce, başka bir oturumda,
     elle hesaplanmıştı. Model üç satırın dokuz hız değerini de 0.001
     m/s içinde veriyor (`0.294 / 0.053 / 0.034`, `0.378 / 0.144 /
     0.112`, `0.263 / 0.172 / 0.154`). M5'in kuralı buydu: bir değeri
     iki bağımsız yoldan elde et. T44 o tabloyu testin içine sabit
     olarak gömüyor.

226. **Dalga göreve 20 puana mal oluyor ve mekanizma ölçüldü.** Tam
     600 s görev, aynı tohum (1), aynı araç, aynı sensör takımı; tek
     fark ortam dosyasının `waves` bloğu:

     | ortam | GP | SP | bitiş | kaybedilen kalem |
     |---|---|---|---|---|
     | `sea.yaml` | 100/100 | 36.47 | 381.2 s | — |
     | `sea_wave.yaml` | **80/100** | **29.91** | 375.6 s | Kare 2 içinde yüzeye çıkış |

     Kaybın **nasıl** olduğu kabanın altında: araç kare 2'nin içinde
     62.6 s geçirdi ve içindeyken en sığ **gerçek** derinliği
     **0.384 m** oldu -- 0.35 m'lik eşiğin 3.4 cm üstünde. Kare 1 aynı
     koşuda 0.305 m ile, yani 4.5 cm payla kazanıldı. Yani dalga puanı
     kabaca değil, **santimetre mertebesinde** düşürüyor.

     Yüzey penceresinde (t = 222-231 s) üç derinlik yan yana:

     | büyüklük | minimum |
     |---|---|
     | gerçek z | 0.384 m |
     | ölçülen z (dalga basıncıyla) | 0.352 m |
     | kestirilen z (ESKF) | 0.319 m |

     Eşik (0.35 m) tam bu üçünün **arasına** düşüyor. Görev durum
     makinesi yüzeye çıkışı **kestirime** göre tamamlanmış sayıyor,
     puan ise **gerçeğe** bakıyor; dalga ikisini 6.5 cm ayırdığı için
     araç çukur fazında "yüzeye çıktım" deyip dalışa geçiyor, hiç
     çıkmamış olarak. Ölçümün penceredeki **ortalama** hatası yalnızca
     −0.002 m: bozan şey sapma değil, **minimumun dalga fazına
     düşmesi**. HANDOVER §6 madde 6 bunu "basınç dalgalanması okumayı
     eşiğin %40-70'i kadar salıyor" diye öngörmüştü; öngörü tuttu.

     **Yüzeye çıkış hedefini düşürmek çözüm değil.** `surface_depth`
     0.15 -> 0.05 m yapıldığında ulaşılan en sığ derinlik 0.384 ->
     0.367 m oldu, puan yine gelmedi: 10 cm'lik komut değişikliği
     1.7 cm kazandırıyor, çünkü tırmanışı bitiren şey hedef değil,
     kestirimin eşiği geçmesi. Kaldıraç **karar kuralı**: yüzeye çıkış
     kararına dalga payı koymak (eşik − ~0.2 m) ya da eşiğin altında
     en az bir dalga periyodu kalmayı şart koşmak. İkisi de görev
     mantığı değişikliğidir, dalga modelinin parçası değil; bu yüzden
     burada **yapılmadı**, ölçülüp kaydedildi.

     **Uyarı:** bu tek tohumun sonucudur. "Dalga ortalama kaç puan
     düşürüyor" sorusu M11 kampanyasıyla (çok tohum, örneklenmiş Hs)
     sorulmalı; `waves.hs` tam bu yüzden örneklenebilir bir parametre
     (karar 220).

#### Şartname 2027 okundu: tahminlerin yerine alıntı (Faz 0)

Bulguların tamamı `docs/SARTNAME_BULGULAR.md`'de, madde numaralarıyla.
Buradaki beş karar o belgenin **kod tarafındaki** sonucudur.

227. **Puan kalemleri artık `TBD` değil, alıntı.** `SCORE_ITEMS` ve
     `BONUS_ITEMS` Tablo 3 ve Tablo 4'ten birebir alındı; `source`
     alanları `TBD — şartname` yerine
     `Şartname Tablo 3/Tablo 4, Madde 7.3.2` taşıyor. Karar 176 bu
     dağılımın bir **çıkarım** olduğunu kaydetmişti ve çıkarım iki
     yerden yanlıştı: (1) iki ayrı tespit kalemi vardı, oysa maçta tek
     obje var; (2) bonuslar uydurmaydı (`otonom` 60 + `sure` 60),
     şartname azami bonusu **20** veriyor. 220'nin bölünmesi de
     yanlıştı: 100 GP + 120 bonus değil, 100 GP + 100 azami SP + 20 BP.
     `unknown_scoring_values()` artık boş dönüyor ama **kaldırılmadı**:
     rapor bölümü o listeden üretiliyor ve yeni bir tahmin eklenirse
     kendiliğinden görünmesi gerekiyor.

228. **Süre puanı yalnızca Tablo 3'ün tamamında verilir.** Şartname
     sayfa 34 birebir: "Süre puanını yalnızca Tablo 3'teki bütün
     görevleri bitiren takımlar alır." `ScoreCard.sp` artık
     `all_items_earned` değilse 0 dönüyor. **Bu düzeltme ölçülmüş bütün
     SP sayılarını geçersiz kılar**: eski tanımda 80/100 GP alan bir
     koşu da SP alıyordu. Karar 226'nın dalga tablosundaki 29.91 SP
     bunun bir örneği -- o koşu Kare 2 içinde yüzeye çıkamamıştı, yani
     yeni tanımda SP'si **sıfır**. Sayılar yeniden koşulmadı, yalnızca
     `docs/VALIDATION.md` ve `docs/HANDOVER.md` içinde geçersiz
     işaretlendi. Yeniden koşmak kampanya işidir ve ayrı bir karardır.

229. **Kura simülasyonun gerçeğidir, güdümün girdisi değil.**
     `MissionGuidance.object_square` objenin hangi karede olduğunu
     tutuyor ve verilmezse tohumdan çekiliyor (Madde 7.2.1: "hangi
     karede olacağı her maçtan önce kurayla belirlenir (...) takımlara
     önceden söylenmez"). Alan `step` tarafından **hiç okunmuyor**:
     araç iki kareyi de aramak zorunda ve yol planı kuraya bağlı
     değil. T49 bu bağımsızlığı iki kurayı zorlayıp yol planının birebir
     aynı kaldığını görerek sınıyor; bağımsızlık kaybolursa simülasyon
     takımın bilmediği bir bilgiyle arama yapar ve kare puanlarını
     haksız yere alır.

     Kuranın **ayrı** bir rastgelelik akışından çekilmesi (`"kura"`,
     tespit için `"detection"`) karar 10'un aynı gerekçesi: aynı kurayla
     farklı tespit gürültüsü koşabilmek gerekiyor.

230. **Yüzeye çıkış bütçesi ölçülüyor, cezası uygulanmıyor.** Madde
     7.3.1 araca takılı GPS seçeneğinde en fazla 5 çıkış ve toplam 60 s
     veriyor; aşımın karşılığı "takım parkura baştan başlar, süre
     işlemeye devam eder". `score_run` artık yörüngeden çıkış sayısını
     ve yüzeyde geçen süreyi çıkarıyor (`surface_budget`) ve aşımı
     `ScoreCard.surface_budget_exceeded` ile işaretliyor. Cezanın
     kendisi **görev mantığı** değişikliğidir ve yapılmadı: durum
     makinesi şu an üç zorunlu çıkış için `surface_timeout` başına 60 s
     veriyor, yani tek başına zorunlu çıkışlar bütçenin tamamını
     harcayabiliyor. Önce şartnameden çıkmayan iki soru cevaplanmalı
     (`SARTNAME_BULGULAR.md` §S1, §S2): zorunlu çıkışlar bütçeye dahil
     mi, ve "toplam 60 saniye" hangi eşikten ölçülüyor. Bir cezayı
     yanlış varsayımla uygulamak, hiç uygulamamaktan kötüdür.

     Kalkıştaki yüzeyde oluş sayılmıyor: araç yüzeyden dalıyor, bu bir
     "yüzeye çıkış" değil. Saymak her koşuya bedava bir ihlal eklerdi.

231. **Doğru karede işaretleme filtrenin konum hatasından okunuyor.**
     Madde 7.3.1: "Haritadaki işaret, objenin bulunduğu karenin içinde
     olmalıdır; karenin sınır çizgisi üzerindeki işaretler de kabul
     edilir. Objenin olmadığı karede yapılan tespit puan almaz."
     Haritaya işaretlenen koordinat objenin gerçek yeri **değil**:
     kamera objeyi gövdeye göre görür, dünya koordinatına çeviren şey
     filtredir. `_nav_offset` tespit anındaki `nav.p_n − truth.p_n`
     farkını alıyor ve işaret o kadar kaydırılıyor; kare dışına düşerse
     15 puan gitmiş oluyor. Sınır dahil (`<= 0`).

     Bu, tespit puanının filtreye **bağlanmasıdır**: önceki sürümde
     sapmış bir filtre de tam tespit puanı alıyordu, çünkü puan yalnızca
     takipçinin `confirmed` bayrağına bakıyordu. 4 m'lik karede
     (karar 227'nin ölçüsü) pay yarım kenar kadar, yani 2 m; ölçülen
     yatay hata dalgasız 0.55 m, dalgalı 1.57 m'ye kadar (karar 214),
     yani pay **dalgalı denizde 0.43 m**.

     shortcut: yalnızca konum hatası hesaba katılıyor, kerteriz
     hatasının kol kolu (≤ yarım kenar × δψ) ihmal ediliyor. Kamera
     modeli eklendiğinde ikisi birlikte hesaplanmalı.

232. *(Yerini karar 425 aldı: merkezden dışa sarmal.)* **Biçme deseninin şerit sayısı tek olmak zorunda.** Kare 4 m'ye
     inince (karar 227) desen 1.5 m'de iki şeride düştü ve **tespit
     tamamen durdu**: o şeritler boyunca kare merkezinin kerterizi 45°
     ile 90° arasında kalıyor, yani tespit vekilinin ±30°'lik görüş
     açısının hiç içine girmiyor. Ölçüm: Kare 2 fazı 120 s zaman
     aşımına düştü, tam görev 100/100 yerine 50/100 aldı ve tespit
     kalemlerinin ikisi de gitti. `square_search` artık şerit sayısını
     tek sayıya yuvarlıyor; ortadaki şerit merkezden geçiyor ve o şerit
     boyunca kerteriz sıfır.

     Bu, karar 149-152'nin aynı hatasının küçük ölçekte tekrarıdır:
     orada merkez çevresinde dönen desen merkeze **hiç** bakmıyordu,
     burada ofset şeritler bakmıyordu. Ders aynı: desen yalnızca
     kapsamaya göre değil, **hedefin kerterize ne zaman girdiğine** göre
     seçilmeli.

     Gerekçenin sınırı: tespit vekili hedefi kare **merkezinde**
     varsayıyor (obje konumu `TBD`, Madde 7.2.1). Obje konumu
     duyurulduğunda ya da kamera modeli geldiğinde bu desen yeniden
     tartışılmalı -- şu anki hâli "merkezden geç" kuralına bağlı.

233. **Arama deseni döngüseldir; biten takipçi aracı kareden çıkarıyordu.**
     `PathFollower` son waypoint'i geçince `finished` işaretliyor ama
     `active` son waypoint'te kalıyor ve `_leg_done` her adımda
     "geçildi" dediği için araç o ayağın yönünde **sonsuza kadar**
     seyretmeye devam ediyor. 10 m'lik tahmini karede bu görünmüyordu
     çünkü tespit deseni bitmeden onaylanıyor ve faz erken kapanıyordu.
     4 m'lik karede (karar 227) desen ~30 s'de bitiyor, kalan ~90 s'de
     araç kare merkezinden **21 m** uzağa gidiyor; ölçülen sonuç: Kare 2
     fazı 120 s zaman aşımına düşüyor, araç yüzeye kare dışında
     çıkıyor (20 puan) ve tespit için kareye hiç bakamıyor (15 + 15
     puan). Tam görev 100/100 yerine 50/100 alıyordu.

     Düzeltme `PathFollower.loop` ve yalnızca `SQUARE_1`/`SQUARE_2`
     takipçilerinde açık: desen bitince başa dönüyor, araç tespit
     onaylanana ya da faz zaman aşımına uğrayana kadar karenin içinde
     kalıyor. Seyir ve dönüş takipçilerinde **kapalı** -- orada "ayak
     bitti" bilgisi fazı ilerleten şeydir.

     Ölçüm (tohum 1, 600 s, dalgasız): Kare 2 tespiti t = 211.16 s'de
     onaylandı, varışa t = 349.88 s'de ulaşıldı. Düzeltmeden önce aynı
     koşu Kare 2'yi hiç tespit edemiyordu.

     Bunun bir **ölçüm düzeltmesi** olduğuna dikkat: karar 226'nın ve
     HANDOVER §5'in görev süreleri 10 m'lik kareye ve döngüsüz desene
     ait. Onlar da karar 228'in SP düzeltmesiyle birlikte yeniden
     koşulmalı.

     **Varış fazı aynı kaçışa açık mı (ölçüldü: hayır).** Mekanizma
     orada da var -- `RETURN` tek waypoint taşır, yani desen yeniden
     başlamaz, araç başlangıç-varış doğrusu boyunca varışı geçip
     uzaklaşır. Ama fazın muhafızı önce kapanıyor: `_leg_done`un
     `within` ölçütü (kalan yol ≤ 4 m) ile muhafızın `at_arrival`
     ölçütü (kestirimin varışa Öklit uzaklığı ≤ 4 m) **aynı yarıçapı**
     kullanıyor ve çapraz yol hatası sıfıra yakınken ikisi çakışıyor.
     Ölçüm (tohum 1, 600 s): RETURN 219.68 -> 349.88 s "tamamlandı",
     kestirimin varışa en yakın geçişi **3.990 m** ve bu tam faz çıkış
     anında; çapraz yol hatası son 20 s'de 0.003 m, faz boyunca en çok
     0.461 m. Kaçış için çapraz hatanın waypoint hizasında 4 m'yi
     aşması gerekirdi, yani ölçülenin **8.7 katı**. Bu yüzden döngü
     `RETURN`de açılmadı; zaten tek waypoint'li bir yolda döngü hiçbir
     şey değiştirmez (aynı noktaya yeniden nişan alınır). Varış 30
     puanla en pahalı tek kalem olduğu için sınır `guidance.py` içinde
     `shortcut:` olarak işaretli: muhafızın kapanmayı garanti etmediği
     ilk fazda takipçinin `finished` durumunda ilerlemeyi kesmesi
     (surge 0) gerekir.

234. **Karar 214'ün sıralaması 4 m'lik karede yatay konumda çöktü, yaw'da
     ayakta.** Kare boyu 10 m'den 4 m'ye inince (karar 227) ve arama
     deseni döngüsel olunca (karar 233) araç kare içinde **sürekli
     dönüyor**. Hard-iron yalnız dönerken gözlemlenebilir (karar 212),
     dolayısıyla kestirim doyuyor. Yeniden ölçüm (250 s, tohum 1,
     dalgasız):

     | seçenek | yatay ort | yaw rms |
     |---|---|---|
     | taban | 0.3452 m | 0.4376° |
     | kestirim | 0.0485 m | 0.1653° |
     | kalibre | 0.0526 m | 0.1242° |
     | kalibre + kestirim | 0.0486 m | 0.1614° |

     Eski tablo (10 m kare): taban 0.439 m / 0.337°, kestirim
     0.105 m / 0.115°, kalibre 0.091 m / 0.081°, kalibre+kestirim
     0.106 m / 0.113°. Mutlak hatalar ~2 kat düştü.

     Karar 214'ün çekirdeği -- kalibrasyon kestirimden iyi, ve kalibre
     bir sensörde kestirimi açmak sonucu kötüleştirir -- **yaw'da
     korunuyor** (0.1242° < 0.1653°, ve 0.1242° -> 0.1614°). Yatay
     konumda sıralama **ters döndü**: kestirim 0.0485 m, kalibre
     0.0526 m, yani kestirim %8 daha iyi.

     Test eşiği kırpılmadı, **ölçülen büyüklük değiştirildi**: iddia
     artık yaw rms üzerinden sınanıyor, çünkü hard-iron doğrudan
     kerterizi bozar ve yatay konum onun çok daha gürültülü bir
     izdüşümüdür. Yatay sıralama sınanmıyor; onun yerine iki seçeneğin
     birbirine %25'ten fazla ayrışmadığı sınanıyor, böylece sıralama
     geri döndüğünde de görünür olur. Docstring'in dördüncü satırı
     eskiden hiç sınanmıyordu; artık sınanıyor.

235. **Kilitlenme ve kilitlenmenin kırılması iki ayrı test.** Karar
     202'nin kabul testi (`test_ignoring_the_declared_bias_reproduces_
     the_lock_out`) beyan edilen sapmaları yok sayıp DVL red oranının
     0.30'u aşmasını bekliyordu. T47/T48'in eklediği **yeniden
     kilitlenme** yolu o kilitlenmeyi kendiliğinden kırıyor: bir kanalda
     kabul edilen son güncellemeden beri geçen boşluk `reacquire_gap`
     (1.0 s) aştıkça ilgili blok `max_inflation`a (50×) kadar
     şişiriliyor, NIS kapısı genişliyor ve kanal yeniden kilitleniyor.
     Ölçüldü: aynı bozuk koşuda red oranı 0.30 yerine **0.0575**,
     `n_inflated = {"dvl": 20}`. Test sessizce boşalmıştı -- sapma
     disiplini bozulsa bile geçecek hâle gelmişti.

     Çözüm **iki** test, çünkü iki ayrı olgu var ve tek testle ikisi
     birden ölçülemez:

     * `test_ignoring_the_declared_bias_reproduces_the_lock_out` artık
       `reacquire_gap = inf` ile koşuyor, yani yeniden kilitlenme yolu
       kapalı. Ölçtüğü olgu -- "beyan edilen sapmayı ölçüm
       kovaryansına katmamak filtreyi kilitler" -- o yol **olmadan**
       tanımlıdır. Kapatmak eşik kırpmak değil: ölçülen olgu aynı
       kaldı, onu maskeleyen ikinci mekanizma devre dışı bırakıldı.
     * `test_the_reacquire_path_breaks_the_lock_out` tam tersini
       sabitliyor: aynı bozuk koşu, tek fark `reacquire_gap`; red oranı
       en az yarıya iniyor ve 0.30'un altına düşüyor, `n_inflated`
       sıfırdan büyük. Bu, T47/T48 işinin çalıştığının kanıtıdır.

     Her iki anahtar da **test tarafında** çevriliyor
     (`run_module.EskfEstimator` yerine `reacquire_gap`ı zorlayan bir
     alt sınıf); `reacquire_gap` zaten bir yapıcı parametresi olduğu
     için `uwsim/autonomy/nav.py` ve `uwsim/mission/run.py` hiç
     değişmedi. Bu dosyalara paralel koşan başka bir iş de dokunuyor;
     davranışlarını buradan değiştirmemek bilinçli.
