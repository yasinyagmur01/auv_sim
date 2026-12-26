# Devir belgesi — uwsim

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

## 0. Güncel durum (2026-12-26)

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

## 1. Proje nedir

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

### Şartnameden kritik kısıt

> Madde 7.3.1 ve 7.3.2.3: Komuta Kontrol ekranında **simüle veri** tespit
> edilirse o maçın puanı **sıfır**; tekrarı **diskalifiye**.

Bu yüzden `uwsim` ayrı bir pakettir ve **yarışma yazılımına asla import
edilmez**. Her çıktı dosyası `source: sim` etiketi taşır (CSV'nin ilk
satırı ve meta veri JSON'u).

### Görevin özeti (İleri Kategori)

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

## 2. Durum: hepsi tamam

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

## 3. Fizik modeli (SIM_SPEC 4)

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

## 4. Repo yapısı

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

### Parametre sistemi

Her YAML parametresi `value` + `unit` + `source` (zorunlu) taşır, ve en
fazla bir belirsizlik alanı: `sigma`, `sigma_pct` ya da `range`. Eksik
`source` hata verir — parametrenin nereden geldiği bilinmeden simülasyon
anlamsızdır. Konfigürasyon sha256 ile hash'lenir ve çıktı meta verisine
yazılır.

### Determinizm (SIM_SPEC 2.3)

Aynı tohum + aynı konfigürasyon → **bit düzeyinde aynı** çıktı. Çıktıda
duvar saati **yoktur** (determinizm, köken bilgisinden önceliklidir).
`tests/test_t12_determinism.py` bunu ayrı süreçte de sınar.

---

## 5. Neler doğrulandı (ölçülmüş sayılar)

Doğruluk **dört bağımsız yolla** sınanır; her biri farklı bir hata sınıfı
yakalar:

| yol | ne denetler | ölçülen |
|---|---|---|
| **İkinci uygulama** `tests/test_m2m3_crosscheck.py` | türev fonksiyonunu belgeye karşı; hızlı yolların (cross3, coriolis_force, damping_force) fiziği bozmadığını | 300 rastgele durumda **1e-12** bağıl |
| **İkinci integratör** `verify/reference.py` | zaman integrasyonunu, adım boyu seçimini. **Türevi denetlemez** (iki yol da onu çağırır) | 5 s'de konum **1.9e-9 m**, açı **3.0e-8 rad** |
| **Kapalı form** `verify/benchmarks.py` | türev fonksiyonunun kendisini | 7/7 geçti, en kötüsü %0.017 |
| **Değişmezlik** `tests/test_invariance.py` | yapısal özellikleri, referanssız | 15/15 geçti |

### Analitik kıyaslar (7/7)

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

### Değişmezlik testleri (referanssız)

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

### Sayısal nitelik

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

### Aşama 2 ölçümleri (M6-M13)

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

### Duyarlılık analizi (SIM_SPEC 8.3)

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

## 6. Bilinen model sınırları (bilinçli, belgelenmiş)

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

## 7. Nasıl çalıştırılır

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

## 8. Çalışırken öğrenilen tuzaklar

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

## 9. Sırada ne var

`SIM_SPEC.md` (Aşama 0-2) ve `SIM_SPEC_2.md` (Aşama 2, M6-M13)
kapsamlarının **ikisi de bitti**. Donanım gerektirmeyen her şey yapıldı;
kalan her iş ya donanım ya da gerçek veri istiyor.

### Taşların durumu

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

### Sırada: donanım ve gerçek veri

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

### Donanımsız yapılabilecek, yapılmamış işler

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

## 10. Bu oturumda bulunup düzeltilen gerçek kusurlar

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

### Aşama 2'de (M6-M13) bulunan gerçek kusurlar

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

## 11. Nereye bakmalı

| soru | dosya |
|---|---|
| Neden böyle yapılmış? | `docs/DECISIONS.md` (66 karar, M0'dan M5'e) |
| Ne kadar doğru? | `docs/VALIDATION.md` (üretilir) |
| Ne yapılmalı? | `SIM_SPEC.md` (bağlayıcı şartname) |
| Yarışma kuralı ne? | şartname PDF'i, özellikle 4.x, 7.2, 7.3, 8.2 |
| Fizik nerede? | `uwsim/physics/`, `uwsim/core/simulator.py` |
| Doğrulama nerede? | `uwsim/verify/`, `tests/test_m2m3_crosscheck.py`, `tests/test_invariance.py` |
