# uwsim — devir belgesi (tek dosya)

> **Yeni bir sohbete bu dosyayı ver.** İçinde projenin durumu, mimarisi,
> ölçülmüş doğrulama sonuçları ve bütün tasarım kararları var. Başka bir
> dosyayı okumadan devam edilebilir.
>
> Bu dosya **üretilir**: `python tools/make_devir.py`. Elle düzenleme;
> değişiklik `docs/HANDOVER.md`, `docs/VALIDATION.md` ya da
> `docs/DECISIONS.md` dosyalarına yapılır.

Proje kökü: `C:\Users\yasin\OneDrive\Desktop\auv_sim`

- 318 test fonksiyonu (91 tasarım kararı, ~7907 satır kod). Parametreli testler birden çok koşu ürettiği
  için `pytest` daha yüksek bir sayı bildirir.
- Üretildiği an: `python tools/make_devir.py`

---

## İçindekiler

- [Bölüm A — Durum, mimari, sıradaki iş](#bölüm-a--durum-mimari-sıradaki-iş) — Projenin o anki durumu: ne yapıldı, nasıl çalışıyor, ne kaldı.
- [Bölüm B — Doğrulama sonuçları (ölçülmüş)](#bölüm-b--doğrulama-sonuçları-ölçülmüş) — `python -m uwsim.verify.report` ile üretilen rapor. Buradaki her sayı o koşuda gerçekten ölçülmüştür.
- [Bölüm C — Tasarım kararları](#bölüm-c--tasarım-kararları) — Neden böyle yapıldığının numaralı kaydı. Bir kararı değiştirmeden önce gerekçesini burada oku.

---

## Bölüm A — Durum, mimari, sıradaki iş

> Kaynak: `docs/HANDOVER.md`

### Devir belgesi — uwsim

> **Yeni bir sohbete bu dosyayı okut, aynı yerden devam edilebilir.**
> Bu dosya projenin o anki durumunu, nasıl çalıştığını, nelerin
> doğrulandığını ve sıradaki işi anlatır. Tasarım gerekçeleri
> `docs/DECISIONS.md`'de (66 numaralı karar), ölçüm sonuçları
> `docs/VALIDATION.md`'de, şartname `SIM_SPEC.md`'de.

Son güncelleme: 2026-12-11.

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
varış noktasına dönüp yüzeye çıkacak. Puan: 20+20+15+15+30 = 100,
`SP = GP × (kalan saniye / 600)`, bonuslarla maç başına en fazla 220.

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

**M5 SIM_SPEC'te yoktur.** Kullanıcı "çift doğrulamayla simülasyonun
doğruluğunu garantileyecek adımları uygula, donanım gerektirmeyen her şeyi
yapalım" dediği için tanımlandı. Şartname 8.2.4'teki *Test ve Doğrulama
Altyapısı Ödülü*'ne de hizmet eder.

**252 test, 252 geçti, 0 başarısız, 0 atlandı** — son tam koşu 11 dk 18 s
(`python -m pytest -q -rs`, 2026-12-11). `ruff check .` ve
`ruff format --check .` temiz. ~5300 satır kod, ~3500 satır test.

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
  physics/
    rigid_body.py      M_RB, C, check_inertia
    added_mass.py      M_A, C_A
    damping.py         D(ν_r), ½ρCdA
    hydrostatics.py    W, B(h), r_b(h), τ_hs, SubmergedTable
    thrusters.py       B_thr, ThrustCurve, ThrusterBank, pseudo_inverse
  environment/
    environment.py     EnvParams (ρ, g, akıntı, zemin), altitude()
  io/
    logger.py          CSV + meta veri JSON (source, hash, seed, run_id)
  verify/              ← M5, simülatörün DIŞINDA durur
    reference.py       scipy solve_ivp DOP853 ile çapraz doğrulama
    convergence.py     gözlenen yakınsama mertebesi
    energy.py          güç dengesi, hidrostatik potansiyel, enerji denetimi
    benchmarks.py      7 analitik kapalı form kıyası
    sensitivity.py     Monte Carlo duyarlılık (SIM_SPEC 8.3)
    scenarios.py       temsili doğrulama senaryoları
    report.py          docs/VALIDATION.md üretir
configs/
  vehicles/example_auv.yaml          SIM_SPEC 7.4'ten birebir + inertia_about
  thrusters/example_thruster.yaml    ÖRNEK VERİ (gerçek ürün değil)
  environments/pool.yaml             ρ=1000, akıntı yok, zemin 3 m
  environments/harbor.yaml           ρ aralıklı, akıntı aralıklı, zemin 8 m
tools/
  submerged_volume_table.py          STL/analitik → V_sub(h), r_b(h) CSV
examples/
  example_scenario.py                M4 örnek senaryosu + grafik
tests/                               20 dosya, 252 test
docs/
  DECISIONS.md                       66 numaralı tasarım kararı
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
numaralı:

1. **Akıntı üniform ve sabittir** (karar 31). Derinlik profili, dalga
   kaynaklı yörüngesel hız, türbülans yok. Deniz ortamında koşulduğu için
   en büyük basitleştirme budur.
2. **Kablo (`τ_ext`) modellenmemiştir** (SIM_SPEC 11 kapsam dışı). 50 m
   kablo deniz akıntısında muhtemelen **en büyük bozucudur** ve SIM_SPEC
   8.3'ün öncelik listesinde hiç yoktur. Bu bir şartname boşluğudur.
3. **Batmış hacim tablosu φ = θ = 0'da üretilir** (karar 32). Sonuç: model
   su hattı alanından doğan doğrultma momentini (metasantrik etki)
   **vermez**. Tam batmış koşullarda (görevin tamamı) etkisi yoktur.
4. **İtki ilerleme hızından bağımsızdır** (karar 38). Gerçek araçta ileri
   hızda itki düşer → ileri seyir hızı **iyimser** tahmin edilir.
5. **Zemin düzdür** (karar); şartname 4.2.1 eğimli/engebeli olabileceğini
   söyler.
6. **Örnek araç ileri seyirde pitch'te kararsızdır** (karar 42). Munk
   momenti `M = (A_w − A_u)·u·w`; örnek dosyadaki dönme sönümü yetersiz.
   **Fizik doğru, parametreler yetersiz** — kapalı formla doğrulandı.
   Düzeltilmedi, çünkü bulguyu gizlemek olurdu.
7. **`example_thruster.yaml` uydurma veridir** — gerçek bir ürünün verisi
   değil, yalnızca iki yönlü bir iticinin tipik biçimini taklit eder.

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

`SIM_SPEC.md`'nin (Aşama 0-2) kapsamı **bitti**: M0-M5, 252 test. Devamı
**`SIM_SPEC_2.md`**'de bağlayıcı şartname olarak yazıldı: donanımsız
yapılabilecek en geniş kapsam, M6-M13 taşları ve T13-T43 kabul testleri.
Aşağıdaki özet onun yerine geçmez; ayrıntı, gerekçe ve kabul kriterleri
orada.

##### Mimari önkoşul (her şeyin önünde)

**M6a — ayrık zaman omurgası.** Mevcut döngü sürekli zamanlıdır ve komut
kancası `derivative()` içinden, RK4 adımı başına **4 kez**, ara durumlarla
çağrılır. Bir otonomi yığını bunun üstüne oturamaz: kontrolcü durum taşır
(integral, filtre, görev durum makinesi), çıkışını periyot boyunca tutmalıdır
(ZOH), ve **gerçek durumu görmemelidir**. Gürültü de türevin içine giremez
(RK4 dört değerlendirme yapar; determinizm `dt`'ye bağlanır ve DOP853 çapraz
doğrulaması anlamsızlaşır). Çözüm iki oranlı döngü: dış döngü kontrol
periyodunda sensör->kestirim->güdüm->kontrol->dağıtım, iç döngü `dt` adımlı
RK4; `derivative()` **saf kalır**. Ayrıntı: `SIM_SPEC_2.md` Bölüm 1.

##### Taşlar ve kritik yol

| Taş | Kapsam | Boyut |
|---|---|---|
| **M6a** | Ayrık zaman omurgası, `MeasurementBus`, ZOH, RNG disiplini, sinyal kanalları, sınır/sağlık denetimi | orta |
| **M6b** | Sensörler: IMU, derinlik, altimetre, DVL, GPS, manyetometre | büyük |
| **M7** | Ölü bant/doyma/kuantizasyon, batarya modeli (gerilim çökmesi), kısıtlı ters dağıtım | orta |
| **M8** | Kontrol (gerçek durumla): **Oto İrtifa**, **Oto Kerteriz**, derinlik, hız, roll/pitch; `verify/linearize.py` | büyük |
| **M9** | ESKF + NEES/NIS tutarlılık + ölü hesap sürüklenmesi | büyük |
| **M9b** | Kontrolü kestirime bağla | küçük |
| **M10** | Güdüm + görev durum makinesi + saha + tespit vekili | orta |
| **M13** | Performans (topluluk vektörizasyonu), paralel koşu, gerçek zamanlı kip + köprü arayüzü | orta |
| **M11** | Puanlama + Monte Carlo kampanyası + puan üzerinde Sobol | orta |
| **M12** | Kablo, akıntı profili, eğimli zemin, dalga | büyük |

**Kritik yol:** M6a -> M6b -> M9 -> M9b -> M10 -> M11. M7 -> M8 kolu M6b ile
paralel yürür (M8 gerçek durumla çalıştığı için sensörleri beklemez).
**M13, M11'den önce bitmelidir:** ölçülen hız gerçek zamanın 2.85 katı
(dt=1 ms, 8 itici, tam 6-DOF, tek çekirdek, ~2850 adım/s), yani 200 örneklik
tam görev kampanyası ~12 saat sürer ve M11 pratikte kullanılamaz.

##### İki bulgunun doğrudan devamı

* **M5'in duyarlılık bulgusu bir tasarım şartına dönüşür.** Derinlik
  sapmasının σ'sının %99'u ağırlık/kaldırmadan geliyor ve net kuvvetin
  (≈ -2 N) işareti bile belirsiz (hacimde %3 -> B'de ±6.8 N). M8'de net
  kaldırma **çevrimiçi kestirilir** ve kalıcı derinlik hatasının bandın her
  yerinde sıfıra gittiği T28 ile sınanır.
* **Karar 42'deki pitch kararsızlığı analitik olarak teyit edilir.** M8'in
  `verify/linearize.py`'si denge noktasında sayısal Jacobian'dan A, B
  üretir; özdeğerler kararsızlığı gösterir, kazançlar deneme yanılma yerine
  marjla ayarlanır (T26).

##### Donanım/veri gerektirenler (değişmedi)

* **Gerçek parametreler.** `configs/vehicles/example_auv.yaml` SIM_SPEC
  7.4'ten gelen örnek değerlerdir. Gerçekleri CAD kütle özellikleri, suda
  asılı tartım, üretici itki verisi ve süzülme testinden gelecek
  (SIM_SPEC 8.1). **Duyarlılık analizi diyor ki: önce hacim ve ağırlık
  merkezi.**
* **İtici eğrisi.** Üreticinin PWM-itki-voltaj verisi + yük hücresi tezgâh
  testi.
* **Sensör gürültü büyüklükleri.** Datasheet gerektirir; `SIM_SPEC_2.md`
  yapıyı kurar, sayılar `source: "YER TUTUCU"` ile girilir.
* **Havuz/deniz doğrulaması.** Simülasyon en iyi hâlde kendi
  parametrelerine sadıktır; gerçeğe uygunluğu ancak ölçümle doğrulanır.

##### Küçük işler

* **Lognormal örnekleme** (karar 66). `sigma_pct: 50` taşıyan sönüm
  parametrelerinde normal dağılımdan çekilen örneklerin ~%2.3'ü negatife
  düşüyor ve pozitiflik tabanına kırpılıyor; bu sonucu az miktarda yanlı
  yapar. `sampling.py`'ye parametre başına
  `distribution: normal | lognormal | uniform` eklenmeli.
* Parquet çıktısı (ertelendi, karar 23) — kampanya çıktıları büyüyünce.

---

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

#### 6. Yeniden üretme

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
