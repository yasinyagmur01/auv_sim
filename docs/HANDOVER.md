# Devir belgesi — uwsim

> **Yeni bir sohbete bu dosyayı okut, aynı yerden devam edilebilir.**
> Bu dosya projenin o anki durumunu, nasıl çalıştığını, nelerin
> doğrulandığını ve sıradaki işi anlatır. Tasarım gerekçeleri
> `docs/DECISIONS.md`'de (66 numaralı karar), ölçüm sonuçları
> `docs/VALIDATION.md`'de, şartname `SIM_SPEC.md`'de.

Son güncelleme: 2026-12-11.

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
varış noktasına dönüp yüzeye çıkacak. Puan: 20+20+15+15+30 = 100,
`SP = GP × (kalan saniye / 600)`, bonuslarla maç başına en fazla 220.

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

`SIM_SPEC.md`'nin (Aşama 0-2) kapsamı **bitti**: M0-M5, 252 test. Devamı
**`SIM_SPEC_2.md`**'de bağlayıcı şartname olarak yazıldı: donanımsız
yapılabilecek en geniş kapsam, M6-M13 taşları ve T13-T43 kabul testleri.
Aşağıdaki özet onun yerine geçmez; ayrıntı, gerekçe ve kabul kriterleri
orada.

### Mimari önkoşul (her şeyin önünde)

**M6a — ayrık zaman omurgası.** Mevcut döngü sürekli zamanlıdır ve komut
kancası `derivative()` içinden, RK4 adımı başına **4 kez**, ara durumlarla
çağrılır. Bir otonomi yığını bunun üstüne oturamaz: kontrolcü durum taşır
(integral, filtre, görev durum makinesi), çıkışını periyot boyunca tutmalıdır
(ZOH), ve **gerçek durumu görmemelidir**. Gürültü de türevin içine giremez
(RK4 dört değerlendirme yapar; determinizm `dt`'ye bağlanır ve DOP853 çapraz
doğrulaması anlamsızlaşır). Çözüm iki oranlı döngü: dış döngü kontrol
periyodunda sensör->kestirim->güdüm->kontrol->dağıtım, iç döngü `dt` adımlı
RK4; `derivative()` **saf kalır**. Ayrıntı: `SIM_SPEC_2.md` Bölüm 1.

### Taşlar ve kritik yol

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

### İki bulgunun doğrudan devamı

* **M5'in duyarlılık bulgusu bir tasarım şartına dönüşür.** Derinlik
  sapmasının σ'sının %99'u ağırlık/kaldırmadan geliyor ve net kuvvetin
  (≈ -2 N) işareti bile belirsiz (hacimde %3 -> B'de ±6.8 N). M8'de net
  kaldırma **çevrimiçi kestirilir** ve kalıcı derinlik hatasının bandın her
  yerinde sıfıra gittiği T28 ile sınanır.
* **Karar 42'deki pitch kararsızlığı analitik olarak teyit edilir.** M8'in
  `verify/linearize.py`'si denge noktasında sayısal Jacobian'dan A, B
  üretir; özdeğerler kararsızlığı gösterir, kazançlar deneme yanılma yerine
  marjla ayarlanır (T26).

### Donanım/veri gerektirenler (değişmedi)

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

### Küçük işler

* **Lognormal örnekleme** (karar 66). `sigma_pct: 50` taşıyan sönüm
  parametrelerinde normal dağılımdan çekilen örneklerin ~%2.3'ü negatife
  düşüyor ve pozitiflik tabanına kırpılıyor; bu sonucu az miktarda yanlı
  yapar. `sampling.py`'ye parametre başına
  `distribution: normal | lognormal | uniform` eklenmeli.
* Parquet çıktısı (ertelendi, karar 23) — kampanya çıktıları büyüyünce.

---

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

## 11. Nereye bakmalı

| soru | dosya |
|---|---|
| Neden böyle yapılmış? | `docs/DECISIONS.md` (66 karar, M0'dan M5'e) |
| Ne kadar doğru? | `docs/VALIDATION.md` (üretilir) |
| Ne yapılmalı? | `SIM_SPEC.md` (bağlayıcı şartname) |
| Yarışma kuralı ne? | şartname PDF'i, özellikle 4.x, 7.2, 7.3, 8.2 |
| Fizik nerede? | `uwsim/physics/`, `uwsim/core/simulator.py` |
| Doğrulama nerede? | `uwsim/verify/`, `tests/test_m2m3_crosscheck.py`, `tests/test_invariance.py` |
