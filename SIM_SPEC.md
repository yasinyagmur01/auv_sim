# Sualtı Aracı Simülasyon Platformu — Su Fiziği ve Parametre Sistemi

**Belge türü:** Uygulama spesifikasyonu (Claude Code için)
**Kapsam:** Aşama 0–2 → çekirdek, parametre sistemi, suyun araca etkisi (hidrostatik + hidrodinamik), itici modeli
**Kapsam dışı (sonraki aşamalar):** sensör modelleri, EKF, ROS 2 / ArduSub SITL köprüsü, kablo, dalga, kamera/render

---

## 0. Claude Code için talimatlar

1. Bu belgeyi baştan sona oku, sonra **Bölüm 10'daki kilometre taşlarını sırayla** uygula (M0 → M4). Bir taşı bitirmeden sonrakine geçme.
2. Her kilometre taşında **önce testleri yaz**, sonra kodu. Taş, kabul kriterlerindeki bütün testler geçince biter.
3. Kodun içinde **dahili birimler her zaman SI**'dır (m, kg, s, N, rad). Birim dönüşümü yalnızca parametre yükleyicide yapılır.
4. Eksen ve işaret kuralları Bölüm 3'tedir; bunlardan sapma. Emin olmadığın bir işaret varsa ilgili analitik testi yazıp kontrol et.
5. Her fizik fonksiyonunun docstring'inde **yaptığı varsayımları** yaz (ör. "küçük roll/pitch varsayılır").
6. Belgede `TBD` yazan değerleri **uydurma**; örnek konfigürasyonda açıkça "örnek değer" diye işaretle.
7. Belirsiz kalan bir tasarım kararı olursa varsayımını `docs/DECISIONS.md` dosyasına tek satırla yaz ve devam et.
8. Çekirdek paket **ROS'a bağımlı olmamalı**. Saf Python + NumPy/SciPy.

---

## 1. Bağlam ve amaç

- Hedef: TEKNOFEST İnsansız Su Altı Sistemleri (İleri Kategori) aracına hizmet edecek, ama ona bağlı olmayan, **araç ve görevden bağımsız** bir simülasyon platformu.
- İlk araç: 8 iticili, 6 serbestlik dereceli bir AUV (ileride torpido formlu araç ve başka araçlar da eklenecek).
- Platform suyu akışkan olarak **çözmez**; suyun araca uyguladığı kuvvetleri **Fossen 6-DOF modeli** ile hesaplar. CFD yalnızca ileride, katsayı üretmek için çevrimdışı kullanılabilir.

### Yarışma kuralı uyarısı (önemli)
Şartname 7.3.1 ve 7.3.2.3: Komuta Kontrol ekranında simüle veri kullanıldığı tespit edilirse maç puanı 0, tekrarında diskalifiye. Bu yüzden:
- Simülasyon kodu **ayrı bir paket** (`uwsim`) olarak kalır; yarışma yazılımına import edilmez.
- Simülasyonun ürettiği her çıktı dosyasının meta verisinde `source: sim` alanı bulunur.

---

## 2. Tasarım ilkeleri

1. **Konfigürasyon, kod değil.** Araç ve ortam YAML dosyalarından okunur. İtici sayısı/yerleşimi değişince kod değişmez.
2. **Her parametrenin kaynağı ve belirsizliği vardır** (Bölüm 7).
3. **Determinizm.** Aynı seed + aynı konfigürasyon → bit bit aynı sonuç.
4. **Kuvvet dökümü.** Her adımda her fizik teriminin (hidrostatik, ek kütle, Coriolis, sönüm, itici) katkısı ayrı ayrı loglanabilir. Hata ayıklamanın ana aracı budur.
5. **Analitik doğrulama.** Her model, sonucu elle hesaplanabilen bir testle gelir (Bölüm 9).

---

## 3. Eksen takımları ve işaret kuralları

- **Dünya çerçevesi: NED** (x Kuzey, y Doğu, z **aşağı**). Derinlik pozitif z'dir.
- **Gövde çerçevesi:** x ileri, y sağa, z aşağı. Orijin = aracın referans noktası (konfigürasyonda tanımlı; tercihen ağırlık merkezi).
- **Durum vektörü:**
  - Konum `p_n = [x, y, z]` (NED, m)
  - Yönelim **birim kuaterniyon** `q = [qw, qx, qy, qz]` (gövde → NED). Euler açıları yalnızca giriş/çıkış için (ZYX: roll φ, pitch θ, yaw ψ). Kuaterniyon zorunludur, çünkü ileride dikey hareket eden araçlar (roket/torpido) θ = ±90°'den geçecek.
  - Gövde hızları `ν = [u, v, w, p, q, r]` (gövde çerçevesinde, **mutlak**, yani yere göre)
- **Kuvvet kuralı:** Bütün dış kuvvetler denklemin **sağ tarafında, toplam kuvvet** olarak yazılır (Fossen'in g(η) sol taraf işaretiyle karışmaması için). Yerçekimi NED'de `[0, 0, +W]`, kaldırma NED'de `[0, 0, −B]`.
- `S(a)`: çapraz çarpım matrisi, `S(a)·b = a × b`.

---

## 4. Hareket denklemleri

### 4.1 Kinematik
```
ṗ_n = R(q) · v_b             (v_b = ν[0:3])
q̇   = ½ · q ⊗ [0, ω_b]       (ω_b = ν[3:6]); her adımdan sonra q normalize edilir
```

### 4.2 Dinamik (akıntılı, tam form)
Akıntı NED'de sabit ve dönmesiz kabul edilir: `v_c_n` (m/s).
```
v_c_b  = R(q)ᵀ · v_c_n
ν_r    = ν − [v_c_b; 0, 0, 0]                    # suya göre bağıl hız
a_c    = [S(ω_b) · v_c_b; 0, 0, 0]               # gövde çerçevesinde akıntının görünen değişimi

(M_RB + M_A) · ν̇ = τ_hs(η) + τ_thr + τ_ext
                   − C_RB(ν)·ν
                   − C_A(ν_r)·ν_r
                   − D(ν_r)·ν_r
                   − M_A · a_c
```
Açıklama: `ν̇_r = ν̇ + a_c` olduğundan ek kütle terimi `M_A·ν̇_r = M_A·ν̇ + M_A·a_c` olur. Bu form, rijit gövde terimlerini mutlak hızla, suya bağlı terimleri bağıl hızla hesaplar ve ek bir parametrizasyon varsayımı gerektirmez.

`τ_ext`: ileride kablo, dalga vb. için ayrılmış giriş (M0–M4'te sıfır).

### 4.3 Kütle matrisleri
```
M_RB = [[ m·I₃,        −m·S(r_g) ],
        [ m·S(r_g),     I_o       ]]      # I_o: orijine göre atalet tensörü

M_A  = 6×6 simetrik pozitif yarı-tanımlı (konfigürasyondan; ilk aşamada köşegen yeterli)
M    = M_RB + M_A   → her adımda M⁻¹ yeniden hesaplanmaz, yükleme anında bir kez hesaplanır
```

### 4.4 Coriolis–merkezcil matrisleri
Hem `C_RB` hem `C_A` için **aynı fonksiyon** kullanılır (Fossen, Teorem 3.2). Herhangi bir simetrik `M = [[M11, M12],[M21, M22]]` için:
```
C(M, ν) = [[ 0₃,                      −S(M11·ν1 + M12·ν2) ],
           [ −S(M11·ν1 + M12·ν2),     −S(M21·ν1 + M22·ν2) ]]
ν1 = ν[0:3], ν2 = ν[3:6]
C_RB = C(M_RB, ν),   C_A = C(M_A, ν_r)
```
Bu matris çarpık simetriktir; enerji korunumu testi (T4) bunu doğrular. Uzun gövdelerdeki Munk momenti `C_A` içinden kendiliğinden çıkar.

### 4.5 Sönüm
```
D(ν_r) = D_lin + diag(d_quad ⊙ |ν_r|)
```
`D_lin` ve `d_quad` 6 elemanlı köşegenler (ilk aşama). Konfigürasyon `d_quad`'ı doğrudan ya da `{cd, area}` olarak kabul eder:
```
d_quad_i = ½ · ρ · Cd_i · A_i          (öteleme eksenleri)
```
Dönme eksenleri için `d_quad` doğrudan verilir (TBD, literatürden ya da sistem tanımlamadan).

### 4.6 Hidrostatik (kaldırma ve ağırlık)
```
W     = m · g
B(h)  = ρ · g · V_sub(h)              # h: referans noktasının derinliği (= z)
r_b(h)= kaldırma merkezi (gövde çerçevesi), V_sub ile birlikte tablodan

f_g_b = R(q)ᵀ · [0, 0,  W]
f_b_b = R(q)ᵀ · [0, 0, −B(h)]
τ_hs  = [ f_g_b + f_b_b ;
          r_g × f_g_b + r_b(h) × f_b_b ]
```
- **Tam batmış durumda** `V_sub = V_total`, `r_b = r_b0` (sabit).
- **Yüzeye yakın** (M3): `V_sub(h)` ve `r_b(h)` bir tablodan lineer interpolasyonla okunur. Tablo, kapalı gövde mesh'i (STL) farklı su seviyelerinde dilimlenerek çevrimdışı üretilir (Bölüm 8.2).
- Varsayım (docstring'e yaz): tablo φ = θ = 0 için üretilir; küçük roll/pitch açılarında geçerli kabul edilir.
- **Sızdırmazlık uyarısı:** `V_total` yalnızca sızdırmaz hacimleri ve katı parçaları içerir. Su dolan boşluklar sayılmaz; hava hapseden boşluk varsa ölçümle (suda tartım) düzeltilir.

### 4.7 İtici modeli
Her itici `i` için: konum `r_i` (gövde), birim yön `d_i` (gövde), itki eğrisi ve zaman sabiti.
```
B_thr[:, i] = [ d_i ; r_i × d_i ]            # 6×n itki dağıtım matrisi, yüklemede bir kez hesaplanır
f_i_cmd     = thrust_curve_i(pwm_i, V_bat)    # tablodan 2B interpolasyon (pwm × voltaj)
ḟ_i         = (f_i_cmd − f_i) / T_i           # birinci derece gecikme
τ_thr       = B_thr · f
```
- İtki eğrisi tabloları ayrı YAML/CSV dosyalarındadır (üreticinin PWM–itki–voltaj verisi).
- Ters dağıtım (kontrolcü tarafı) bu belgenin kapsamı dışındadır; yalnızca `B_thr` ve sözde-tersi için yardımcı fonksiyon sağlanır.

---

## 5. Ortam modeli

| Parametre | Açıklama | M0–M4 |
|---|---|---|
| `rho` | Su yoğunluğu (kg/m³). Tatlı su ≈ 1000, deniz ≈ 1015–1028 (tuzluluk/sıcaklığa bağlı) | Var |
| `g` | Yerçekimi ivmesi | Var |
| `current_n` | NED'de sabit akıntı vektörü (m/s) | Var (M3) |
| `seabed` | Düz derinlik (m) veya yükseklik haritası dosyası | Yalnızca düz derinlik (sınır kontrolü için) |
| `waves` | Dalga modeli | Kapsam dışı |
| `visibility`, `sound_speed`, `mag_field` | Sensörler için | Şemada yer tut, kullanma |

Hazır ortam dosyaları: `configs/environments/pool.yaml` (ρ = 1000) ve `configs/environments/harbor.yaml` (ρ aralıklı, akıntı aralıklı).

---

## 6. Repo yapısı

```
uwsim/
  __init__.py
  core/
    state.py          # durum vektörü, kuaterniyon yardımcıları, Euler dönüşümleri
    frames.py         # R(q), S(a), NED/gövde dönüşümleri
    integrator.py     # sabit adımlı RK4, kuaterniyon normalizasyonu
    simulator.py      # adım döngüsü, kuvvet dökümü, log
  params/
    schema.py         # parametre tipleri (scalar/vector/matrix + birim + belirsizlik)
    loader.py         # YAML → SI, birim kontrolü (pint), türetilmiş parametreler
    sampling.py       # Monte Carlo örnekleme (seed'li)
  physics/
    rigid_body.py     # M_RB, C(M, ν)
    added_mass.py     # M_A, C_A
    damping.py        # D(ν_r)
    hydrostatics.py   # W, B(h), r_b(h), τ_hs
    thrusters.py      # B_thr, itki eğrisi, gecikme
  environment/
    environment.py    # ρ, g, akıntı, zemin
  io/
    logger.py         # CSV/Parquet çıktısı + meta veri (source: sim, seed, config hash)
  cli.py              # python -m uwsim.cli --vehicle ... --env ... --duration ... --seed ...
configs/
  vehicles/example_auv.yaml
  thrusters/example_thruster.yaml
  environments/pool.yaml
  environments/harbor.yaml
tools/
  submerged_volume_table.py   # STL → V_sub(h), r_b(h) tablosu
tests/
docs/
  DECISIONS.md
```

**Bağımlılıklar:** Python ≥ 3.10, numpy, scipy, pint, pyyaml, pytest. M3 aracı için: trimesh. (pydantic isteğe bağlı.)

---

## 7. Parametre sistemi

### 7.1 Her parametrenin biçimi
```yaml
<ad>:
  value:  <sayı | liste | matris>
  unit:   <pint birim dizgesi>            # zorunlu (boyutsuz için "dimensionless")
  source: "<nereden geldi + tarih>"       # zorunlu
  # belirsizlik (en fazla biri, hiçbiri yoksa sabit):
  sigma:      <aynı birimde mutlak std>    # normal dağılım
  sigma_pct:  <yüzde std>                  # normal dağılım, göreli
  range:      [<alt>, <üst>]               # düzgün dağılım
```

### 7.2 Yükleyici kuralları
- Her değer pint ile SI'ya çevrilir. **Boyut uyuşmazlığı hata fırlatır** (ör. uzunluk beklenen yerde `kg`).
- `source` alanı eksikse hata.
- Türetilmiş parametreler yükleyicide hesaplanır: `{cd, area}` → `d_quad`, itici geometrisi → `B_thr`, `M_RB`, `M = M_RB + M_A` ve tersi.
- Fiziksel olarak pozitif olması gereken değerler (kütle, hacim, ρ, sönüm) örneklemede pozitif tarafta kırpılır; kırpma loglanır.
- Yükleme sonucunda değişmez (immutable) bir `VehicleParams` / `EnvParams` nesnesi döner; konfigürasyonun hash'i loga yazılır.

### 7.3 Örnekleme
- `sample(params, rng)` → belirsizlik tanımlı her parametreden bir örnek çeker; tanımsızlar nominal kalır.
- Aynı seed → aynı örnek (T9). `sigma: 0` → nominal.

### 7.4 Örnek araç dosyası (DEĞERLER ÖRNEKTİR, GERÇEK ARAÇ DEĞİLDİR)
```yaml
# configs/vehicles/example_auv.yaml — ÖRNEK DEĞERLER, gerçek araç ölçümleri TBD
name: example_auv
reference_point: "ağırlık merkezi"
mass:        {value: 23.0,  unit: kg,   source: "örnek", sigma: 0.1}
inertia:     {value: [[0.45,0,0],[0,0.80,0],[0,0,0.85]], unit: kg*m^2, source: "örnek", sigma_pct: 15}
r_g:         {value: [0, 0, 0],      unit: m, source: "tanım gereği (orijin = CoG)"}
volume:      {value: 0.0232, unit: m^3, source: "örnek (tatlı suda hafif pozitif yüzerlik)", sigma_pct: 3}
r_b:         {value: [0, 0, -0.03],  unit: m, source: "örnek", sigma: 0.005}
added_mass_diag: {value: [6.0, 12.0, 15.0, 0.12, 0.15, 0.10], unit: dimensionless, source: "örnek; birimler: kg (öteleme), kg*m^2 (dönme)", sigma_pct: 30}
damping:
  linear_diag: {value: [4.0, 6.0, 8.0, 0.1, 0.1, 0.1], unit: dimensionless, source: "örnek; N*s/m ve N*m*s/rad", sigma_pct: 50}
  quadratic:
    surge: {cd: 1.0, area: {value: 0.07, unit: m^2, source: "örnek"}, sigma_pct: 30}
    sway:  {cd: 1.1, area: {value: 0.10, unit: m^2, source: "örnek"}, sigma_pct: 30}
    heave: {cd: 1.2, area: {value: 0.14, unit: m^2, source: "örnek"}, sigma_pct: 30}
    roll_pitch_yaw: {value: [0.5, 0.6, 0.6], unit: dimensionless, source: "örnek; N*m*s^2/rad^2", sigma_pct: 50}
submerged_table: null        # M3: tools/submerged_volume_table.py çıktısı (CSV yolu)
thrusters:
  model: configs/thrusters/example_thruster.yaml
  units:                      # 8 itici: 4 yatay vektörel + 4 dikey (ÖRNEK yerleşim)
    - {name: h_fl, position: [ 0.20,  0.15, 0.0], direction: [ 0.707, -0.707, 0]}
    - {name: h_fr, position: [ 0.20, -0.15, 0.0], direction: [ 0.707,  0.707, 0]}
    - {name: h_rl, position: [-0.20,  0.15, 0.0], direction: [ 0.707,  0.707, 0]}
    - {name: h_rr, position: [-0.20, -0.15, 0.0], direction: [ 0.707, -0.707, 0]}
    - {name: v_fl, position: [ 0.15,  0.20, 0.0], direction: [0, 0, 1]}
    - {name: v_fr, position: [ 0.15, -0.20, 0.0], direction: [0, 0, 1]}
    - {name: v_rl, position: [-0.15,  0.20, 0.0], direction: [0, 0, 1]}
    - {name: v_rr, position: [-0.15, -0.20, 0.0], direction: [0, 0, 1]}
```
Not: Karışık birimli vektörler (öteleme + dönme) için yükleyici, ya her bileşene ayrı birim verilmesini ya da yukarıdaki gibi `dimensionless` + açıklama ile SI kabulünü desteklemeli. Seçilen yaklaşımı `DECISIONS.md`'ye yaz.

### 7.5 Örnek ortam dosyası
```yaml
# configs/environments/harbor.yaml
rho:       {value: 1020, unit: kg/m^3, source: "tahmin; sahada hidrometreyle ölçülecek", range: [1012, 1028]}
g:         {value: 9.81, unit: m/s^2,  source: "standart"}
current_n: {value: [0.1, 0.0, 0.0], unit: m/s, source: "varsayım; saha ölçümü TBD"}
current_speed_range: {value: [0.0, 0.3], unit: m/s, source: "varsayım"}   # Monte Carlo'da yön ve hız rastgele
seabed:    {flat_depth: {value: 8.0, unit: m, source: "TBD; şartnamede sonradan açıklanacak"}}
```

---

## 8. Parametrelerin elde edilmesi (referans — kod değil)

### 8.1 Kaynak tablosu
| Parametre | Birinci kaynak | Doğrulama |
|---|---|---|
| Kütle, atalet, ağırlık merkezi | CAD kütle özellikleri (malzeme yoğunlukları doğru girilmiş) | Tartı; atalet için sarkaç testi (isteğe bağlı) |
| Hacim ve kaldırma merkezi | CAD — yalnızca sızdırmaz hacimler + katı parçalar | Suda asılı tartım |
| Ek kütle | Basit şekil formülleri veya Capytaine (açık kaynak BEM) | Havuzda ivmelenme testi |
| Kuadratik sönüm | ½·ρ·Cd·A; A CAD'den, Cd tablodan (kutu ≈ 1.0–1.2, silindir ≈ 0.8–1.2) | Süzülme testi (itki kes, hız sönümünü ölç, eğri uydur) |
| Lineer sönüm | Literatürdeki benzer araçlar | Süzülme testinin düşük hız kısmı |
| İtici eğrisi | Üretici PWM–itki–voltaj verisi | Yük hücresi tezgâh testi |
| Su yoğunluğu | Tablo | Sahada hidrometre |

### 8.2 Batmış hacim tablosu aracı (`tools/submerged_volume_table.py`)
- Girdi: kapalı (watertight) gövde STL'i, referans noktası, dilim sayısı.
- Her su seviyesi `h` için mesh'i yatay düzlemle kes, düzlemin altında kalan hacmi ve hacim merkezini hesapla (trimesh `slice_plane(..., cap=True)`).
- Çıktı CSV: `h_m, v_sub_m3, rb_x, rb_y, rb_z`.
- Mesh kapalı değilse hata ver.
- Test için STL olmadan çalışan analitik şekiller (kutu, yatay silindir) sağla; tablo değerleri analitik formülle karşılaştırılır (T7b).

### 8.3 Öncelik
Yavaş bir yarışma aracı için etki sırası (duyarlılık analiziyle teyit edilecek): **ağırlık/kaldırma ve aralarındaki mesafe → itici eğrileri → kuadratik sönüm → akıntı → ek kütle → lineer sönüm.**

---

## 9. Doğrulama testleri (kabul kriterleri)

Varsayılan: `dt = 1e-3 s`, RK4.

| # | Test | Kurulum | Beklenen |
|---|---|---|---|
| T1 | Nötr denge | W = B, r_b CoG'nin üstünde, hareketsiz başla, itki yok | 60 s sonunda konum kayması < 1e-6 m, açı < 1e-6 rad |
| T2 | Limit hız (dikey) | B > W, d_lin = 0, yalnızca heave | `|w_∞| = sqrt((B−W)/d_quad_w)`, %1 içinde; araç **yükselir** (z azalır) |
| T3 | Roll sarkacı | Orijin = CoG (r_g = 0), r_b = [0,0,−BG], W = B, sönüm yok, φ₀ = 5° | Periyot `T = 2π·sqrt((I_xx + A_pp)/(W·BG))`, %1 içinde |
| T4 | Enerji korunumu | Sönüm, hidrostatik, itki, akıntı yok; keyfi başlangıç ν | `½·νᵀ·M·ν` 60 s boyunca göreli %0.01 içinde sabit |
| T5 | Tatlı su / deniz | Aynı araç, ρ = 1000 ve 1025 | Net dikey kuvvet farkı = `25·g·V`, makine hassasiyetinde |
| T6 | Akıntıyla sürüklenme | Nötr araç, itki yok, sabit akıntı | Geçici rejimden sonra yere göre hız → akıntı hızı (%1) |
| T7a | Yüzeyde yüzme | B_total > W, yüzeye yakın başla | Denge: `ρ·V_sub(h) = m`, %1 içinde |
| T7b | Hacim tablosu | Analitik kutu/silindir | Tablo hacmi analitik formülle %0.5 içinde |
| T8 | Birim kontrolü | `cm` girdisi; uzunluk yerine `kg` girdisi | cm → m doğru çevrilir; yanlış boyut hata fırlatır |
| T9 | Örnekleme determinizmi | Aynı seed iki kez; sigma = 0 | Örnekler birebir aynı; sigma = 0 nominale eşit |
| T10 | İtici geometrisi | Örnek 4 yatay vektörel itici, saf ileri komut | Sapma (yaw) momenti ve yanal kuvvet ≈ 0 |
| T11 | Kuaterniyon | θ = 90°'den geçen dönme | NaN yok, `‖q‖ = 1 ± 1e-9` |
| T12 | Determinizm | Aynı konfigürasyon + seed iki koşu | Çıktı dosyaları birebir aynı |

---

## 10. Kilometre taşları

### M0 — İskelet ve parametre sistemi
- Repo yapısı (Bölüm 6), `pyproject.toml`, pytest, basit CI (lint + test).
- `params/` tamamı: şema, yükleyici (pint), türetilmiş parametreler, örnekleme.
- `configs/` örnek dosyaları.
- **Kabul:** T8, T9 geçer.

### M1 — 1-DOF dikey model
- Yalnızca heave: hidrostatik + sönüm, RK4, logger (kuvvet dökümüyle), CLI.
- **Kabul:** T2, T5 geçer; CLI bir CSV ve meta veri dosyası üretir.

### M2 — Tam 6-DOF
- Kuaterniyon kinematiği, `M_RB`, `M_A`, `C(M, ν)`, tam sönüm, tam hidrostatik (tam batmış).
- **Kabul:** T1, T3, T4, T11, T12 geçer.

### M3 — Akıntı ve yüzey
- Bölüm 4.2'deki akıntılı tam form.
- `tools/submerged_volume_table.py` ve `V_sub(h)`, `r_b(h)` interpolasyonu.
- **Kabul:** T6, T7a, T7b geçer.

### M4 — İticiler
- `B_thr`, itki eğrisi interpolasyonu (pwm × voltaj), birinci derece gecikme, sözde-ters yardımcı.
- Örnek senaryo: 8 iticili örnek araç, sabit komutlarla 30 s koşu ve grafik betiği (konum, hız, kuvvet dökümü).
- **Kabul:** T10 geçer; örnek senaryo hatasız çalışır.

---

## 11. Sonraki aşamalar (bu belgenin kapsamı dışında — yalnızca arayüzü kapatma)

- **Sensörler:** IMU (datasheet gürültüsü), basınç (dinamik basınç ½ρv² etkisi dahil), yüzeyde çalışan ve fix süresi olan GPS, altimetre, manyetometre; gecikme/jitter/saat kayması.
- **Kablo:** topaklanmış kütle zinciri → `τ_ext`.
- **Kestirim ve kontrol test tezgâhı:** EKF, metrikler (RMSE, NEES), Monte Carlo + Sobol duyarlılık.
- **Köprü:** ROS 2 + ArduSub SITL (aynı topic isimleri, `sim:=true`).
- **Senaryo katmanı:** görev + saha + puanlama eklentisi (ilk senaryo: TEKNOFEST 2027 İleri Kategori).

`simulator.py` bu genişlemelere izin verecek şekilde tasarlanmalı: kuvvet kaynakları bir listeye eklenen bileşenler olmalı (`ForceSource` arayüzü), sensörler ileride aynı adım döngüsüne `SensorSource` olarak takılabilmeli.

---

## 12. Kaynaklar

- T. I. Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, Wiley (6-DOF model, Teorem 3.2, akıntı modeli).
- TEKNOFEST 2027 İnsansız Su Altı Sistemleri Yarışması Teknik Şartnamesi (V1, 23.10.2026), Madde 7.2, 7.3.
