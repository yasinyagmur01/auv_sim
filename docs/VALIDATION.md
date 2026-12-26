# Doğrulama raporu (VALIDATION)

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

## 0. Bu rapor neyi garanti eder, neyi etmez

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

## 1. Analitik kıyaslar (kapalı form)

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

## 2. Bağımsız integratörle çapraz doğrulama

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

## 3. Yakınsama mertebesi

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

## 4. Enerji ve güç dengesi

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

## 5. Duyarlılık analizi (SIM_SPEC 8.3)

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

### Sonuç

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

## 6. Dalga alanı (M12) -- çift doğrulama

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

## 7. Varsayımlar (ölçüm olmayan her değer)

Aşağıdaki değerler **ölçüm değil varsayımdır** ve şartname
açıklandığında güncellenecektir. Liste kodun kendi `unknown_*`
işlevlerinden üretiliyor, elle tutulmuyor.

### Saha geometrisi

`arrival`, `bottom_depth`, `bounds`, `start`

### Puan kalemleri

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


## 8. Yeniden üretme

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
