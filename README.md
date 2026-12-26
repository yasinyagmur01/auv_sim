# uwsim — su altı aracı simülasyon platformu

> **Projeyi devralıyorsan / yeni bir oturuma başlıyorsan:**
> [`DEVIR.md`](DEVIR.md) tek dosyada her şeyi taşır — durum, mimari,
> ölçülmüş doğrulama sonuçları, bilinen sınırlar, tuzaklar, sıradaki iş
> ve bütün tasarım kararları. Başka dosya okumaya gerek yok.
> (`python tools/make_devir.py` ile yeniden üretilir; kaynakları
> `docs/HANDOVER.md`, `docs/VALIDATION.md`, `docs/DECISIONS.md`.)

Araç ve görevden bağımsız, Fossen 6-DOF modeline dayalı bir su altı aracı
simülasyonu. Su akışkan olarak çözülmez; suyun araca uyguladığı kuvvetler
(hidrostatik + hidrodinamik) parametrik modellerle hesaplanır.

Tam spesifikasyon: [`SIM_SPEC.md`](SIM_SPEC.md) (M0-M5) ve
[`SIM_SPEC_2.md`](SIM_SPEC_2.md) (M6 ve sonrası). Tasarım kararları:
[`docs/DECISIONS.md`](docs/DECISIONS.md).

> **Yarışma uyarısı.** Bu paket yalnızca simülasyondur ve TEKNOFEST yarışma
> yazılımına import edilmemelidir. Şartname Madde 7.3.1 ve 7.3.2.3: Komuta
> Kontrol ekranında simüle veri kullanıldığı tespit edilirse maç puanı 0,
> tekrarında diskalifiye. Paketin ürettiği her çıktı dosyasının meta verisinde
> `source: sim` alanı bulunur.

## Durum

| Taş | Kapsam | Durum |
|---|---|---|
| M0 | İskelet + parametre sistemi (T8, T9) | tamam |
| M1 | 1-DOF dikey model (T2, T5) | tamam |
| M2 | Tam 6-DOF (T1, T3, T4, T11, T12) | tamam |
| M3 | Akıntı ve yüzey (T6, T7a, T7b) | tamam |
| M4 | İticiler (T10) | tamam |
| M5 | Doğrulama altyapısı (çift doğrulama) | tamam |
| M6 | Ayrık zaman omurgası ve sensörler (T13-T18) | tamam |
| M7 | Aktüatör gerçekçiliği: ölü bant, doyma, batarya (T19-T22) | tamam |
| M8 | Kontrol: irtifa, kerteriz, derinlik, hız (T23-T28) | tamam |
| M9 | ESKF kestirimi, kontrolün kestirime bağlanması (T29-T32) | tamam |
| M10 | Güdüm, görev durum makinesi, saha (T33-T35) | tamam |
| M11 | Puanlama ve Monte Carlo kampanyası (T36-T38) | tamam |
| M12 | Kablo, akıntı profili, eğimli zemin, dalga (T39-T41, T44-T46) | tamam |
| M13 | Toplu türev, paralel koşu, gerçek zamanlı kip (T42, T43) | tamam |
| — | DVL'siz navigasyon, optik tespit, görsel ikiz | tamam |
| — | Gerçek araç ölçümleriyle kıyas | **yapılmadı** |

## Görev sonuçları (2026-12-26)

TEKNOFEST 2027 görevi baştan sona koşuluyor: iki kare, obje arama, varış.
Ortalama görev puanı, 100 üzerinden:

| Konum yöntemi | Obje tespiti | Koşu | Puan |
|---|---|---|---|
| Yüzey şamandırasında GPS | basit model | 50 | 92 |
| Araca takılı GPS | basit model | 50 | 77 |
| Yüzey şamandırasında GPS | optik model, bulanık su (6 NTU) | 16 | 84 |
| Yüzey şamandırasında GPS | optik model, berrak su (1 NTU) | 8 | 92 |

İlk iki satır, son arama düzeltmesinden önceki kodla koşuldu. Dip derinliği,
akıntı ve itki hatası **varsayımdır**; araç parametrelerinin ve sensör
gürültülerinin çoğu hâlâ yer tutucudur (`source` alanlarında yazar). Bu
yüzden puanlar yöntemleri kıyaslamak içindir, yarışma tahmini değildir.
Ayrıntı ve hata payları: [`docs/VALIDATION_GOREV.md`](docs/VALIDATION_GOREV.md).

## Kurulum

```powershell
python -m pip install -e ".[dev]"
```

## Kullanım

Konfigürasyonu yükle, doğrula ve türetilmiş parametreleri raporla:

```powershell
python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml --env configs/environments/pool.yaml --check
```

Monte Carlo örneği (aynı seed -> aynı sonuç):

```powershell
python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml --env configs/environments/harbor.yaml --check --seed 7
```

Dikey koşu; CSV ve `.meta.json` yazar:

```powershell
python -m uwsim.cli --vehicle configs/vehicles/example_auv.yaml --env configs/environments/pool.yaml --duration 20 --depth 2 --out runs/heave.csv
```

Çıktı CSV'si her satırda durumu, ivmeyi ve **kuvvet dökümünü** (her fizik
teriminin 6 bileşeni ayrı ayrı) taşır; hata ayıklamanın ana aracı budur.

Tam görevi koşup üç boyutlu izleme sayfası üretir (koşu başına ~2 dakika;
çıkan dosya internetsiz açılır):

```powershell
python -m tools.gorsel_ikiz --kip samandira --seed 1 --ac
```

Görev kampanyası; yarıda kesilirse aynı komutla kaldığı yerden sürer:

```powershell
python -m tools.kampanya --cases samandira gps_arac --seeds 8 --out runs/kampanya/deneme.jsonl
```

## Testler

```powershell
python -m pytest -q
```

## Birimler

Kodun içinde **her değer SI'dır** (m, kg, s, N, rad). Birim dönüşümü yalnızca
`uwsim/params/units.py` içinde, pint ile yapılır. Konfigürasyondaki her
parametre `value` + `unit` + `source` taşımak zorundadır; `source` eksikse
yükleme hata verir.

## Doğrulama (M5)

Simülasyonun doğruluğu dört bağımsız yolla sınanır; her biri farklı bir
hata sınıfı yakalar:

| yol | ne denetler | nerede |
|---|---|---|
| ikinci uygulama | SIM_SPEC 4.2'nin birebir matris transkripsiyonu | `tests/test_m2m3_crosscheck.py` |
| ikinci integratör | zaman integrasyonu (DOP853 vs RK4) | `uwsim/verify/reference.py` |
| kapalı form | türev fonksiyonunun kendisi, 7 analitik kıyas | `uwsim/verify/benchmarks.py` |
| değişmezlik | çerçeve kovaryansı, öteleme, zaman tersinirliği (referanssız) | `tests/test_invariance.py` |

Buna yakınsama mertebesi ölçümü, enerji/güç dengesi denetimi ve SIM_SPEC
8.3'ün öncelik sırasını sınayan Monte Carlo duyarlılık analizi eklenir.

Raporu üret:

```powershell
python -m uwsim.verify.report
```

Sonuç: [docs/VALIDATION.md](docs/VALIDATION.md). Dosya **üretilir**, elle
düzenlenmemelidir.

### Örnek senaryo

```powershell
python examples/example_scenario.py
```

8 iticili örnek aracı sabit ileri komutla 30 s koşar, `runs/` altına CSV +
meta veri + grafik yazar. Örnek aracın olduğu gibi hâli ileri seyirde Munk
momenti yüzünden pitch'te kararsızdır; betik bunu ve dönme sönümü
artırılmış kararlı hâli yan yana gösterir (bkz. `docs/DECISIONS.md` 42).
