# Doğrulama raporu — Faz 1 eki

`docs/VALIDATION.md`'nin **ekidir**; o dosya `python -m uwsim.verify.report`
ile üretiliyor ve bu oturumda başka bir ajanın elindeydi, o yüzden ölçümler
ayrı tutuldu. Kararların gerekçeleri `docs/DECISIONS_FAZ1_EK.md`'de.

Yeniden üretme:

```powershell
python -m tools.faz1_kampanya --butce --json runs/faz1/butce.json
python -m tools.faz1_kampanya --seeds 50 --duration 600 --workers 18 `
    --cases taban model model_akinti samandira samandira_akissiz `
            samandira_acisiz samandira_kerteriz_ham --json runs/faz1/kipler.json
python -m tools.faz1_kampanya --seeds 20 --duration 600 --workers 18 `
    --sweep azimut kablo kerteriz akinti gorus --json runs/faz1/tarama.json
```

> **Uyarı — bu belgedeki SP sayıları yeni tanıma aittir.** Şartname
> okunduktan sonra süre puanı yalnızca Tablo 3'ün **tamamını** bitiren
> koşulara veriliyor (karar 228). `docs/HANDOVER.md` ve `docs/VALIDATION.md`
> içindeki eski SP sayılarıyla (36.47, 33.67, 29.91) **karşılaştırılamaz**.
> Kare boyu da 10 m'den 4 m'ye düzeltildi (Faz 0), yani karar 226'nın dalga
> tablosu ve karar 214'ün hard-iron tablosu da bu sayılarla kıyaslanamaz.

---

## 1. Kerteriz hatası taraması (hesap, koşu değil)

`uwsim.verify.report.heading_bias_sweep()`. Ölü hesapta yanal hata
`yol × sin(θ)`; bacak 300 m (600 s görev, ~0,5 m/s). Üçüncü sütun o açının
eşdeğer sert-demir ofseti (`|m_yatay|·tan θ`, yatay alan 25598 nT) — yani
`sensors.mag.hard_iron`ın enine büyüklüğü.

| kerteriz hatası | 300 m'de yanal hata | eşdeğer hard-iron | 4 m tutar mı |
|---|---|---|---|
| **0,57°** (MAGYC sonrası, ölçülmüş) | **2,98 m** | 255 nT | **EVET** |
| 1,3° | 6,8 m | 581 nT | hayır |
| 2,66° (MAGYC benzetimi) | 13,9 m | 1189 nT | hayır |
| **6,21°** (ham, ölçülmüş) | **32,5 m** | 2785 nT | hayır |

İki uç da arXiv:2410.13827'nin **saha** verisinden: MBARI ROV *Doc Ricketts*,
VN-100 **MEMS** IMU (bizim sınıfımız, FOG değil). Eşlik eden makale ölü hesap
konum hatasını %10 -> %0,5 veriyor.

**Okunacak tek cümle:** kerteriz kalibrasyonu 300 m'lik bacakta on kat
kazandırıyor, bedava, ve kalibre edilmemiş hâlde 4 m yarıçabı tutturmanın
**hiçbir** yolu yok — ne DVL, ne şamandıra. Bu yüzden kerteriz, mimarinin
Katman 4'ü değil ön koşuludur.

**Modellenmeyen:** kalibrasyonun kendi yordamı. Elipsoit uydurma, dar hareket
aralığında ham veriden bile kötü sonuç veriyor (50,842° > 28,864°, aynı
makalenin Tablo I'i) ve simülasyon kalibrasyonu ideal varsayıyor.

---

## 2. Şamandıra hata bütçesi (ölçüm zinciri, görev koşusu değil)

`python -m tools.faz1_kampanya --butce`. Araç 5 m derinlikte, 0,6 m/s seyirde;
açı sensörü σ'sı 1°, `offset_fraction` 0,02, şamandıra GPS'i RTK (0,02 m).
`alfa` kablonun dikeyden açısı, `ofset` şamandıranın araçtan yatay uzaklığı
(kablo statiğinden, uydurma değil).

### 2.1 Bölüm boyu × azimut hatası

| bölüm | ofset | alfa | azimut σ | rms | p95 | p95 ≤ 4 m |
|---|---|---|---|---|---|---|
| 8 m | 6,19 m | 51,1° | 0° | 0,28 | 0,55 | **EVET** |
| 8 m | 6,19 m | 51,1° | 5° | 0,61 | 1,14 | **EVET** |
| 8 m | 6,19 m | 51,1° | 10° | 1,12 | 2,20 | **EVET** |
| 8 m | 6,19 m | 51,1° | 30° | 3,14 | 6,25 | hayır |
| **12 m** | 10,64 m | 64,8° | 0° | 0,55 | 1,09 | **EVET** |
| **12 m** | 10,64 m | 64,8° | 5° | 1,09 | 1,96 | **EVET** |
| **12 m** | 10,64 m | 64,8° | **10°** | **1,94** | **3,79** | **EVET (sınırda)** |
| **12 m** | 10,64 m | 64,8° | 30° | 5,41 | 10,73 | hayır |
| 20 m | 18,02 m | 74,5° | 0° | 1,21 | 2,02 | **EVET** |
| 20 m | 18,02 m | 74,5° | 5° | 2,00 | 3,47 | **EVET** |
| 20 m | 18,02 m | 74,5° | 10° | 3,37 | 6,44 | hayır |
| 50 m | 37,10 m | 82,3° | **0°** | **5,20** | 11,21 | hayır |
| 100 m | 54,69 m | 84,8° | 0° | 12,67 | 27,13 | hayır |

**Üç sonuç, üçü de araştırmanın söylemediği.**

1. **Tek parça 50 m kablo yöntemi çökertiyor — azimut mükemmel olsa bile.**
   Araştırma §8.7 bunu yalnız azimut hatasına bağlıyordu ("%5'te 2 m sınırı
   L = 40 m'de dolar"). Ölçüm başka bir mekanizma gösteriyor: 50 m'lik bölümde
   kablo neredeyse yatay (alfa 82,3°) ve `r = h·tan(α)` dönüşümü orada
   patlıyor — `dr/dα = h·sec²α`, sec²(82,3°) = 54,9. 1°'lik açı hatası
   5 m derinlikte **4,8 m** yarıçap hatasına dönüşüyor. Bu, azimuttan
   bağımsız ve düzeltilemez bir geometri sorunudur.
   **Tasarım sonucu: şamandıraya giden bölüm kısa ve DİK tutulmak zorunda.**
   Şartnamenin ≥50 m'lik kablosunun geri kalanı yüzeyde gevşek kalmalı.
2. **12 m bölüm + 10° azimut hatası tam sınırda** (p95 = 3,79 m, bütçe 4 m)
   ve o bütçenin tamamını yiyor: ölü hesaba, sabitlemeler arası sürüklenmeye
   ve kerterize pay kalmıyor.
3. Araştırmanın verdiği "%2-5" bandı bizim geometrimizde **mutlak** bandıyla
   (0,5-1,5 m) çelişiyor; ayrıntı karar 323'te.

### 2.2 Derinliğin etkisi (bölüm 12 m, azimut 10°)

| derinlik | ofset | alfa | rms |
|---|---|---|---|
| 2 m | 11,49 m | 80,1° | 2,15 |
| 3 m | 11,29 m | 75,1° | 2,07 |
| 5 m | 10,64 m | 64,8° | 1,94 |
| 8 m | 8,79 m | 47,7° | 1,58 |
| 10 m | 6,57 m | 33,3° | 1,20 |
| 11 m | 4,79 m | 23,5° | 0,90 |

**Derin seyir şamandıra ölçümünü iyileştiriyor** (alfa düşüyor, hem ofset hem
`sec²α` küçülüyor): 2 m'de 2,15 m, 11 m'de 0,90 m. Bu, kamera tabanlı hız
yardımının istediğinin **tam tersi**: akışın kilidi 0,5-2 m irtifa istiyor,
yani 20 m dipte 18-19,5 m derinlik. İkisi aynı yönde çalışıyor (derin =
hem iyi şamandıra hem akış kilidi), yani çakışma yok — ama profil ikisini
birden gözetmek zorunda ve bu `MissionProfile.cruise_altitude`'un neden
`cruise_depth` yerine kullanılması gerektiğinin ikinci gerekçesi.

### 2.3 Açı sensörünün payı (bölüm 12 m, derinlik 5 m, azimut 0°)

| açı σ | rms |
|---|---|
| 0° | 0,25 m |
| 0,5° | 0,35 m |
| 1° | 0,55 m |
| 2° | 0,90 m |
| 5° | 1,58 m |

`sec²α = 5,5` bu geometride. Açı sensörü **ikinci** kalemdir: 1°'lik bir
BNO055 düğümü 0,55 m veriyor, aynı geometride 10°'lik azimut hatası 1,94 m.
Para azimuta harcanmalı, açı çözünürlüğüne değil.

---

## 3. Uçtan uca Monte Carlo — 4 m tutuyor mu

Buradaki kampanya düzeltmelerden önceki kodla koşuldu; puanları şişkindi
(kararlar 414-421) ve bu yüzden aktarılmadı. Güncel sonuç:
`docs/VALIDATION_GOREV.md`.

---

## 4. Duyarlılık sıralaması

Güncel duyarlılık ölçümü `docs/VALIDATION_GOREV.md`'de.

---

## 5. Bu ölçümlerin kapsamadığı

1. **Kalibrasyonun yordamı** (karar 311): elipsoit uydurmanın dar hareket
   aralığındaki başarısızlığı modellenmiyor, kalibrasyon ideal varsayılıyor.
2. **Kablo açısı sensörünün su altındaki gerçek doğruluğu**: tek bulgu bir
   forum anekdotu; Viel ve ark. 2023'ün sayıları okunamadı.
3. **Şamandıranın araç izinden gerçek sapması**: hiçbir kaynakta yok,
   `azimuth_sigma` bu yüzden süpürülüyor, varsayılan değeri bir iddia değil.
4. **Dalga**: bütün koşular `configs/environments/sea.yaml` (dalgasız). Dalga
   şamandıranın hem GPS'ini hem kablo açısını salar ve bu modellenmiyor;
   `sea_wave.yaml` ile koşmak ayrı bir iş.
5. **Nesne tespiti** kapsam dışı (başka ajanda): tespit kalemleri
   zamanlama vekiliyle geliyor, optik modelle değil.
6. **Kablonun araca uyguladığı kuvvet** bu koşularda **yok**:
   `MissionSetup.extra_sources` boş. Araştırma §8.6 toplam ~7 N @ 0,5 m/s
   veriyor (14 kg gövdenin kendi sürüklemesiyle aynı mertebede) ve kablo
   akışa enine yatarsa 61,5 N, strumming'le 179 N. Yani **görev süresi
   bu koşularda iyimser**; `CableForce` eklenerek yeniden koşulmalı.
