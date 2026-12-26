# Doğrulama — Faz 2 eki (optik ve tespit)

`docs/VALIDATION.md` `python -m uwsim.verify.report` ile **üretilir**;
bu dosya elle yazıldı çünkü Faz 2'de üç ajan aynı depoda çalıştı ve
`VALIDATION.md` başkasının elindeydi. Birleştirme Faz 2 bittikten sonra.

Kararlar: `docs/DECISIONS_FAZ2_EK.md` (400-413).
Testler: `tests/test_t51_optics.py` (23 iddia).

Yeniden üretme::

    python -m tools.optics_trade                 # §1-§7
    python -m tools.kampanya --cases optik_6ntu optik_1ntu optik_6ntu_yuksek   # §8

Bütün çıktılar `source: sim` etiketi taşır (Madde 7.3.2.3).

> **2026-12-26: yanal tarama ve şerit sayıları eski.** Aşağı bakan kameraya
> yanlışlıkla pruva kerterizi kapısı uygulanıyordu, gerçek tarama daha
> geniş (0,4 m'de ±0,34 m). Önerilen arama irtifası da 0,4 m değil 0,5 m:
> altında hız kamerası kör kalıyor. Karar 424.

---

## 0. Ölçüm düzeneği ve kısayolları

Taban koşul: **6 NTU** (Faz 1 Eksen 8'in liman/koy aralığı 4-8 NTU'nun
ortası), obje 0.30 m / kontrast 0.6 (**ikisi de yer tutucu**, Madde
7.2.1 şekil/boyut/renk duyurmadı), ZED 2i (110° yatay FOV havada,
suda Snell ile 75.8°), 640 px girdi, `n50 = 8` çevrim (COCO 32 px
eşiğinden türetildi), eşik kontrast 0.05 (yer tutucu), fener ayrımı
0.25 m.

> **2026-12-26:** §6-§7'nin bulduğu iki engel kalktı. Tespit artık gerçek
> irtifadan hesaplanıyor (karar 414) ve şerit aralığının 1,5 m tabanı yok
> (karar 419). Aşağıdaki tablolar düzeltmeden **önceki** ölçümdür; görev
> içindeki güncel sonuç `docs/VALIDATION_GOREV.md`'de.

---

## 1. Modelin kendi tutarlılığı (zincirin doğrulanması)

| İddia | Ölçülen | Kaynak |
|-------|---------|--------|
| `c(532) = 0.78038·NTU + 1.67585` | 0 NTU -> 1.676 1/m; 10 NTU -> 9.480 1/m | Gould Denk. 2, R² = 0.96 |
| 4 NTU -> görüş | **1.03 m** | Gould Denk. 1 |
| 8 NTU -> görüş | **0.63 m** | aynı |
| Faz 1'in bağımsız sonucu | liman 4-8 NTU -> 0,5-1 m | i2s, *Sensors* 18:4476, saha ölçümleri |
| `HDV` ile Duntley pratik kuralı `4.8/c` farkı | c = 3, 5, 8 1/m'de **< %12** | iki ayrı gelenek |
| Gould'un örtük eşik kontrastı | `exp(-4.55) = 0.0106` (**insan gözü**) | türetildi |
| Suda FOV (Snell) | 110° -> **75.8°**; 69° -> 50.3° | `n·sin θ_su = sin θ_hava` |
| `tan` yaklaşımının farkı | 69°'de %8, 110°'de **%24** (ve iyimser) | karar 411 |

İki bağımsız kaynağın (Faz 1'in saha/ürün taraması ve Gould'un
regresyonu) aynı sayıya çıkması bu zincirin **ölçülmüş** sayılmasının
gerekçesidir. Test: `test_liman_turbidity_reproduces_faz1_visibility`.

---

## 2. Irtifa — tespitin mümkün olup olmadığı (§0 çıktısı)

P >= 0.5 tespit menzili (yatay m). `0.00` = tespit **hiç** olmuyor.
Eğim 0°.

| irtifa (m) | 1 NTU | 4 NTU | 6 NTU | 8 NTU |
|------------|-------|-------|-------|-------|
| 0.3 | 0.23 | 0.23 | 0.23 | 0.23 |
| 0.5 | 0.39 | 0.39 | 0.39 | 0.15 |
| 0.8 | 0.62 | 0.32 | **0.00** | **0.00** |
| 1.0 | 0.78 | **0.00** | **0.00** | **0.00** |
| 1.5 | 0.77 | **0.00** | **0.00** | **0.00** |
| 2.0 | **0.00** | **0.00** | **0.00** | **0.00** |
| 4.0 | **0.00** | **0.00** | **0.00** | **0.00** |

0.3 m satırı **FOV sınırlı** (koni yatayda yalnız `h·tan(37.9°)` =
0.23 m'ye ulaşıyor), 0.8 m'den sonrası **kontrast sınırlı**.

**Bu tablonun söylediği (karar 406).** `MissionProfile.search_depth =
4.0` m, saha `bottom_depth = 20.0` m, yani arama irtifası **16 m**.
Obje deniz dibine sabitli. Tabloya göre liman suyunda tespit 0.8 m
irtifada bile bitiyor. **30 puanlık kalem mevcut görev profilinde
fiziksel olarak alınamaz.**

Eski zamanlama vekili bunu gizliyordu: irtifayı hiç görmüyor, yalnız
yatay mesafeye bakıyor ve `visibility = 8.0 m` varsayıyor -- Faz 1'in
ölçtüğü 0,5-2 m'nin **4-16 katı**.

---

## 3. Kamera açısı (mekanik sorusu 1)

0.4 m irtifa, 6 NTU. "Pencere" = pruvada P >= 0.5 olan yatay mesafe
aralığı; "yanal yakalama" = objenin şeridin ne kadar yanında olup da
hâlâ tespit edilebildiği.

| eğim (°) | yanal tarama (m) | tespit penceresi (m) | pencere boyu (m) | yanal yakalama (±m) |
|----------|------------------|----------------------|------------------|---------------------|
| 0  | 0.62 | 0.01-0.31 | 0.30 | 0.18 |
| 10 | 0.61 | 0.01-0.44 | 0.43 | 0.27 |
| **20** | **0.59** | **0.01-0.51** | **0.51** | **0.31** |
| 30 | 0.54 | 0.01-0.51 | 0.51 | 0.31 |
| 40 | 0.48 | 0.01-0.51 | 0.49 | 0.31 |
| 50 | 0.40 | 0.09-0.51 | 0.42 | 0.31 |
| 60 | 0.31 | 0.17-0.51 | 0.34 | 0.31 |

### Cevap: **20° (dikeyden öne), kullanılabilir bant 15-30°**

| Büyüklük | 0° | 20° | değişim |
|---|---|---|---|
| Tespit penceresi | 0.30 m | 0.51 m | **+%70** |
| Yanal yakalama | ±0.18 m | ±0.31 m | **+%72** |
| Yanal tarama | 0.62 m | 0.59 m | −%5 |
| Yakın alan kaybı | yok | yok | — |

Mekanizma: aşağı bakan koni 0.4 m irtifada yatayda yalnız 0.31 m'ye
ulaşıyor, kontrast sınırı ise 0.51 m'de -- yani kamera suyun izin
verdiği kadar uzağa **bakmıyor**. Eğim koniyi öne yatırıp aradaki
farkı kapatıyor. 20°'den sonra koni kontrast sınırına dayanıyor,
kazanç **duruyor**; maliyet (`cos(eğim)` ile daralan yanal tarama)
devam ediyor ve 50°'den sonra **yakın alan kayboluyor**: araç objenin
tam üstünden geçerken onu göremez hale geliyor.

**Belirsizlik.** Bu cevap irtifaya bağlı: 0.5 m'de FOV sınırı ile
kontrast sınırı çakışıyor ve eğimin kazancı ±0.18 -> ±0.25 m'ye
(+%39) düşüyor. 0.8 m'de hiç tespit olmadığı için eğim sorusu
anlamını yitiriyor. Yani **önce irtifa kararı verilmeli** (§2), eğim
ondan sonra. Eğimin kendisi `target.contrast` yer tutucusuna
**duyarsızdır** (mekanizma FOV ile kontrast sınırının göreli yeri,
mutlak değerleri değil), bu yüzden üç cevap içinde en sağlamı budur.

---

## 4. Fener lümeni (elektrik sorusu 2)

Gereken lümen (`required_target_lux = 50 lx` yer tutucusu ile):

| menzil (m) | 1 NTU | 4 NTU | 6 NTU | 8 NTU |
|------------|-------|-------|-------|-------|
| 0.3 | 30 | 60 | 95 | 152 |
| 0.5 | 134 | 432 | 943 | **2 059** |
| 0.8 | 717 | 4 667 | 16 268 | 56 703 |
| 1.0 | 1 832 | 19 037 | 90 661 | 431 768 |
| 1.5 | 14 073 | 471 530 | 4 900 649 | 50 932 822 |
| 2.0 | 85 435 | 9 228 317 | 209 305 874 | 4 747 230 595 |

Doygunluk sınaması -- lümen tespit menzilini değiştiriyor mu
(6 NTU, 0.5 m irtifa):

| lümen | 500 | 1 500 | 3 000 | 6 000 | 12 000 |
|-------|-----|-------|-------|-------|--------|
| tespit menzili (m) | 0.389 | 0.389 | 0.389 | 0.389 | 0.389 |

### Cevap: **~2 000 lm (toplam), doygunluk da aynı yerde**

Tasarım noktası 0.5 m menzil, 8 NTU (en kötü gün) -> **2 059 lm**.
İki fenerle ~1 000 lm/fener, ya da marjla 2 × 1 500 lm.

**Doygunluk noktası bu sayının kendisidir** ve bunun nedeni ışığın
geometrisi değil, geri saçılmanın fiziğidir: eş eksenli bir fenerde
objeden dönen ışık da sudan geri saçılan perde ışığı da lümenle
**aynı oranda** ölçeklenir, yani oranları -- kontrast -- sabittir.
Lümenin tek işi pozlamadır. Hedefte 50 lx sağlandıktan sonra eklenen
her lümen **kontrasta sıfır katkı, bataryaya tam maliyet** demektir.
Tablonun değişmeyen satırı tam da bunu gösteriyor ve
`test_lumens_do_not_change_detection_range` bu yapısal seçimi
kilitliyor.

Tablonun ikinci söylediği: **lümenle menzil satın alınamaz.** 1.0 m
menzil 8 NTU'da 431 768 lm ister, 1.5 m 50 milyon lümen. Menzil
suyun işidir, fenerin değil.

**Belirsizlik -- en zayıf cevap bu.** `required_target_lux = 50 lx`
hiçbir ölçüme dayanmıyor; pozlama (f-sayısı, ISO, pozlama süresi,
sensör duyarlılığı) hiç modellenmedi. Gereken lümen bu sayıyla
**doğrusal** ölçeklenir: gerçek eşik 10 lx ise 412 lm yeter, 200 lx
ise 8 236 lm gerekir. Yani cevap **±4 kat** belirsiz ve ölçülmesi
gereken şey basit: kamerayı bilinen aydınlıkta su altına sokup
dedektörün çalıştığı en düşük lux'ü ölçmek. Literatür taramasında
nicel bir "lümen -> menzil" ölçümü **bulunamadı**; bulunan bütün
kaynaklar niteliksel olarak doygunluğu doğruluyor.

---

## 5. Fener yerleşimi (mekanik sorusu 3)

6 NTU, 0.5 m irtifa:

| ayrım (m) | kontrast kazancı (kat) | tespit menzili (m) |
|-----------|------------------------|--------------------|
| 0.00 | 1.000 | **0.000** |
| 0.05 | 1.167 | 0.082 |
| 0.10 | 1.286 | 0.248 |
| 0.15 | 1.375 | 0.326 |
| **0.25** | **1.500** | **0.389** |
| 0.40 | 1.615 | 0.389 (FOV sınırı) |
| 0.60 | 1.706 | 0.389 (FOV sınırı) |

Görünür kontrast, 6 NTU:

| ayrım (m) | C(0.3 m) | C(0.5 m) |
|-----------|----------|----------|
| 0.00 | 0.1078 | 0.0343 |
| 0.25 | 0.1910 (**1.77×**) | 0.0891 (**2.60×**) |
| 0.50 | 0.2142 (**1.99×**) | 0.1078 (**3.14×**) |

### Cevap: **0.25-0.40 m ayrım, kameradan yana ve mümkünse öne; kazanç 1.8-3.1 kat kontrast**

Bu bir ince ayar değil, **tespitin olup olmaması**: eş eksenli fenerde
(ayrım 0) tespit menzili **sıfır** çıkıyor, yani sistem hiç çalışmıyor.
0.10 m ayrım onu 0.25 m'ye, 0.25 m ayrım 0.39 m'ye çıkarıyor. 14 kg'lık
bir araçta zaten mümkün olan tek bant bu.

Kazanç kaç kat: **0.3 m mesafede 1.8 kat, 0.5 m'de 2.6 kat** kontrast
(0.25 m ayrım, eş eksenliye göre). 0.50 m ayrımda 2.0 ve 3.1 kat, ama
tespit menzili artık FOV ile sınırlı olduğu için **puana dönüşmüyor**.

Pratik tavsiye: **0.25 m ayrım, iki fener, kameranın iki yanında,
hafifçe dışa açılı** (hüzme eksenleri kameranın optik ekseniyle
çakışmasın). 0.40 m'nin ötesi modelin doyduğu ve gölgelemenin
başladığı bölge; gölgeleme **modellenmedi**.

**Belirsizlik.** Doygunluk eğrisinin biçimi (`separation_half = 0.25 m`)
yer tutucu; ölçülen yalnız iki uç nokta (bitişik aydınlatma ~1-2
sönüm boyu, ayrılmış ~3 -- USPTO 7940444). `separation_half` 0.10 m
ise 0.25 m ayrım kazancın %71'ini verir, 0.50 m ise %33'ünü. Yani
"ne kadar ayrım yeter" sorusunun cevabı **±2.5 kat** belirsiz --
ama "ayrım gerekli mi" sorusunun cevabı belirsiz değil: eş eksenli
yerleşim ölçülen her parametre setinde tespitsiz kalıyor.

---

## 6. Duyarlılık — hangi girdi ölçülmeden cevap kaç kat yanılabilir

Taban: 6 NTU, 0.4 m irtifa, 20° eğim, tespit menzili **0.514 m**.

| Değiştirilen | Menzil (m) | Kat |
|--------------|------------|-----|
| obje boyu 0.15 m (yarı) | 0.514 | 1.00× |
| obje boyu 0.60 m (iki kat) | 0.514 | 1.00× |
| **obje kontrastı 0.2 (soluk)** | **0.000** | **tespit yok** |
| obje kontrastı 0.9 (siyah) | 0.638 | 1.24× |
| eşik kontrast 0.01 (insan gözü) | 0.638 | 1.24× |
| eşik kontrast 0.10 (kötü dedektör) | 0.246 | 0.48× |
| n50 = 1.0 (insan gözlemci) | 0.514 | 1.00× |
| n50 = 16 (32 px isteyen CNN) | 0.514 | 1.00× |
| obje boyu 0.05 m | 0.456 | 0.89× |
| obje 0.05 m + n50 = 16 | 0.289 | 0.56× |
| **fenersiz (doğal ışık)** | 0.169 | 0.33× |

### Okunuşu

1. **Liman suyunda kontrast sınırlıyor, çözünürlük değil.** Obje boyunu
   iki katına çıkarmak menzili **hiç** değiştirmiyor; 0.30 m obje
   0.5 m mesafede ~30 çevrim veriyor, `n50` ise 8. Çözünürlük ancak
   obje 0.05 m'ye inip dedektör de kötü olursa (n50 = 16) bağlayıcı
   hale geliyor (0.56×). Pratik sonuç: **"obje büyük olsun" beklentisi
   boşa; belirleyici olan rengi** -- ve rengi duyurulmadı.
2. **En tehlikeli bilinmeyen `target.contrast`.** 0.6 yerine 0.2 ise
   tespit **sıfırlanıyor**. Bu, cevabın "kaç kat" değil "var/yok"
   belirsizliği taşıdığı tek parametre.
3. **İkinci tehlikeli `contrast_th`.** 0.01 ile 0.10 arasında menzil
   0.638 ile 0.246 arasında, yani **2.6 kat**.
4. **Birleşik belirsizlik.** Dejenere (sıfır) hali dışarıda tutulursa
   ölçülen menzil 0.169-0.638 m, yani **3.8 kat**. Dejenere hali de
   sayılırsa cevap sonsuz belirsiz: sistem hiç çalışmayabilir.
5. Menzil kontrast sınırındayken kapalı biçimi
   `R = k_ışık · ln(C0/C_eşik) / (c − Kd)`, yani belirsizlik
   `ln(C0/C_eşik)` üzerinden giriyor: C0 ∈ [0.2, 0.9] ve
   C_eşik ∈ [0.01, 0.10] -> çarpan [0.69, 4.50], **6.5 kat**.

### Ölçülmesi gereken, önem sırasıyla

| # | Ölçüm | Nasıl | Neyi açar |
|---|-------|-------|-----------|
| 1 | Yarışma sahasının **bulanıklığı** (NTU) | 60 USD'lik bulanıklık ölçeri suya daldır | Bütün tablo. Tek sayı. |
| 2 | Dedektörün **eşik kontrastı** | Bilinen kontrastlı hedefleri artan mesafede çek, YOLO'yu koştur | 2.6 kat |
| 3 | Objenin **kontrastı** | Şartname duyurusunu bekle (Madde 7.2.1) | var/yok |
| 4 | **Pozlama eşiği** (lux) | Kamerayı bilinen aydınlıkta su altına sok | Lümen cevabının 4 katı |
| 5 | Ayrımın **doygunluk ölçeği** | Aynı sahneyi 0.05-0.50 m ayrımda çek, kontrast ölç | 2.5 kat |

Dikkat: 1 numara **en ucuz ve en etkili** ölçüm. Bulanıklık 1 NTU
çıkarsa tespit 1.0 m irtifada mümkün; 8 NTU çıkarsa 0.5 m'de bile zor.

---

## 7. Arama deseninin tespite etkisi

`square_search` 4 m'lik karede üretilen şeritler:

| istenen `lane_spacing` (m) | üretilen şerit | gerçek aralık (m) |
|---|---|---|
| 4.0 | 3 | 1.50 |
| 1.5 | 3 | 1.50 |
| 1.0 | 3 | 1.50 |
| 0.8 | 3 | 1.50 |
| 0.6 | 3 | 1.50 |
| 0.3 | 3 | 1.50 |

**Ölçülen kusur:** `uwsim/mission/autonomy.py:square_search` içindeki
`spacing = max(1.5, profile.lane_spacing)` tabanı yüzünden şerit
aralığı **1.5 m'nin altına inemiyor**. Optik 0.5-0.6 m istiyor
(aşağıda). Desen bunu üretemez. Düzeltme `autonomy.py`de ve o dosya
Faz 2 boyunca başka bir ajanın elindeydi; **sıradaki iş**.

Kapsama (eğim 20°, 6 NTU, desen 3 şerit / 1.5 m aralık):

| irtifa (m) | yanal yakalama (±m) | merkez varsayımıyla | obje düzgün dağılımlıyken | tam kapsama için gereken şerit |
|---|---|---|---|---|
| 0.4 | 0.31 | **%100** | **%47** | 7 |
| 0.5 | 0.25 | **%100** | **%38** | 8 |

### Okunuşu

**Merkez varsayımıyla kapsama %100 ve bu bir tesadüf değil, karar
232'nin eseri.** `autonomy._run_detection` hedefi kare **merkezinde**
varsayıyor (obje konumu `TBD`, Madde 7.2.1) ve karar 232 şerit
sayısını tek sayıya yuvarladığı için ortadaki şerit merkezden geçiyor.
Yani bugünkü simülasyonda tespit, desen iyi olduğu için değil,
**hedefin desenin tam üstüne konduğu için** oluyor.

**Obje konumu duyurulduğunda (ya da kare içinde rastgele konduğunda)
kapsama %47'ye düşüyor.** Üç şerit, 1.5 m aralıkla, ±0.31 m yakalama
ile karenin yarısından azını tarıyor. Kalan %53'te tespit olasılığı
**sıfır** -- 30 puan tamamen gidiyor.

Bu, karar 232 ve 233'ün aynı dersinin üçüncü tekrarı: **desen yalnız
kapsamaya göre değil, hedefin görüş konisine ne zaman girdiğine göre
seçilmeli.** Faz 0 ajanının 4 m'lik karede bulduğu kusurlar
(kararlar 232, 233) desenin **kerteriz** tarafını düzeltti; bu ölçüm
**menzil** tarafının hâlâ bozuk olduğunu gösteriyor.

Gereken: 7 şerit, 0.57 m aralık, 0.4 m irtifa. Desen uzunluğu 3
şeritten 7'ye çıkınca yol 3 × 3 m = 9 m'den 7 × 3 m = 21 m'ye çıkıyor;
arama hızı 0.25 m/s'de **84 s**, iki kare için 168 s. 600 s'lik görev
bütçesinde yer var ama faz zaman aşımları (120 s/kare) **yetmez**:
onlar da yükseltilmeli.

---

## 8. Monte Carlo — 30 puanlık kalemin gerçek getirisi

Bu ölçüm hiç koşulmadı ve yerini `tools/kampanya.py` aldı: eski betik
aracı 16 m irtifada uçuruyordu, orada kamera objeyi göremez. Optik
kiplerin sonucu `docs/VALIDATION_GOREV.md`'de.

---

## 9. Testler

`tests/test_t51_optics.py` -- 23 iddia, hepsi geçiyor.

Sınanan **biçim**, yer tutucu değerler değil:

- Gould Denk. 2 birebir; negatif NTU reddi
- Faz 1 ile bağımsız uyuşma (§1)
- `HDV` ile `4.8/c` kuralının %12 içinde uyuşması
- Gould'un örtük eşik kontrastının 0.0106 çıkması
- Snell daralması ve `tan` yaklaşımının dar FOV'da yakınsaması
- Tarama genişliğinin irtifayla doğrusal, eğimle `cos` ölçeklenmesi
- Çevrim sayısının `1/R` ve `sin(grazing)` ile ölçeklenmesi
- Beer-Lambert: iki kat mesafe -> kontrastın karesi
- Ayrım kazancının doygunluğu ve üst sınırı aşmaması
- TTP geçiş işlevinin `x = 1`de tam 0.5 vermesi ve monotonluğu
- `required_lumens`in `target_illuminance`in tam tersi olması
- **Lümenin tespit menzilini değiştirmemesi** (karar 408)
- Adım boyutundan bağımsızlık (karar 149 korunuyor)
- FOV dışında olasılığın sıfırlanması
- **Mevcut görev profili irtifasında tespitin imkânsızlığı** (karar 406)
- Eğim kazancının kontrast sınırında doyması (karar 407)
- Kontrastın çözünürlükten önce bağlaması (karar 410)
- Yanlış pozitifin bulanıklıkla artması
- `source: sim` etiketi
- `DetectionTracker`ın değişmeden çalışması (karar 403)
- Varsayılan kipin `surrogate` kalması (karar 402)
- Bütün `*Spec` sınıflarının girdi doğrulaması
