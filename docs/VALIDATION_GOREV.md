# Doğrulama — tam görev kampanyası (2026-12-26)

920 tam görev koşusu, 28 kip, hatasız. Kod: `081afe8` (§7 daha yeni). Bütün çıktılar
`source: sim` etiketi taşır (Madde 7.3.2.3).

Yeniden üretme (aynı tohum aynı sonucu verir; 8 işçiyle ~5 saat)::

    python -m tools.kampanya --seeds 20 --out runs/kampanya/gece.jsonl
    python -m tools.kampanya --seeds 50 --cases <12 ana kip> --out runs/kampanya/gece.jsonl
    python -m tools.kampanya --ozet runs/kampanya/gece.jsonl

Ham veri `runs/` altındadır ve depoya girmez.

> **§3'ün optik satırları ve §5'in ilk iki maddesi eski kod içindir.**
> Objenin neden kaçtığı bulundu ve düzeltildi: §7.

---

## 1. Sonuç

1. **Şamandıra seçilmeli.** 92,0 puan; araca takılı GPS 76,7. Fark 15
   puan (%95 aralık 9-22).
2. **Şamandıranın kablo açısı iyi ölçülmeli.** Kaba ölçüm 19 puan
   götürüyor (12-25).
3. **Pusula kalibre edilmeli.** Şamandırada 11 (5-16), GPS'te 7 (2-12)
   puan. Eski kampanyada tersi görünüyordu
   (`docs/ARASTIRMA_FAZ3_GORSEL_DVL.md` §5.3); burada tekrarlanmadı.
4. **Kamera hızının şamandıralı araçta ölçülebilir katkısı yok**: fark
   −3 (−8 ile +2). Araca takılı GPS'te ise vazgeçilmez: kamera hızı
   olmadan puan 76,7'den 11,3'e düşüyor.
5. **Obje araması dibe yakın yapılmalı.** 6 NTU suda 1,2 m irtifadan
   50 koşunun hiçbirinde obje bulunamadı, 0,4 m'den 23'ünde bulundu.
6. **En büyük açık kalem obje tespiti.** Gerçek optik modelle, 0,4 m'den
   bile koşuların yarısından fazlasında obje kaçıyor.

---

## 2. Koşul

Dip 8 m, akıntı 0,14 m/s (kuzeydoğuya), itki modeli hızı %15 fazla
biliyor, kamera hızı sürenin %30'unda patlamalı olarak yok, obje kurayla
seçilen karede merkezden en çok ±1,5 m uzakta. **Bu değerlerin hepsi
varsayımdır**, ölçüm değil.

Optik kipler dışında tespit basit modelle yapılır: irtifayı ve
bulanıklığı bilmez. O satırların tespit oranı iyimserdir.

---

## 3. Ana kipler (50 koşu)

GP: görev puanı, en çok 100. SP: süre puanı, yalnız beş görev de
biterse. ±: ortalamanın standart hatası. Bonus yok. Sütunlar kalemin
kazanıldığı koşuların payı (%).

| Kip | GP | SP | GP+SP | Tam puan | Kare 1 | Kare 2 | Tespit | İşaret | Varış |
|---|---|---|---|---|---|---|---|---|---|
| Şamandıra, kamera hızı yok | 94,9 ± 1,6 | 25,4 | 120,3 | 39/50 | 100 | 94 | 94 | 80 | 100 |
| **Şamandıra + kamera hızı** | 92,0 ± 2,2 | 27,2 | 119,2 | 36/50 | 96 | 88 | 96 | 80 | 96 |
| Şamandıra, ham pusula | 81,4 ± 2,5 | 14,4 | 95,8 | 19/50 | 96 | 80 | 96 | 68 | 72 |
| Şamandıra, kaba kablo açısı | 73,2 ± 2,9 | 8,6 | 81,8 | 12/50 | 70 | 62 | 96 | 60 | 78 |
| Araca takılı GPS + kamera hızı | 76,7 ± 3,0 | 9,1 | 85,8 | 17/50 | 82 | 48 | 90 | 68 | 90 |
| GPS, ham pusula | 69,6 ± 2,8 | 2,6 | 72,2 | 5/50 | 82 | 26 | 84 | 52 | 92 |
| GPS, kamera %60 kör | 68,9 ± 3,1 | 3,4 | 72,3 | 7/50 | 54 | 40 | 96 | 62 | 88 |
| GPS, kamera hızı yok | 11,3 ± 2,0 | 0,0 | 11,3 | 0/50 | 4 | 0 | 46 | 24 | 0 |
| Yalnız kamera, GPS yok | 41,2 ± 4,2 | 1,5 | 42,7 | 2/50 | 42 | 26 | 80 | 40 | 32 |

Tespit gerçek optik modelle, şamandıra + kamera hızı üzerinde:

| Kip | GP | SP | GP+SP | Tam puan | Kare 1 | Kare 2 | Tespit | İşaret | Varış |
|---|---|---|---|---|---|---|---|---|---|
| 1 NTU, 0,4 m irtifa | 83,5 ± 2,6 | 13,0 | 96,5 | 24/50 | 98 | 90 | 58 | 56 | 96 |
| **6 NTU, 0,4 m irtifa** | 79,4 ± 2,4 | 8,4 | 87,8 | 17/50 | 98 | 86 | 46 | 46 | 96 |
| 6 NTU, 1,2 m irtifa | 67,4 ± 1,1 | 0,0 | 67,4 | 0/50 | 98 | 98 | 0 | 0 | 94 |

Yarışmaya en yakın satır 6 NTU, 0,4 m olandır. Araca takılı GPS gerçek
optik modelle **koşulmadı**.

Yüzeye çıkış bütçesi (5 çıkış, 60 s) hiçbir koşuda aşılmadı; GPS'te en
uzun toplam 50 s. Bitiş süresinin ortancası şamandırada 377 s, GPS'te
448 s. Kampanyanın en iyi koşusu 100 + 45,1 = 145,1 puan (329 s).

---

## 4. Duyarlılık (20 koşu)

Fark, aynı tohumların taban kipiyle eşleştirilmiş farkıdır; köşeli
parantez %95 aralığı.

| Değişen | Şamandıra | Araca takılı GPS |
|---|---|---|
| Akıntı 0 m/s | −6 [−11, −2] | −4 [−12, 4] |
| Akıntı 0,3 m/s | −2 [−4, 0] | +1 [−4, 6] |
| Akıntı 0,5 m/s | 0 [−6, 6] | −8 [−16, 0] |
| İtki modeli hızı %30 az biliyor | −6 [−12, −1] | −10 [−22, 1] |
| İtki modeli doğru | −1 [−6, 3] | +9 [0, 18] |
| İtki modeli hızı %40 fazla biliyor | −11 [−16, −6] | −8 [−16, −1] |
| Dip 5 m | −5 [−11, 0] | 0 [−14, 12] |
| Dip 11 m | −3 [−10, 3] | +6 [−3, 17] |

- **İtki modeli ölçülmeli.** %30-40 hata şamandırada 6-11 puan
  götürüyor; araca takılı GPS'te %15 hata bile ~9 puana mal oluyor
  olabilir. Havuzda hız-itki ölçümü bunu çözer.
- **Şamandıra 0,5 m/s akıntıya kadar puan kaybetmiyor.** Akıntısız suda
  biraz kötü çıkması açıklanmadı; 16 karşılaştırmadan biri olduğu için
  rastlantı da olabilir.
- 20 koşuda 5 puandan küçük farklar bu tabloyla ayırt edilemez.

---

## 5. Puan nerede kayboluyor

**Obje bulunamıyor (optik kipler).** 50 tohumun 21'inde obje berrak
suda da (1 NTU) bulunamadı; suyu berraklaştırmak yalnız 6 koşu
kurtardı. Yani sınır çoğunlukla görüş değil. Olası nedenler şeridin
konum hatası kadar kayması ve objenin kadrajda onay için yeterince uzun
kalmaması; **hangisi olduğu ölçülmedi**.

**İşaret yanlış yere düşüyor (şamandıra).** 48 tespitin 8'inde
işaret karenin dışına düştü: konum hatası ~1 m, obje ise kenara 0,5 m
kadar yakın olabiliyor. Kareler birbirinden 50 m uzakta, yani hangi
karede olunduğu belli. İşareti aranan karenin içine çekmek bu kaybı
kapatır: şamandırada GP 92,0'dan 94,4'e, SP 27,2'den 30,2'ye çıkardı
(kayıtlı koşulardan hesap, **uygulanmadı**).

**Araca takılı GPS kareyi kaçırıyor.** Kare 1'i 3,5 m'den fazla
kaçıran koşulardan dördü yeniden koşulup izlendi (tohum 16, 18, 34, 39).
Dördünde de RTK konumu durakta düzeltiyor (hata en çok 0,3 m), ardından
kamera hızı yaklaşma ve aramanın çoğunda ya da tamamında yok ve hata arama
sonunda 4-6 m'ye çıkıyor. Kare 2 daha zayıf (%48); oraya giderken konum
durağı yok (karar 417), ama bu kaçırmalar ayrıca izlenmedi.

---

## 6. Sınırlar

- Simülasyon sonucudur; araçta ya da havuzda doğrulanmış tek sayı yok.
- Dip derinliği, akıntı, itki hatası, kamera kayıp oranı, şamandıra
  açı hatası, objenin boyu ve kontrastı yer tutucudur.
- RTK hiç yanlış sabitlenmiyor (karar 423).
- Saha yerleşimi (kare konumları) tahmindir; şartname duyurmadı.

---

## 7. Obje neden kaçıyordu (2026-12-26, kararlar 424-426)

Arama zaten bir desendi (biçme), ama araç onu uçamıyordu. Dört neden
bulundu ve düzeltildi:

1. **Hız kamerası arama boyunca kördü.** 0,4 m irtifada kamera dipten
   0,25 m'de, odak sınırı 0,3 m. Konum ~1 m kayıyordu. Arama 0,5 m'ye alındı.
2. **Aşağı bakan kamera modeli yanındaki objeyi görmüyordu** (pruva
   kerterizi kapısı; model hatası).
3. **Araç şeritlere oturmuyordu** (3 m'lik şeritte 6 m bakış mesafesi).
4. **Desen kenardan başlıyordu.** Artık merkezden dışa sarmal; bir an
   görülen objeye dönülüyor.

Ayrıca tespit işareti en yakın karenin içine çekiliyor.

Aynı tohumlarda tam görev, eski kod (`081afe8`) → yeni kod:

| Kip | Koşu | Tespit | GP | SP | Tam puan |
|---|---|---|---|---|---|
| Şamandıra, optik 6 NTU (0,4 → 0,5 m) | 16 | 8 → 11 | 79,4 → 84,4 | 12,1 → 13,7 | 6 → 8 |
| Şamandıra, optik 1 NTU (0,4 → 0,8 m) | 8 | 4 → 7 | 76,2 → 92,5 | 12,2 → 25,5 | 3 → 6 |
| Şamandıra, basit tespit modeli | 8 | 8 → 8 | 96,2 → 93,8 | 28,4 → 28,0 | 6 → 6 |
| Araca takılı GPS, basit tespit modeli | 8 | 8 → 8 | 84,4 → 85,0 | 14,1 → 11,1 | 4 → 3 |

GP+SP farkı 1 NTU'da +30 ± 14, ötekilerde gürültünün içinde (6 NTU: +7 ± 9).
Örnek küçük; 6 NTU'daki iyileşmenin asıl kanıtı kayıtlı izlerdir (karar
424: Kare 1'de %34 → %78). Basit tespit modeli irtifayı bilmediği için o
satırlarda değişim beklenmiyordu.

**Kalan sınır konum hatasıdır.** Desenin hızını ve genişliğini değiştirmek
6 NTU'da tespiti %68-71'in üstüne çıkarmıyor. Şamandıra kablo açısı,
itki ölçümü ve daha yakına netleyen ya da gövdeye gömülü kamera çıkarır.

Yeniden üretme::

    python -m tools.kampanya --cases optik_6ntu --seeds 16 --out runs/kampanya/arama.jsonl
