# Durum

**2026-12-26.** Puanı şişiren hatalar düzeltildi, görsel ikizin ilk
sürümü ve ekip istek formları hazır, 920 koşuluk kampanya bitti. Obje
arama düzeltildi (kararlar 424-426).
Ayrıntı: `docs/VALIDATION_GOREV.md`.

Ortalama görev puanı (100 üzerinden, 50 koşu; dip, akıntı ve itki hatası
**varsayım**):

| Kip | Puan |
|---|---|
| Şamandıra + kamera hızı + itki modeli | 92 |
| Araca takılı GPS + kamera hızı + itki modeli | 77 |
| Şamandıra, tespit gerçek optik modelle (6 NTU) | 79 → 84 (arama düzeltmesi, 16 koşu) |
| Şamandıra, tespit gerçek optik modelle (1 NTU) | 76 → 92 (arama düzeltmesi, 8 koşu) |

## Sıradaki

1. Son başvuru: 10 Ocak 2027. Konum yöntemi (şamandıra önerisi) ekipçe karara bağlansın.
2. Hız kamerasının en yakın netleme mesafesi ve gövdedeki yeri ölçülsün: 0,3 m odak sınırı tahmin, aramanın irtifasını o belirliyor.
3. Ekiplerden gelen ilk ölçümleri (`docs/ekip/istekler.html`; önce itki eğrisi) `configs/` içine gir.
4. Kalan tespit kaybı konum hatasından: kablo açısı doğruluğu. Desen tavanında (karar 424).
5. Yeni kodla 50 tohumluk ana kipler bir gece koşulsun; §3 tablosu eski kodun.
