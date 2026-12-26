# Durum

**2026-12-26.** Puanı şişiren hatalar düzeltildi, görsel ikizin ilk
sürümü ve ekip istek formları hazır. Gece kampanyası bu kodla koşuyor:
`runs/kampanya/gece.jsonl`.

8 tohumluk denemelerin ortalama puanı (8 m dip, 0,14 m/s akıntı, itki
modeli %15 yanlış, kamera zamanın %30'unda kör; hepsi **varsayım**):

| Kip | Puan |
|---|---|
| Şamandıra + kamera + itki modeli | 96 |
| Araca takılı GPS + kamera + itki modeli | 84 |
| Şamandıra, tespit gerçek optik modelle (6 NTU) | 74 |

## Sıradaki

1. Gece kampanyasının sonucunu oku: `python -m tools.kampanya --ozet runs/kampanya/gece.jsonl`, sonra `docs/VALIDATION_GOREV.md`.
2. Ekiplerden gelen ilk ölçümleri (`docs/ekip/istekler.html`) `configs/` içine gir; varsayımların yerini alsın.
3. Son başvuru: 10 Ocak 2027.
