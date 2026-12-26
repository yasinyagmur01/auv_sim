# Oturum günlüğü

## 2026-12-26

- Yarım kalan iş `cd377ac` ile commit'lendi; tam test 52 dakikadan ~10 dakikaya indi (8 paralel süreç).
- Mekanik ve elektrik ekipleri için öncelik sıralı istek formu: `docs/ekip/`.
- Görsel ikiz: `tools/gorsel_ikiz.py`, `viewer/`.
- Görev puanını şişiren ve navigasyonu bozan hatalar bulundu, düzeltildi (kararlar 414-423): tespit artık gerçek konumdan, puan yalnız su altından çıkışa, GPS durakları çalışıyor, itki modeli dönüşü biliyor, RTK konumu reddedilmiyor.
- Kampanyalar `tools/kampanya.py`de toplandı; kesilirse kaldığı yerden sürer.
- 920 koşuluk kampanya bitti (`docs/VALIDATION_GOREV.md`): şamandıra 92, araca takılı GPS 77 puan; en büyük açık kalem obje tespiti.
