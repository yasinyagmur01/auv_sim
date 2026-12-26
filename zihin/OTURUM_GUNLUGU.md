# Oturum günlüğü

## 2026-12-26

- Yarım kalan iş `cd377ac` ile commit'lendi; tam test 52 dakikadan ~10 dakikaya indi (8 paralel süreç).
- Mekanik ve elektrik ekipleri için öncelik sıralı istek formu: `docs/ekip/`.
- Görsel ikiz: `tools/gorsel_ikiz.py`, `viewer/`.
- Görev puanını şişiren ve navigasyonu bozan hatalar bulundu, düzeltildi (kararlar 414-423): tespit artık gerçek konumdan, puan yalnız su altından çıkışa, GPS durakları çalışıyor, itki modeli dönüşü biliyor, RTK konumu reddedilmiyor.
- Kampanyalar `tools/kampanya.py`de toplandı; kesilirse kaldığı yerden sürer.
- 920 koşuluk kampanya bitti (`docs/VALIDATION_GOREV.md`): şamandıra 92, araca takılı GPS 77 puan; en büyük açık kalem obje tespiti.
- Objenin neden kaçtığı bulundu ve düzeltildi (kararlar 424-426): hız kamerası 0,4 m'de kördü, görüş konisi yanlıştı, araç şeritleri takip edemiyordu. Arama artık merkezden dışa sarmal. 6 NTU'da tespit 8/16'dan 11/16'ya, 1 NTU'da 4/8'den 7/8'e.
