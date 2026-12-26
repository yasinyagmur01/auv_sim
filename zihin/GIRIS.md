# auv_sim — giriş

TEKNOFEST 2027 İnsansız Su Altı (İleri Kategori) aracının simülasyonu.
Python paketi `uwsim`: 6 serbestlik dereceli araç, sensörler, konum
kestirimi, kontrol, görev ve puanlama. Yarışma yazılımına **import
edilmez**: ekranda simüle veri görülürse maç puanı 0, tekrarı
diskalifiye (Madde 7.3.1, 7.3.2.3).

| Ne | Nerede |
|---|---|
| Araç, ortam, sensör, saha ayarları | `configs/` |
| Görev akışı, güdüm, puanlama | `uwsim/mission/` |
| Konum kestirimi (ESKF) ve kontrol | `uwsim/autonomy/` |
| Kamera ve su optiği | `uwsim/perception/`, `uwsim/mission/detection.py` |
| Görev kampanyası | `tools/kampanya.py` |
| Görsel ikiz (three.js) | `tools/gorsel_ikiz.py`, `viewer/`, `uwsim/io/replay.py` |
| Mekanik ve elektrik ekiplerinden istekler | `docs/ekip/istekler.html`, `.pdf` |
| Kararlar | `docs/DECISIONS.md`, `docs/DECISIONS_FAZ1_EK.md`, `docs/DECISIONS_FAZ2_EK.md` |
| Ölçüm sonuçları | `docs/VALIDATION*.md` |

## Hızlı başlangıç

```powershell
python -m pip install -e ".[dev]"
python -m tools.gorsel_ikiz --kip samandira --seed 1 --ac
python -m tools.kampanya --cases samandira --seeds 8 --out runs/kampanya/deneme.jsonl
python -m tools.kampanya --ozet runs/kampanya/deneme.jsonl
```

Test paketi tek süreçte uzun sürer; dosyaları paralel koş (en çok 8),
`tests/test_t42_t43_performance.py` tek başına ve en sonda.
