"""uwsim — araç ve görevden bağımsız su altı aracı simülasyon platformu.

Dahili birimler her zaman SI'dır (m, kg, s, N, rad). Birim dönüşümü yalnızca
parametre yükleyicide (`uwsim.params.loader`) yapılır.

YARIŞMA UYARISI: Bu paket yalnızca simülasyondur ve TEKNOFEST yarışma
yazılımına import edilmemelidir (Şartname Madde 7.3.1 ve 7.3.2.3: Komuta
Kontrol ekranında simüle veri tespiti maç puanını sıfırlar). Paketin ürettiği
her çıktı dosyasının meta verisinde `source: sim` alanı bulunur.
"""

__version__ = "0.1.0"

SOURCE_TAG = "sim"
