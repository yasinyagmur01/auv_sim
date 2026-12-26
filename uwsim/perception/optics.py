"""Su altı optiği ve tespit olasılığı modeli.

`uwsim.mission.detection.DetectionModel` bir **zamanlama** vekilidir:
"nesneyi 3 saniyede değil 15 saniyede bulursam kaç puan kaybederim"
sorusunu sorar ve bir algılama başarımı iddiası içermez (karar 149-152,
SIM_SPEC_2 §8.2). Bu modül onun yerine geçebilen bir **olasılık**
modelidir ve şartnamenin 100 puanının **30'unu** (Tablo 3: tespit +
doğru kare) simülasyona sokar.

Zincir
------
Her adım ayrı bir işlevdir, her birinin kaynağı kendi docstring'inde::

    bulanıklık (NTU)  --(1)-->  ışın sönüm katsayısı c (1/m)
    c                 --(2)-->  görünür kontrast C(r) = C0·exp(-(c-Kd)·r/k_isik)
    geometri          --(3)-->  objenin piksel cinsinden boyu n_px
    n_px              --(4)-->  hedefteki çevrim sayısı N = n_px/2
    N ve C(r)         --(5)-->  tespit olasılığı P (kare başına)
    P                 --(6)-->  tespit oranı lambda (1/s), Δt'den bağımsız

6. adım zorunlu: doğrudan "her adımda P olasılıkla tespit" demek sonucu
integrasyon adımına bağlı yapar (karar 149). Oran biçiminde beklenen
tespit süresi `1/lambda`dır ve Δt'den bağımsızdır.

Hangi sayı ölçülmüş, hangisi yer tutucu
---------------------------------------
Her alanın `source` değeri bunu söyler. Özet:

* **ÖLÇÜLMÜŞ (literatür):** `c`-NTU bağıntısı (R² = 0.96), yatay görüş
  menzili bağıntısı, suda kırılmanın FOV'u daraltması (n = 1.333),
  TTP/Johnson geçiş olasılığı biçimi, COCO küçük-obje eşiği (32 px).
* **TÜRETİLMİŞ (ölçüm değil, iki ölçümün tutarlılığından):** `Kd/c`
  oranı 0.1, aydınlatma ayrımı kazancı `separation_gain_max` 1-3 aralığı,
  `n50_cycles` = 8 (COCO eşiğinden).
* **YER TUTUCU (hiçbir ölçüm yok):** `independent_hz`, `contrast_th`,
  yanlış pozitif oranının mutlak değeri, objenin kendi kontrastı ve
  boyu (şekil/boyut/renk **duyurulmadı**, Madde 7.2.1).

Neyi modellemiyoruz
-------------------
1. **Dalga boyu ayrımı yok.** `c` tek sayı; gerçekte kırmızı yeşilden
   çok daha hızlı söner. Obje **rengi duyurulmadığı** için (Madde
   7.2.1) renge özel bir kanal eklemek sahte kesinlik olurdu.
2. **Hüzme profili yok.** Fener tek bir koni; merkez ile kenar
   arasındaki şiddet farkı modellenmiyor.
3. **Gölgeleme yok.** Fener kameradan ayrıldıkça geri saçılma düşer ama
   objenin kendi gölgesi detay yer; `separation_gain_max`ın üst sınırı
   bunu dolaylı temsil eder, açıkça hesaplanmaz.
4. **Hareket bulanıklığı, odak ve pozlama yok.** Araç 0.3 m/s'de ve
   1/60 s pozlamada 5 mm yol alır; 1 m mesafede bu bir pikselin
   altındadır, o yüzden ihmal makul -- ama ölçülmedi.
5. **Dedektörün kendisi yok.** `n50_cycles` tek bir sayıyla bütün bir
   CNN'in çözünürlük duyarlılığını temsil eder.
6. **Yanlış pozitifin konumu yok.** Oran verilir, nereye işaretlendiği
   verilmez; "yanlış karede işaretleme" puanı bu yüzden hâlâ
   `uwsim.mission.scoring` içinde kestirim hatasından okunur.

Kaynaklar
---------
* Gould v.d., *Remote Sens.* **12**(3):553 (2020), Denk. 1-2:
  `c(532) = 0.78038*NTU + 1.67585` (R² = 0.96) ve
  `HDV = 4.55/[0.9*c(532) + 0.081]` m. Mississippi Sound, Mart-Nisan
  2018; **saha özgü**.
* Duntley (1952) kontrast azalma yasası; Zaneveld & Pegau, *Opt.
  Express* **11**:2997 (2003) -- Gould Denk. 1'in atfedilen kaynağı
  (doğrulanamadı: dergi sayfası otomatik erişime kapalı).
* Scripps Visibility Lab SIO 59-39 (1959): öngörülen görüş menzili
  15.2 ft, ölçülen ortalama 15.6 ft -- yasanın saha doğrulaması.
* Johnson (1958) ölçütü ve NVESD TTP geçiş işlevi; Driggers, Taylor,
  Krapels, *Opt. Eng.* **46**(3):033201 (2007), su altı mayın N50/N90.
* MS-COCO küçük obje tanımı: alan <= 32x32 piksel.
* USPTO 7940444: bitişik aydınlatma ~1-2 sönüm boyu, ayrılmış
  aydınlatma ~3 sönüm boyu çalışır.
* Jordt-Sedlazeck & Koch (ECCV): düz port arkasında efektif odak
  uzaklığı suyun kırılma indisiyle çarpılır, n = 1.334.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

#: Her çıktı bu etiketi taşır (Madde 7.3.2.3).
SOURCE_TAG = "sim"

#: Suyun kırılma indisi. Düz port arkasında efektif FOV'u daraltır.
#: ÖLÇÜLMÜŞ: Jordt-Sedlazeck & Koch, n = 1.334; ekibin raylib
#: projesindeki `CameraProfile.h` aynı sabiti 1.33 ile kullanıyor.
#: Dalga boyuna zayıf bağlı (mavi ~1.34, kırmızı ~1.33); tek değer.
WATER_IOR = 1.333

#: Gould v.d. Denk. 2: c(532) = NTU_SLOPE*NTU + NTU_INTERCEPT, R² = 0.96.
#: ÖLÇÜLMÜŞ ama **saha özgü** (Mississippi Sound, dip resüspansiyonu
#: baskın). Kesişim sıfır değil: 0 NTU'da bile c = 1.68 1/m çıkıyor,
#: yani bağıntı berrak suya **ekstrapole edilemez**.
NTU_SLOPE = 0.78038
NTU_INTERCEPT = 1.67585

#: Gould v.d. Denk. 1: HDV = HDV_NUM/(HDV_SLOPE*c + HDV_OFFSET), metre.
HDV_NUM = 4.55
HDV_SLOPE = 0.9
HDV_OFFSET = 0.081


def attenuation_from_turbidity(ntu: float) -> float:
    """Bulanıklıktan (NTU) ışın sönüm katsayısı `c` (1/m).

    ÖLÇÜLMÜŞ: Gould v.d. (2020) Denk. 2, R² = 0.96:
    `c(532) = 0.78038*NTU + 1.67585`.

    Sınırı: bağıntı tek bir sahanın (Mississippi Sound) askıdaki
    sediman bileşimine bağlı ve kesişimi sıfır değil. Liman/koy suyu
    için doğru **mertebeyi** verir, kalibrasyonu vermez.

    Bağımsız doğrulama: Faz 1 (Eksen 8) bambaşka kaynaklardan "liman
    4-8 NTU -> görüş 0,5-1 m" buluyordu. Bu bağıntı + görüş denklemi
    4 NTU'da 1.03 m, 8 NTU'da 0.63 m veriyor. İki bağımsız yol aynı
    sayıya çıkıyor; modelin bu halkası yer tutucu **değil**.

    Args:
        ntu: Bulanıklık (NTU). Negatif olamaz.

    Returns:
        Işın sönüm katsayısı (1/m).
    """
    value = float(ntu)
    if value < 0.0:
        raise ValueError("bulanıklık negatif olamaz")
    return NTU_SLOPE * value + NTU_INTERCEPT


def horizontal_visibility(c: float) -> float:
    """Işın sönüm katsayısından yatay dalgıç görüş mesafesi (m).

    ÖLÇÜLMÜŞ: Gould v.d. (2020) Denk. 1, `HDV = 4.55/[0.9*c + 0.081]`.

    Bağımsız doğrulama: Duntley geleneğinde eşik kontrast 0.05 için
    `c*r ~ 3`, pratik dalgıç kuralı `r ~ 4.8/c`. Bu denklem c = 5
    1/m'de 0.99 m, `4.8/c` ise 0.96 m veriyor -- iki ayrı gelenek %5
    içinde uyuşuyor. Sabitin 3 ile 4.8 arasında değişmesi **eşik
    kontrastın** ve "menzil" tanımının farkıdır, modelin belirsizliği
    değil.

    Args:
        c: Işın sönüm katsayısı (1/m), pozitif.

    Returns:
        Yatay görüş mesafesi (m).
    """
    value = float(c)
    if value <= 0.0:
        raise ValueError("sönüm katsayısı pozitif olmalı")
    return HDV_NUM / (HDV_SLOPE * value + HDV_OFFSET)


def underwater_half_fov(half_fov_air: float, ior: float = WATER_IOR) -> float:
    """Havada ölçülmüş yarım görüş açısının sudaki karşılığı (rad).

    ÖLÇÜLMÜŞ: düz port arkasında Snell kırılması,
    `n·sin(theta_su) = sin(theta_hava)`. n = 1.333'te 110°'lik yatay FOV
    **75.8°**'ye, 69°'lik 50.3°'ye düşüyor.

    Neden `tan` değil `sin`: bilgisayarlı görüde yaygın yaklaşım
    "efektif odak uzaklığı n ile çarpılır" (Jordt-Sedlazeck & Koch),
    yani `tan(theta_su) = tan(theta_hava)/n`. Bu Snell'in **küçük açı**
    açılımıdır ve dar FOV'da doğrudur: 69°'lik D435 için tan biçimi
    54.5°, Snell 50.3° verir (%8 fark). 110°'lik geniş FOV'da fark
    büyür -- tan biçimi 93.9°, Snell 75.8° (%24 fark) -- ve tan biçimi
    **iyimser** taraftadır. Geniş açılı kamera kullandığımız için
    Snell alındı. Ekibin raylib projesi (`src/CameraProfile.h`) tan
    biçimini kullanıyor; bu fark iki aracı karşılaştırırken
    hatırlanmalı.

    Bu daralma **tarama genişliğini doğrudan ~%40 kısar** (tan(55°) =
    1.43 -> tan(37.9°) = 0.78) ve kamera açısı sorusunun cevabına
    girer.
    """
    ratio = math.sin(float(half_fov_air)) / float(ior)
    return math.asin(min(1.0, ratio))


def swath_width(altitude: float, half_fov: float, tilt: float = 0.0) -> float:
    """Tarama genişliği (m): kameranın dipte gördüğü şeridin yanal eni.

    Aşağı bakan kamera için `2*h*tan(yarım FOV)`. Eğim (`tilt`, rad,
    dikeyden pruvaya doğru pozitif) yanal eni **artırmaz**: koniyi öne
    yatırdığı için ayak izi ileriye uzar, yana doğru `cos(tilt)` ile
    daralır.

    shortcut: koni kesitinin tam elipsi yerine yanal eni `cos(tilt)`
    ile kırpan birinci derece yaklaşım. tilt > 45°'de hata %10'u aşar;
    o bölgede tam izdüşüm gerekir.

    Args:
        altitude: Kameranın dipten yüksekliği (m).
        half_fov: Sudaki yatay yarım görüş açısı (rad).
        tilt: Kameranın dikeyden öne eğimi (rad). 0 = tam aşağı bakıyor.

    Returns:
        Yanal tarama genişliği (m).
    """
    h = float(altitude)
    if h <= 0.0:
        raise ValueError("irtifa pozitif olmalı")
    return 2.0 * h * math.tan(float(half_fov)) * math.cos(float(tilt))


@dataclass(frozen=True)
class WaterSpec:
    """Suyun optik hali.

    Args:
        turbidity_ntu: Bulanıklık (NTU). Liman/koy için 4-8 (Faz 1,
            Eksen 8). Varsayılan 6.0 o aralığın ortası.
        c: Işın sönüm katsayısı (1/m). `None` ise bulanıklıktan
            türetilir (`attenuation_from_turbidity`).
        kd_ratio: `Kd/c` oranı. Kontrast `exp(-(c-Kd)*r)` ile söner;
            yayınık sönüm `Kd` geri gelen ortam ışığıdır ve kontrast
            kaybını **yavaşlatır**.

            TÜRETİLMİŞ, ölçüm değil: Gould Denk. 1'in paydasındaki
            `0.9*c` terimi kontrast sönümünün `c`nin %90'ı olduğunu
            söylüyor, yani `Kd ~ 0.1*c`. Davies-Colley (2008) `Kd <= c`
            sınırını doğruluyor ama oranı vermiyor. Berrak suda oran
            0.3-0.5'e çıkar; bulanık suda saçılma baskın olduğu için
            düşüktür.
    """

    turbidity_ntu: float = 6.0
    c: float | None = None
    kd_ratio: float = 0.1
    source: str = "Faz 1 Eksen 8 (liman 4-8 NTU) + Gould v.d. 2020 Denk. 1-2"

    def __post_init__(self) -> None:
        if self.turbidity_ntu < 0.0:
            raise ValueError("bulanıklık negatif olamaz")
        if not 0.0 <= self.kd_ratio < 1.0:
            raise ValueError("kd_ratio [0, 1) aralığında olmalı")

    @property
    def beam_attenuation(self) -> float:
        """Işın sönüm katsayısı (1/m)."""
        if self.c is not None:
            return float(self.c)
        return attenuation_from_turbidity(self.turbidity_ntu)

    @property
    def contrast_attenuation(self) -> float:
        """Kontrast sönüm katsayısı `c - Kd` (1/m)."""
        return self.beam_attenuation * (1.0 - float(self.kd_ratio))

    @property
    def visibility(self) -> float:
        """Yatay dalgıç görüş mesafesi (m)."""
        return horizontal_visibility(self.beam_attenuation)


@dataclass(frozen=True)
class TargetSpec:
    """Tespit objesi. **Üçü de şartnamede duyurulmadı** (Madde 7.2.1).

    Bu yüzden hiçbiri sabit kodlanmaz; üçü de bu sınıfın alanıdır ve
    varsayılanları **yer tutucudur**.

    Args:
        size: Objenin kritik boyu (m). YER TUTUCU 0.30 m. Duyurulunca
            değişecek ilk sayı budur ve tespit menzili buna **doğrusal**
            bağlıdır: obje iki kat büyükse menzil iki kat.
        contrast: Objenin arka plana göre **doğal** kontrastı,
            `|L_obje - L_arka|/L_arka`. YER TUTUCU 0.6: koyu bir obje
            açık kumda ~0.7-0.9, benzer tonda ~0.1-0.3 verir. Rengi
            duyurulmadığı için orta değer alındı.
        aspect: Objenin dipteki izdüşümünün en/boy oranı; eğik bakışta
            kısalmayı hesaba katar. 1.0 = kare/daire.
    """

    size: float = 0.30
    contrast: float = 0.6
    aspect: float = 1.0
    source: str = "YER TUTUCU -- şekil, boyut ve renk duyurulmadı (Madde 7.2.1)"

    def __post_init__(self) -> None:
        if self.size <= 0.0:
            raise ValueError("obje boyu pozitif olmalı")
        if not 0.0 < self.contrast <= 1.0:
            raise ValueError("kontrast (0, 1] aralığında olmalı")
        if self.aspect <= 0.0:
            raise ValueError("aspect pozitif olmalı")


@dataclass(frozen=True)
class CameraSpec:
    """Kamera ve dedektör.

    Args:
        half_fov_air: Havada yatay yarım görüş açısı (rad). Varsayılan
            55° = ZED 2i'nin 110° yatay FOV'u (ekibin elindeki kamera,
            raylib projesi `CameraProfile.h`).
        width_px: Dedektöre giren karenin yatay piksel sayısı.
            Varsayılan 640: YOLO sınıfı ağların standart girdisi ve
            Jetson ölçümlerinin yapıldığı çözünürlük.
        tilt: Kameranın dikeyden öne eğimi (rad). 0 = tam aşağı.
        altitude: Kameranın dipten **nominal** yüksekliği (m).
            `OpticalDetectionModel` bunu kullanır çünkü görev güdümü
            tespit modeline irtifa geçirmiyor (`uwsim/mission/autonomy.py`
            yalnız yatay mesafe ve kerteriz veriyor).

            shortcut: gerçek irtifa yerine nominal değer. Görev
            profilindeki `search_altitude` ile aynı tutulmalı; farklı
            olursa tespit menzili yanlış ölçeklenir. Güdüm tespit
            modeline irtifa geçirmeye başlayınca bu alan kaldırılmalı.
        n50_cycles: %50 tespit olasılığı için hedefteki çevrim sayısı.
            Varsayılan 8.0 **CNN** içindir: MS-COCO "küçük obje" eşiği
            32x32 piksel, uzaktan algılama taramaları 8-32 piksel
            bandında keskin düşüş bildiriyor; 16 piksel = 8 çevrim o
            düşüşün ortasıdır. İnsan gözlemci için Johnson tespit
            ölçütü **1.0** çevrimdir -- yani otomatik tespit
            zorunluluğu (Madde 7.3.1) tespit menzilini insan gözlemciye
            göre **8 kat** kısaltıyor. TÜRETİLMİŞ: COCO eşiğinden,
            doğrudan ölçüm değil.
        contrast_th: Dedektörün eşik kontrastı. YER TUTUCU 0.05:
            insan dalgıç eşiği 0.02-0.05 (Duntley geleneği); CNN için
            ölçülmedi.
        independent_hz: Saniyede kaç **bağımsız** tespit denemesi
            sayılacağı. YER TUTUCU 2.0. Kamera 30 fps çalışsa bile
            ardışık kareler aynı bakış açısından aynı sahneyi görür ve
            bağımsız deneme değildir; 2 Hz, "araç yarım saniyede kayda
            değer biçimde yer değiştirir" varsayımıdır. Tespit menzili
            bu sayıya **zayıf** (logaritmik) bağlıdır, tespit süresi
            ise doğrudan bağlıdır.
    """

    half_fov_air: float = math.radians(55.0)
    width_px: int = 640
    tilt: float = 0.0
    altitude: float = 1.5
    n50_cycles: float = 8.0
    contrast_th: float = 0.05
    independent_hz: float = 2.0
    source: str = "ZED 2i 110° FOV + COCO 32 px eşiği + YER TUTUCU eşikler"

    def __post_init__(self) -> None:
        if not 0.0 < self.half_fov_air < math.pi / 2.0:
            raise ValueError("yarım FOV (0, pi/2) aralığında olmalı")
        if self.width_px <= 0:
            raise ValueError("piksel sayısı pozitif olmalı")
        if self.altitude <= 0.0:
            raise ValueError("irtifa pozitif olmalı")
        if self.n50_cycles <= 0.0:
            raise ValueError("n50_cycles pozitif olmalı")
        if not 0.0 < self.contrast_th < 1.0:
            raise ValueError("eşik kontrast (0, 1) aralığında olmalı")
        if self.independent_hz <= 0.0:
            raise ValueError("independent_hz pozitif olmalı")

    @property
    def half_fov(self) -> float:
        """Sudaki yatay yarım görüş açısı (rad)."""
        return underwater_half_fov(self.half_fov_air)

    @property
    def ifov(self) -> float:
        """Piksel başına açı (rad), tanjanttan (küçük açı yaklaşımı değil)."""
        return 2.0 * math.tan(self.half_fov) / float(self.width_px)


@dataclass(frozen=True)
class LightSpec:
    """Fener: lümen, hüzme ve kameradan ayrımı.

    Geri saçılmanın temel gerçeği: eş eksenli bir fenerde hem objeden
    dönen ışık hem de sudan geri saçılan perde ışığı **aynı oranda**
    lümenle ölçeklenir. Yani kontrast lümenden **bağımsızdır**; lümen
    yalnız pozlamayı (sinyal/gürültü) düzeltir. Doygunluk noktası tam
    olarak budur: hedefteki aydınlık kameranın gerek duyduğu seviyeye
    çıktığı anda fazla lümenin kontrasta katkısı **sıfırdır**. Bu bir
    fizik çıkarımıdır, bir ölçüm değil -- ama literatür taramasında
    nicel bir "lümen -> menzil" ölçümü **bulunamadı** ve niteliksel
    olarak bütün kaynaklar bunu söylüyor.

    Args:
        lumens: Toplam ışık akısı (lm).
        beam_half_angle: Hüzme yarım açısı (rad). Varsayılan 60° =
            120° hüzme (dalgıç video feneri için yaygın tavsiye).
        separation: Fenerin kamera merkezinden ayrımı (m).
        separation_gain_max: Tam ayrılmış yerleşimin eş eksenliye göre
            kontrast menzili kazancı (kat). TÜRETİLMİŞ: bitişik
            aydınlatma ~1-2 sönüm boyunda, ayrılmış (flood) aydınlatma
            ~3 sönüm boyunda çalışıyor (USPTO 7940444). 3/1.5 = 2.0
            orta değer; üst sınır 3.0.
        separation_half: Kazancın yarısına ulaşıldığı ayrım (m).
            YER TUTUCU 0.25 m: 14 kg'lık bir araçta fiziksel olarak
            mümkün olan ayrım zaten ~0.5 m ile sınırlı, yani eğrinin
            yalnız ilk yarısında çalışıyoruz.
        required_target_lux: Dedektörün çalışması için objede gereken
            aydınlık (lx). YER TUTUCU 50 lx: 1/60 s pozlama, f/2.0 ve
            orta ISO için kaba bir sahne aydınlığı. Ölçülmedi.
    """

    lumens: float = 3000.0
    beam_half_angle: float = math.radians(60.0)
    separation: float = 0.25
    separation_gain_max: float = 2.0
    separation_half: float = 0.25
    required_target_lux: float = 50.0
    source: str = "USPTO 7940444 (1-2 vs ~3 sönüm boyu) + YER TUTUCU pozlama eşiği"

    def __post_init__(self) -> None:
        if self.lumens < 0.0:
            raise ValueError("lümen negatif olamaz")
        if not 0.0 < self.beam_half_angle < math.pi / 2.0:
            raise ValueError("hüzme yarım açısı (0, pi/2) aralığında olmalı")
        if self.separation < 0.0:
            raise ValueError("ayrım negatif olamaz")
        if self.separation_half <= 0.0:
            raise ValueError("separation_half pozitif olmalı")
        if self.separation_gain_max < 1.0:
            raise ValueError("separation_gain_max en az 1.0 olmalı")

    @property
    def solid_angle(self) -> float:
        """Hüzmenin katı açısı (sr): `2*pi*(1 - cos(theta))`."""
        return 2.0 * math.pi * (1.0 - math.cos(self.beam_half_angle))

    @property
    def contrast_range_gain(self) -> float:
        """Ayrımın kontrast menziline kazancı (kat, >= 1).

        Doygun biçim (Michaelis-Menten): sıfır ayrımda 1.0, sonsuz
        ayrımda `separation_gain_max`, `separation_half`ta yarı yol.
        Biçim seçimi bir **modelleme kararıdır**; iki uç nokta
        ölçülmüştür (bitişik ~1-2, ayrılmış ~3 sönüm boyu), aradaki
        eğri değil.
        """
        s = float(self.separation)
        extra = (self.separation_gain_max - 1.0) * s / (s + self.separation_half)
        return 1.0 + extra

    def target_illuminance(self, slant_range: float, c: float) -> float:
        """Objede oluşan aydınlık (lx).

        `E = (L/Omega)*exp(-c*R)/R²`. Ters kare + tek yönlü
        Beer-Lambert sönümü. Geri dönüş yolundaki ikinci `exp(-c*R)`
        burada **yok**: o kameranın gördüğü parlaklığa girer, objenin
        aydınlığına değil.
        """
        r = float(slant_range)
        if r <= 0.0:
            raise ValueError("menzil pozitif olmalı")
        return (self.lumens / self.solid_angle) * math.exp(-float(c) * r) / (r * r)


def required_lumens(slant_range: float, water: WaterSpec, light: LightSpec) -> float:
    """Verilen menzilde `required_target_lux`u sağlayan lümen (lm).

    `LightSpec.target_illuminance`in tersi. Doygunluk argümanı: bu
    değerin **üstündeki** her lümen kontrasta hiçbir şey katmaz, çünkü
    geri saçılma perdesi de aynı oranda parlar. Mekanik/elektriğe
    verilecek tavsiye bu sayıdır, "ne kadar çoksa o kadar iyi" değil.
    """
    r = float(slant_range)
    if r <= 0.0:
        raise ValueError("menzil pozitif olmalı")
    c = water.beam_attenuation
    return float(light.required_target_lux * light.solid_angle * r * r * math.exp(c * r))


def apparent_contrast(
    slant_range: float,
    water: WaterSpec,
    target: TargetSpec,
    light: LightSpec | None = None,
) -> float:
    """Görünür kontrast `C(r)`.

    ÖLÇÜLMÜŞ biçim -- Duntley (1952) kontrast azalma yasası::

        C(r) = C0 * exp(-(c - Kd)*r)

    Yapay aydınlatma geri saçılma perdesi ekler; perde sönümü
    hızlandırır, fenerin kameradan **ayrılması** onu yavaşlatır. Bu
    model ayrımı, efektif sönümü bölen bir kazanç olarak taşır::

        C(r) = C0 * exp(-(c - Kd)*r / k_isik)

    `k_isik = 1` eş eksenli fener (en kötü), `k_isik -> 2-3` iyi
    ayrılmış fener. Bölme biçimi doğrudan ölçülmedi; ölçülen iki uç
    noktadan türetildi (bitişik 1-2 sönüm boyu, ayrılmış ~3).

    `light is None` ise doğal ışık varsayılır ve kazanç 1.0'dır -- ama
    şartname feneri **zorunlu** tutuyor (Madde 7.2.2), yani bu yalnız
    kıyas içindir.
    """
    gain = 1.0 if light is None else light.contrast_range_gain
    decay = water.contrast_attenuation * float(slant_range) / gain
    return float(target.contrast * math.exp(-decay))


def cycles_on_target(
    slant_range: float,
    grazing: float,
    target: TargetSpec,
    camera: CameraSpec,
) -> float:
    """Hedefteki çevrim sayısı `N`. Zincirin 3. ve 4. adımı birlikte::

        açısal boy  theta = size*aspect*sin(grazing) / R
        piksel boyu n_px  = theta / ifov
        çevrim      N     = n_px / 2      (Nyquist: bir çevrim = 2 piksel)

    `sin(grazing)` dipte yatan bir objenin eğik bakışta kısalmasıdır:
    tam tepeden (grazing = pi/2) tam boy görünür, yatay bakışta
    (grazing -> 0) sıfıra iner. Bu, "kamerayı yatıra yatıra menzili
    uzatalım" fikrinin sınırıdır ve kamera açısı sorusunun cevabının
    yarısıdır: eğim tarama alanını öne uzatır ama **aynı anda**
    objenin piksel boyunu `sin(grazing)` ile küçültür.

    Args:
        slant_range: Kameradan objeye eğik mesafe (m).
        grazing: Bakış doğrultusunun dip düzlemiyle yaptığı açı (rad).
        target: Obje.
        camera: Kamera.

    Returns:
        Çevrim sayısı (birimsiz), >= 0.
    """
    r = float(slant_range)
    if r <= 0.0:
        raise ValueError("menzil pozitif olmalı")
    projected = target.size * target.aspect * abs(math.sin(float(grazing)))
    pixels = (projected / r) / camera.ifov
    return max(0.0, 0.5 * pixels)


def transfer_probability(ratio: float) -> float:
    """TTP/Johnson geçiş olasılığı.

    ÖLÇÜLMÜŞ biçim (NVESD hedef geçiş olasılığı işlevi)::

        P(x) = x^E / (1 + x^E),   E = 2.7 + 0.7*x,   x = N/N50

    `x = 1`de tam 0.5, `x = 2`de ~0.97, `x = 0.5`te ~0.11 verir. Keskin
    ama sonsuz keskin olmayan bir eşik: dedektörün çözünürlük sınırının
    etrafındaki belirsizliği taşır. Driggers v.d. (2007) su altı mayın
    verisinde aynı aile kullanılıyor.

    Burada iki yerde çağrılıyor: çevrim oranı `N/N50` ve kontrast oranı
    `C/C_esik`. İkincisi bir **modelleme seçimidir**, ölçüm değil;
    gerekçesi aynı biçimin "eşiğin etrafında yumuşak geçiş" ihtiyacını
    karşılaması.
    """
    x = max(0.0, float(ratio))
    if x == 0.0:
        return 0.0
    exponent = 2.7 + 0.7 * x
    # x büyükken x**E taşar; oranı doğrudan 1'e yaklaştır.
    if exponent * math.log(x) > 700.0:
        return 1.0
    power = x**exponent
    return float(power / (1.0 + power))


@dataclass(frozen=True)
class OpticalDetectionModel:
    """Optik zincirden türeyen tespit olasılığı modeli.

    `uwsim.mission.detection.DetectionModel` ile **aynı arayüzü**
    taşır (`rate`, `probability`, `expected_time`, `half_fov`,
    `confirm_time`), yani `MissionGuidance(detection=...)`e doğrudan
    verilebilir ve `DetectionTracker` değişmeden çalışır. Eski model
    silinmedi: kıyaslanabilirlik için duruyor (karar 403).

    Arayüzün dayattığı sınır: güdüm yalnız **yatay** mesafe ve kerteriz
    geçiriyor. Eğik menzil ve bakış açısı bu yüzden `camera.altitude`
    nominalinden türetiliyor::

        R = hypot(yatay_mesafe, irtifa)
        grazing = atan2(irtifa, yatay_mesafe)

    Args:
        water: Suyun optik hali.
        target: Tespit objesi (şekil/boyut/renk duyurulmadı).
        camera: Kamera ve dedektör.
        light: Fener. `None` ise doğal ışık (yalnız kıyas için;
            şartname feneri zorunlu tutuyor, Madde 7.2.2).
        confirm_time: İlk tespitten sonra hedefin görüş alanında kalması
            gereken süre (s). Eski modelden aynen taşındı (karar 150).
        min_range: Bu eğik menzilin altında tespit yok (odak sınırı).
        false_positive_base: Berrak suda saniyede yanlış pozitif sayısı.
            YER TUTUCU 0.002 (~1 tanesi 8 dakikada). Mutlak değeri
            ölçülmedi.
        false_positive_c_gain: Yanlış pozitif oranının sönüm
            katsayısıyla artış katsayısı (m). YER TUTUCU 0.25:
            bulanıkta dedektör halüsinasyon üretir -- ekibin kendi
            raylib projesinde CNN'in kadraj dışında şerit uydurduğu
            ölçüldü ve klasik-CV geçerlilik kapısı o yüzden eklendi.
    """

    water: WaterSpec = field(default_factory=WaterSpec)
    target: TargetSpec = field(default_factory=TargetSpec)
    camera: CameraSpec = field(default_factory=CameraSpec)
    light: LightSpec | None = field(default_factory=LightSpec)
    confirm_time: float = 1.0
    min_range: float = 0.3
    false_positive_base: float = 0.002
    false_positive_c_gain: float = 0.25

    @property
    def half_fov(self) -> float:
        """Sudaki yarım görüş açısı (rad). `DetectionModel` ile aynı ad."""
        return self.camera.half_fov

    @property
    def visibility(self) -> float:
        """Yatay dalgıç görüş mesafesi (m) -- kıyas için."""
        return self.water.visibility

    def geometry(self, distance: float) -> tuple[float, float]:
        """Yatay mesafeden `(eğik menzil, bakış açısı)`.

        Bakış açısı dip düzlemine göredir (`grazing`): tam tepede
        pi/2, ufka doğru 0. Kameranın eğimi görüş **konisini** döndürür,
        geometriyi değil; o yüzden burada tilt yok -- tilt
        `in_field_of_view` içinde işe karışır.
        """
        h = float(self.camera.altitude)
        d = max(0.0, float(distance))
        slant = math.hypot(d, h)
        grazing = math.atan2(h, d)
        return slant, grazing

    def in_field_of_view(self, distance: float, bearing: float) -> bool:
        """Obje kameranın konisi içinde mi.

        İki kapı: (1) gövdeye göre kerteriz yarım FOV içinde,
        (2) objenin kameradan görülme açısı eğimli koninin açıklığı
        içinde. İkincisi eğimin asıl etkisi: tam aşağı bakan kamera
        yalnız `h*tan(FOV/2)` yarıçapındaki daireyi görür, öne eğilen
        kamera o daireyi ileriye taşır -- yakını kaybeder, uzağı
        kazanır.
        """
        psi = abs(math.remainder(float(bearing), 2.0 * math.pi))
        if psi > self.camera.half_fov:
            return False
        _, grazing = self.geometry(distance)
        # Koninin ekseni dikeyden `tilt` kadar öne yatık; eksenle obje
        # arasındaki açı = |(pi/2 - grazing) - tilt|.
        off_axis = abs((math.pi / 2.0 - grazing) - float(self.camera.tilt))
        return off_axis <= self.camera.half_fov

    def frame_probability(self, distance: float, bearing: float) -> float:
        """Bir **bağımsız** denemede tespit olasılığı.

        `P = P_cozunurluk * P_kontrast`, ikisi de TTP geçiş işlevinden.
        Çarpım biçimi bir varsayımdır: iki sınırın (çok küçük / çok
        soluk) **bağımsız** olduğunu söyler. Gerçekte bağımlıdırlar --
        soluk bir objenin kenarı da bulanıklaşır -- yani bu çarpım
        iyimser değil, **karamsar** taraftadır.
        """
        if not self.in_field_of_view(distance, bearing):
            return 0.0
        slant, grazing = self.geometry(distance)
        if slant < self.min_range:
            return 0.0
        n = cycles_on_target(slant, grazing, self.target, self.camera)
        p_size = transfer_probability(n / self.camera.n50_cycles)
        contrast = apparent_contrast(slant, self.water, self.target, self.light)
        p_contrast = transfer_probability(contrast / self.camera.contrast_th)
        return float(min(0.999, p_size * p_contrast))

    def rate(self, distance: float, bearing: float) -> float:
        """Anlık tespit oranı (1/s). `DetectionModel.rate` ile aynı sözleşme.

        `lambda = independent_hz * (-ln(1 - P_kare))`. Bu dönüşüm,
        bağımsız denemelerin Poisson sürecine çevrilmesidir ve karar
        149'un Δt bağımsızlığını korur: `P(Δt) = 1 - exp(-lambda*Δt)`.

        `P_kare` 0.999'da kırpıldığı için lambda en çok
        `independent_hz * 6.9` olur; yani "anında tespit" yok, en iyi
        halde 2 Hz'de beklenen süre 0.07 s.
        """
        p = self.frame_probability(distance, bearing)
        if p <= 0.0:
            return 0.0
        return float(self.camera.independent_hz * -math.log1p(-p))

    def probability(self, distance: float, bearing: float, dt: float) -> float:
        """Bir `dt` adımında tespit olasılığı; Δt'den bağımsız orandan."""
        lam = self.rate(distance, bearing)
        if lam <= 0.0 or dt <= 0.0:
            return 0.0
        return float(-math.expm1(-lam * float(dt)))

    def expected_time(self, distance: float, bearing: float) -> float:
        """Beklenen tespit süresi (s); tespit imkânsızsa `inf`."""
        lam = self.rate(distance, bearing)
        return math.inf if lam <= 0.0 else 1.0 / lam

    def false_positive_rate(self) -> float:
        """Yanlış pozitif oranı (1/s).

        `fp = fp_base * (1 + gain*c)`. Bulanıklıkla doğrusal artış;
        mutlak değeri YER TUTUCU. Puanlayıcıya henüz **bağlı değil** --
        "yanlış karede işaretleme" puanı hâlâ kestirim hatasından
        okunuyor (`uwsim/mission/scoring.py:_nav_offset`). Bu işlev, o
        kalemin ikinci bir kaybetme yolu olduğunu ölçülebilir kılmak
        için var.
        """
        return float(
            self.false_positive_base
            * (1.0 + self.false_positive_c_gain * self.water.beam_attenuation)
        )

    def detection_range(self, bearing: float = 0.0, p_threshold: float = 0.5) -> float:
        """Tespit olasılığının `p_threshold`a düştüğü yatay mesafe (m).

        İkili arama. Olasılık yatay mesafede monoton azalmıyor olabilir
        (eğimli kamerada yakın mesafe koni dışında kalır), o yüzden
        arama **içeriden dışarıya** yapılır: önce olasılığın eşiği
        aştığı bir mesafe taranır, sonra ikiliye geçilir.

        Bu **tespit menzilidir**, görüş mesafesi değil: `visibility`
        insan dalgıcın eşik kontrastına, bu ise dedektörün hem kontrast
        hem çözünürlük eşiğine dayanır ve tipik olarak çok daha kısadır.
        """
        step = 0.01
        best = None
        d = step
        while d <= 50.0:
            if self.frame_probability(d, bearing) >= p_threshold:
                best = d
            elif best is not None:
                break
            d += step
        if best is None:
            return 0.0
        lo, hi = best, best + step
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if self.frame_probability(mid, bearing) >= p_threshold:
                lo = mid
            else:
                hi = mid
        return float(lo)

    def swath(self) -> float:
        """Yanal tarama genişliği (m), nominal irtifada."""
        return swath_width(self.camera.altitude, self.camera.half_fov, self.camera.tilt)

    def report(self) -> dict[str, object]:
        """Rapora basılacak döküm. `source` etiketi zorunlu."""
        return {
            "source": SOURCE_TAG,
            "turbidity_ntu": self.water.turbidity_ntu,
            "c_1_per_m": self.water.beam_attenuation,
            "visibility_m": self.water.visibility,
            "half_fov_deg": math.degrees(self.camera.half_fov),
            "tilt_deg": math.degrees(self.camera.tilt),
            "altitude_m": self.camera.altitude,
            "swath_m": self.swath(),
            "detection_range_m": self.detection_range(),
            "false_positive_per_s": self.false_positive_rate(),
            "target_size_m": self.target.size,
            "target_contrast": self.target.contrast,
            "placeholders": (
                "target.size, target.contrast, camera.contrast_th, "
                "camera.independent_hz, light.required_target_lux, "
                "false_positive_base"
            ),
        }
