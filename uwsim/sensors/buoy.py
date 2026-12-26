"""Yüzey şamandırasından yatay konum -- DVL'siz mimarinin omurgası.

**Neden bu sensör var.** DVL alınmayacak (`dvl-satin-alinmayacak`) ve
ölçüldü ki ölü hesap tek başına 600 saniyede 4 m'lik varış yarıçapını
tutturamıyor. Sürüklenme bir **hız** sorunu değil, bir **mutlak konum**
sorunudur: hız hatası ne kadar küçük olursa olsun yol uzunluğuyla
birikir, mutlak bir konum ölçümü ise birikmez. Şartname Madde 7.3.1
GPS alıcısının **su yüzeyinde duran bir şamandıranın üzerinde** olmasına
açıkça izin veriyor ve Madde 7.2.2 kabloyu zaten zorunlu kılıyor --
yani sürüklenmeyi sıfırlayan bir ölçüm hattı bedavaya veriliyor.

**Ölçüm zinciri.**

    şamandıranın GPS konumu  (yüzeyde, gökyüzü görüşü var)
      − aracın şamandıraya göre yatay ofseti
      = aracın yatay konumu

Ofset üç ölçümden çıkar (US8437979B2'nin "smart tether" zinciri):
kablonun **boyu** `L`, aracın **derinliği** `h` (Bar30, zaten var) ve
kablonun araçtan **çıkış açısı** `α` (dikeyden). Düz, gergin bir
bölümde yatay uzaklık `r = h·tan(α)` ve yön, açı sensörünün ikinci
ekseninden (ya da ölçülmüyorsa aracın kendi rotasından) gelir.

**Hata bütçesi -- ve mimarinin kırılma noktası.** Üç kalem:

1. **Şamandıranın GPS hatası.** Eldeki Holybro H-RTK F9P: RTK
   sabitlenmişse ~0,02 m, tek başına 1,5-2,5 m CEP. Zamanla büyümez.
2. **Yarıçap hatası `Δr`.** Patent, açı + derinlik + boy üçlüsü için
   **0,5-1,5 m, ya da kablo boyunun %2-5'i** bildiriyor. İki
   bileşeni ayrı tutuluyor: açı sensörünün **kendi** hatası
   (`angle_sigma`, derinlikle çarpılır) ve düz-bölüm varsayımının
   artığı (`offset_fraction`, sarkma ve ölçülmeyen gevşeklik).
3. **Azimut hatası `Δψ`.** Yatay hataya `r·Δψ` olarak girer ve
   **araştırmanın "en zayıf halka" dediği, hiçbir kaynakta sayısı
   olmayan kalem budur.** Açı ölçülmezse azimut aracın kendi rotası
   varsayımına kalır; rüzgâr ve akıntı şamandıranın izini çarpıttığı
   ölçüde hata kalır ve o çarpıtma ölçülmemiştir. Bu yüzden
   `azimuth_sigma` bir parametredir ve geniş bir aralıkta süpürülmek
   üzere konmuştur, bir "doğru değer"i yoktur.

Azimut hatası **beyaz değildir**: URI tezi (2019) ofseti "rüzgâr,
akıntı ve derinliğin belirlediği, görece tutarlı bir kablo ofseti"
diye tarif ediyor. Beyaz modellemek kestirimciye "yeterince uzun
ortalarsan düzelir" demek olurdu ve bu yanlıştır -- bu yüzden
birinci mertebe Gauss-Markov (`azimuth_tau`), `gnss.py`'deki ilintili
hatayla aynı kalıpta.

**Kısa dikey bölüm, kıyıya giden gevşek bölümden ayrıdır.** Ofset
hatası **toplam** kablo boyuyla değil, şamandıra ile araç arasındaki
bu kısa bölümle orantılıdır. Tasarım 10-15 m; şartnamenin zorunlu
kıldığı ≥50 m'nin geri kalanı yüzeyde, kıyıya doğru gevşek durur ve
geometriye girmez. Bu ayrım ölçek sınırını belirliyor: %5'te 2 m
bütçe `L = 40 m`'de doluyor (yani 50 m'lik tek parça kablo baştan
sınırın dışında), %2'de 100 m'ye kadar gidiyor
(`docs/ARASTIRMA_FAZ1.md` §8.7).

**Şamandıranın gerçek ofseti kablo statiğinden gelir, uydurulmaz.**
`buoy_offset()` repoda zaten olan `solve_static` zincir çözücüsünü
kullanır: yüzeyde serbest yüzen bir şamandıra için kablonun o uca
uyguladığı yatay kuvvet, şamandıraya etkiyen akıntı ve rüzgâr
sürüklemesini dengelemek zorundadır. Yeni bir kablo çözücüsü
yazılmadı; eklenen tek şey `CableShape.tension_base` oldu (yüzey
ucundaki sınır koşulu).

Yayınlanan ölçümler:

* `<ad>` -- yatay konum (NED x-y), `gnss` kanalıyla **aynı biçimde**,
  böylece `EskfEstimator.update_gnss` yolu değişmeden kullanılır.
* `<ad>.fix` -- 0/1; geometri çözülebildi mi.
* `<ad>.offset` -- ölçülen yatay ofsetin büyüklüğü (m), teşhis için.

Kaynaklar: US8437979B2 (%2-5 / 0,5-1,5 m); US5379034 (GPS 1 m'nin
altındayken 10 m'lik kablo hatayı bir mertebe büyütür); URI tezi 2019;
Viel ve ark. 2023 (kabloya IMU ile açı ölçümü; sayıları okunamadı);
Khanmeh ve ark. *Sci Data* 2025;13:35 (kablo rijitlikleri).
Ayrıntı ve sayıların yeri: `docs/ARASTIRMA_FAZ1.md` §4.2, §8.5, §8.7.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from uwsim.core.bus import Measurement
from uwsim.environment.cable import CableParams, solve_static
from uwsim.environment.current import current_at


def buoy_drag_force(
    current_xy,
    *,
    cd: float = 1.0,
    area: float = 0.0314,
    rho: float = 1025.0,
    wind_force: float = 0.0,
) -> np.ndarray:
    """Şamandırayı araçtan geriye süren yatay kuvvet (N).

    `F = ½ρ C_d A v²` artı rüzgâr payı. Varsayılanlar
    `docs/ARASTIRMA_FAZ1.md` §8.6'nın tablosundan: Ø0,2 m küre için
    C_d = 1,0 ve A = 0,0314 m² (DFO yüzey toroid bağlama modeli; aynı
    rapor "bu tür şamandıralar için sürükleme katsayıları pek
    doğrulukla bilinmiyor" diyor), 0,5 m/s'de 4,0 N. Torpido biçimli
    bir şamandıra aynı çapta **on kat** az sürükleme veriyor
    (C_d < 0,1, balina köpekbalığı etiketi çalışması) -- biçim ikinci
    kaldıraçtır ve bu yüzden `cd` bir parametredir.

    `wind_force`: 10 m/s rüzgârda, suyun üstünde kalan ~0,01 m² için
    0,6 N. Yönü akıntıyla aynı varsayılıyor; ayrı yön vermek gerekirse
    çağıran bileşke vektörü kendi kurar.
    """
    v = np.asarray(current_xy, dtype=float).reshape(2)
    speed = float(np.linalg.norm(v))
    if speed <= 0.0:
        return np.zeros(2)
    magnitude = 0.5 * float(rho) * float(cd) * float(area) * speed * speed + float(wind_force)
    return magnitude * (v / speed)


def buoy_offset(
    params: CableParams,
    depth: float,
    current=(0.0, 0.0, 0.0),
    *,
    drive_force: float = 0.0,
    n_elements: int = 16,
    tol: float = 1e-3,
) -> float:
    """Şamandıranın araçtan yatay ofseti (m), kablo statiğinden.

    Sınır koşulu: yüzeyde **serbest** yüzen bir şamandıra için
    kablonun o uca uyguladığı yatay kuvvet, şamandırayı süren kuvveti
    (`drive_force`, bkz. `buoy_drag_force`) dengelemek zorundadır.
    Ofset arttıkça kablo dikeyden sapar ve yatay çekiş büyür, yani
    artık **gergin dalda** ofsette monotondur: ikiye bölme orada
    güvenlidir. Gevşek dalda monoton değildir, çünkü orada çözüm yok;
    ayrıntı `pull`un kendi açıklamasında.

    Üst sınır geometriktir: `r_max = √(L² − h²)`. O noktada kablo tam
    gergindir ve daha fazla yatay kuvvet ofseti değil **gerilimi**
    artırır. Sürükleme o sınırı dolduracak kadar büyükse ofset
    `r_max`tır -- ve asıl tehlikeli hâl budur: 15 m'lik bir bölümde
    5 m derinlikte `r_max = 14,1 m`, yani azimut hatası 10°'yken bile
    yatay hata 2,5 m.

    Returns:
        Yatay ofset (m). Kablo derinliğe yetmiyorsa `nan`.
    """
    h = float(depth)
    length = float(params.length)
    if not np.isfinite(h) or h >= length:
        return float("nan")
    r_max = math.sqrt(max(length * length - h * h, 0.0))
    if drive_force <= 0.0 or r_max <= 0.0:
        return 0.0

    current = np.asarray(current, dtype=float).reshape(3)

    def pull(r: float) -> float:
        """Kablonun şamandıraya uyguladığı **geri** çekişin büyüklüğü (N).

        Yakınsamayan çözüm `0` sayılır. Bu bir susturma değil, modelin
        kendi sınırı: ofset küçükken kablonun büyük bölümü gevşek kalır
        (12 m kablo, 5 m derinlik, r = 1 m -> ~6 m fazlalık) ve gevşek
        bir kablonun gergin zincir çözümü **yoktur**. Newton orada
        yakınsamıyor (artık 7-11 m, 200 yineleme) ve döndürdüğü gerilim
        gürültüdür: r = 0,10 m'de 1,26 N, iki komşusunda ~0 N. Fiziksel
        doğrusu sıfırdır -- gevşek kablo yatay kısıtlama uygulamaz -- ve
        sıfır döndürmek ikiye bölmeyi çözücünün geçerli olduğu gergin
        tarafa iter.

        Sonuç olarak **sürükleme çok küçükken ofset olduğundan büyük
        kestiriliyor**: kök gevşek bölgeye düşerse ikiye bölme gergin
        dalın kenarında durur (bu geometride ~2 m). Hata bütçesi
        açısından bu ihtiyatlı yöndedir ve görev rejiminde hiç
        karşılaşılmaz (seyirde sürükleme ≥ 4 N).

        shortcut: gevşek kablo rejimi modellenmiyor; şamandıra uzun
        süre duran bir araçta kullanılacaksa gevşek-zincir (ya da
        sonlu eleman) çözümü gerekir.
        """
        shape = solve_static(
            params,
            np.array([r, 0.0, 0.0]),
            np.array([0.0, 0.0, h]),
            current=current,
            n_elements=n_elements,
        )
        if not shape.converged:
            return 0.0
        # `tension_base` şamandıradan araca doğru bakar; şamandırayı
        # geri çeken yatay bileşen onun -x yönündeki kısmıdır.
        return -float(shape.tension_base[0])

    # Gergin uçta çekiş sonsuza gider; `r_max`a tam oturmak çözücüyü
    # tekil yapar, o yüzden küçük bir pay bırakılır.
    high = r_max * (1.0 - 1e-4)
    if pull(high) <= drive_force:
        return float(high)
    low = 0.0
    for _ in range(60):
        mid = 0.5 * (low + high)
        if mid <= 0.0:
            break
        if pull(mid) < drive_force:
            low = mid
        else:
            high = mid
        if high - low < tol:
            break
    return float(0.5 * (low + high))


@dataclass
class BuoyPosition:
    """Kabloyla bağlı yüzey şamandırasından türetilen yatay konum.

    Attributes:
        segment_length: Şamandıra ile araç arasındaki **kısa** bölümün
            boyu (m). Kıyıya giden gevşek bölüm buna dahil **değildir**:
            hata bu bölümle orantılıdır, toplam kabloyla değil.
        angle_sigma: Kablo açı sensörünün kendi hatası (rad). Yatay
            hataya `h·sec²(α)·σ_α` olarak girer, yani derinlikle büyür.
            Viel ve ark. 2023 kabloya IMU koyuyor; BNO055 için tek
            bulgu bir forum anekdotu ("kısa dalışta bir iki derece"),
            ölçülmüş değer yok.
        offset_fraction: Düz-bölüm varsayımının artığı, bölüm boyunun
            oranı olarak. Patent 0,02-0,05 veriyor; 1,0 "azimut ve
            geometri hiç bilinmiyor" senaryosudur.
        azimuth_sigma: Hesaplanan kerterizin hatası (rad), **kararlı
            hâl σ'sı**. Mimarinin en zayıf halkası; süpürülmek üzere
            parametre yapıldı.
        azimuth_tau: O hatanın ilinti zaman sabiti (s). Uzun tutmanın
            gerekçesi URI tezinin "görece tutarlı ofset"idir.
        gps_sigma_white, gps_sigma_corr, gps_tau: Şamandıradaki
            alıcının yatay hatası (m, m, s). RTK sabitse ~0,02 m;
            tek başına 1,5-2,5 m CEP.
        cable: Gerçek ofseti çözmek için kablo özellikleri. None ise
            `segment_length` ile bir `CableParams` kurulur.
        buoy_cd, buoy_area, wind_force: Şamandıra sürükleme modeli
            (bkz. `buoy_drag_force`).
        fixed_offset: Verilirse kablo statiği **koşulmaz** ve gerçek
            ofset bu sayı olur (m). Taramaları hızlandırmak için;
            fiziği atladığı için varsayılan None.
        resolve_every: Kablo çözümünün yenilenme eşiği (m derinlik
            değişimi). Newton çözücüsü örnek başına koşturulacak kadar
            ucuz değil.
    """

    name: str = "buoy"
    rate_hz: float = 1.0
    segment_length: float = 12.0
    angle_sigma: float = 0.0
    offset_fraction: float = 0.02
    azimuth_sigma: float = 0.0
    azimuth_tau: float = 300.0
    gps_sigma_white: float = 0.0
    gps_sigma_corr: float = 0.0
    gps_tau: float = 120.0
    cable: CableParams | None = None
    buoy_cd: float = 1.0
    buoy_area: float = 0.0314
    wind_force: float = 0.0
    fixed_offset: float | None = None
    resolve_every: float = 0.25
    latency: float = 0.0
    jitter: float = 0.0

    def __post_init__(self) -> None:
        # `position` (kol kolu) **yok**: ölçülen büyüklük şamandıranın
        # konumu, aracın bir noktasının hızı değil. Kablo çıkış noktası
        # gövde üzerinde ötelenmiş olsa bile etkisi santimetre
        # mertebesinde ve ofsetin metrelerinin yanında kaybolur.
        if self.rate_hz <= 0.0:
            raise ValueError("rate_hz pozitif olmalı")
        if self.segment_length <= 0.0:
            raise ValueError("segment_length pozitif olmalı")
        if self.azimuth_tau <= 0.0 or self.gps_tau <= 0.0:
            raise ValueError("ilinti zaman sabitleri pozitif olmalı")
        if self.offset_fraction < 0.0:
            raise ValueError("offset_fraction negatif olamaz")
        if self.cable is None:
            self.cable = CableParams(length=float(self.segment_length))
        elif abs(self.cable.length - self.segment_length) > 1e-9:
            raise ValueError(
                f"cable.length ({self.cable.length} m) ile segment_length "
                f"({self.segment_length} m) ayrışmış: ofset hangi boya "
                f"orantılı olduğunu bilemez"
            )
        self.reset()

    def reset(self) -> None:
        self._gps_error = np.zeros(2)
        self._azimuth_error = 0.0
        self._last_t: float | None = None
        self._cached_depth: float | None = None
        self._cached_drive: float = 0.0
        self._cached_offset: float = 0.0

    @property
    def dt(self) -> float:
        return 1.0 / float(self.rate_hz)

    def drive_force(self, truth, env, t: float = 0.0) -> np.ndarray:
        """Şamandırayı araçtan geriye süren yatay kuvvet (N, NED x-y).

        **Baskın terim akıntı değil, aracın kendi hızıdır.** Şamandıra
        aracı takip eder, yani su ona araç hızının tersi yönde akar:
        bağıl akış `v_akıntı − v_araç`. 0,5 m/s'lik seyirde durgun suda
        bile 4 N'luk bir sürükleme vardır ve şamandıra **kıç tarafa**
        yatar. İlk yazımda yalnız akıntı kullanılmıştı ve durgun suda
        ofseti sıfır gösteriyordu -- geometrinin tamamını kaçıran bir
        hata.

        Yön de buradan gelir: şamandıra kuvvetin uygulandığı yönde
        yatar, yani bağıl akış yönünde. Akıntı yoksa bu tam olarak
        "araç nereye gidiyorsa oranın tersi"dir ve Aday B'nin (açı
        ölçülmüyor, azimut rotadan okunuyor) dayandığı varsayım budur.
        """
        depth = float(truth.p_n[2])
        current = np.asarray(current_at(env, t, depth), dtype=float).reshape(3)
        v_n = np.asarray(truth.rotation, dtype=float) @ np.asarray(truth.v_b, dtype=float)
        v_rel = current[0:2] - v_n[0:2]
        return buoy_drag_force(
            v_rel,
            cd=self.buoy_cd,
            area=self.buoy_area,
            rho=float(getattr(env, "rho", 1025.0)),
            wind_force=self.wind_force,
        )

    def true_offset(self, truth, env, t: float = 0.0, drive: float | None = None) -> float:
        """Şamandıranın gerçek yatay ofseti (m), kablo statiğinden.

        Derinlik `resolve_every`den az değiştiyse önceki çözüm
        kullanılır: Newton çözücüsü örnek başına koşturulacak kadar
        ucuz değil ve derinlik yavaş değişir. Sürükleme kuvveti de aynı
        önbelleğe dahildir (hız de yavaş değişir); seyir hızı belirgin
        değiştiğinde çözüm yenilenir.
        """
        if self.fixed_offset is not None:
            return float(self.fixed_offset)
        depth = float(truth.p_n[2])
        if drive is None:
            drive = float(np.linalg.norm(self.drive_force(truth, env, t)))
        if (
            self._cached_depth is not None
            and abs(depth - self._cached_depth) < self.resolve_every
            and abs(drive - self._cached_drive) < 0.25
        ):
            return self._cached_offset
        current = np.asarray(current_at(env, t, depth), dtype=float).reshape(3)
        offset = buoy_offset(self.cable, depth, current, drive_force=float(drive))
        self._cached_depth = depth
        self._cached_drive = float(drive)
        self._cached_offset = 0.0 if not np.isfinite(offset) else float(offset)
        return self._cached_offset

    def _advance_errors(self, t: float, rng) -> None:
        """İlintili GPS ve azimut hatalarını bir adım ilerletir.

        Kararlı hâl σ'sı korunur: `e ← a·e + √(1−a²)·σ·w`. `σ·√Δt`
        yazmak rastgele yürüyüş olurdu ve sınırsız büyürdü.
        """
        dt = self.dt if self._last_t is None else max(float(t) - self._last_t, 0.0)
        self._last_t = float(t)
        if self.gps_sigma_corr > 0.0 and dt > 0.0:
            a = math.exp(-dt / float(self.gps_tau))
            self._gps_error = a * self._gps_error + self.gps_sigma_corr * math.sqrt(
                max(1.0 - a * a, 0.0)
            ) * rng.normal(0.0, 1.0, 2)
        if self.azimuth_sigma > 0.0:
            if dt <= 0.0:
                if self._azimuth_error == 0.0:
                    self._azimuth_error = float(rng.normal(0.0, self.azimuth_sigma))
            else:
                a = math.exp(-dt / float(self.azimuth_tau))
                self._azimuth_error = a * self._azimuth_error + self.azimuth_sigma * math.sqrt(
                    max(1.0 - a * a, 0.0)
                ) * float(rng.normal(0.0, 1.0))

    def sample(self, t: float, truth, vehicle, env, rng) -> list[Measurement]:
        self._advance_errors(t, rng)
        depth = float(truth.p_n[2])
        drive = self.drive_force(truth, env, t)
        r_true = self.true_offset(truth, env, t, drive=float(np.linalg.norm(drive)))

        if not np.isfinite(r_true) or depth >= self.segment_length:
            # Kablo derinliğe yetmiyor: geometri çözülemez. Yaklaşık bir
            # konum döndürmek, olmayan bir ölçümü filtreye vermek olurdu.
            return [
                Measurement(self.name, t, np.zeros(2), valid=False, sigma=np.zeros(2)),
                Measurement(f"{self.name}.fix", t, [0.0], sigma=[0.0]),
                Measurement(f"{self.name}.offset", t, [0.0], sigma=[0.0]),
            ]

        # Şamandıranın gerçek kerterizi: sürükleme kuvveti yönünde,
        # yani bağıl akış yönünde (araç ilerliyorsa kıç tarafa).
        force = float(np.linalg.norm(drive))
        psi_true = math.atan2(drive[1], drive[0]) if force > 0.0 else 0.0
        p_buoy = np.asarray(truth.p_n, dtype=float)[0:2] + r_true * np.array(
            [math.cos(psi_true), math.sin(psi_true)]
        )

        # --- aracın gördükleri -------------------------------------------
        # 1) Şamandıranın GPS konumu.
        p_buoy_meas = p_buoy + self._gps_error
        if self.gps_sigma_white > 0.0:
            p_buoy_meas = p_buoy_meas + rng.normal(0.0, self.gps_sigma_white, 2)

        # 2) Yarıçap: açı sensöründen, `r = h·tan(α)`. Açı hatası
        #    derinlikle çarpılarak yarıçap hatasına geçer -- bu yüzden
        #    derin seyir açı sensörünün hatasını büyütür.
        alpha_true = math.atan2(r_true, max(depth, 1e-6))
        alpha = alpha_true + (
            float(rng.normal(0.0, self.angle_sigma)) if self.angle_sigma > 0.0 else 0.0
        )
        # Açıyı dikeye/yataya dayamamak için kapı: 89°'nin ötesinde
        # tanjant patlar ve ölçüm anlamsızlaşır.
        alpha = float(np.clip(alpha, -1.5533, 1.5533))
        r_meas = max(depth, 1e-6) * math.tan(alpha)
        # Düz-bölüm varsayımının artığı (sarkma, ölçülmeyen gevşeklik):
        # patentin %2-5'i, bölüm boyuna oranlı.
        if self.offset_fraction > 0.0:
            r_meas += self.offset_fraction * self.segment_length * float(rng.normal(0.0, 1.0))
        r_meas = float(np.clip(r_meas, 0.0, self.segment_length))

        # 3) Kerteriz: ilintili azimut hatasıyla.
        psi = psi_true + self._azimuth_error
        p_est = p_buoy_meas - r_meas * np.array([math.cos(psi), math.sin(psi)])

        # Beyan edilen σ: üç kalemin kareler toplamı. Azimut payı
        # `r·σ_ψ`dir, yani ofset büyüdükçe beyan da büyür -- filtre
        # şamandıranın uzaklaştığını görmek zorunda.
        sigma_gps = math.hypot(self.gps_sigma_white, self.gps_sigma_corr)
        sigma_radial = math.hypot(
            max(depth, 1e-6) * self.angle_sigma / max(math.cos(alpha) ** 2, 1e-6),
            self.offset_fraction * self.segment_length,
        )
        sigma = math.sqrt(sigma_gps**2 + sigma_radial**2 + (r_meas * self.azimuth_sigma) ** 2)
        sigma = max(sigma, 1e-6)

        return [
            Measurement(self.name, t, p_est, valid=True, sigma=np.full(2, sigma)),
            Measurement(f"{self.name}.fix", t, [1.0], sigma=[0.0]),
            Measurement(f"{self.name}.offset", t, [r_meas], sigma=[0.0]),
        ]
