"""Kamera açısı, fener lümeni ve fener yerleşimi takaslarını ölçer.

Mekanik ve elektrik ekibinin üç sorusunu **sayıyla** cevaplar.
Çıktısı `docs/VALIDATION_FAZ2_EK.md` §1-§3'e girer.

Çalıştırma::

    python -m tools.optics_trade

Hiçbir şey yazmaz, yalnız basar. Her sayı `uwsim.perception.optics`ten
gelir ve o modülün yer tutucularına bağlıdır; duyarlılık §4'te.
"""

from __future__ import annotations

import math

from uwsim.perception.optics import (
    CameraSpec,
    LightSpec,
    OpticalDetectionModel,
    TargetSpec,
    WaterSpec,
    required_lumens,
)

#: Faz 1 Eksen 8: liman/koy suyu 4-8 NTU, görüş 0,5-2 m.
NTU_CASES = (1.0, 4.0, 6.0, 8.0)
#: Kare 4 m x 4 m (Madde 7.2.1): yarım köşegen 2.83 m, yarım kenar 2 m.
HALF_EDGE = 2.0


def _model(**over) -> OpticalDetectionModel:
    water = WaterSpec(turbidity_ntu=over.pop("ntu", 6.0))
    camera = CameraSpec(
        tilt=over.pop("tilt", 0.0),
        altitude=over.pop("altitude", 1.5),
        n50_cycles=over.pop("n50", 8.0),
        contrast_th=over.pop("contrast_th", 0.05),
    )
    light = (
        None
        if over.pop("no_light", False)
        else LightSpec(
            separation=over.pop("separation", 0.25),
            lumens=over.pop("lumens", 3000.0),
        )
    )
    target = TargetSpec(size=over.pop("size", 0.30), contrast=over.pop("contrast", 0.6))
    if over:
        raise TypeError(f"bilinmeyen anahtar: {sorted(over)}")
    return OpticalDetectionModel(water=water, target=target, camera=camera, light=light)


def section_altitude() -> None:
    """§0 -- irtifa taraması. Her şeyden önce gelen sonuç."""
    print("\n## 0. Irtifa -- tespit hic mumkun mu")
    print("irtifa(m) | " + " | ".join(f"{n:g} NTU" for n in NTU_CASES))
    for altitude in (0.3, 0.5, 0.8, 1.0, 1.5, 2.0, 4.0):
        cells = []
        for ntu in NTU_CASES:
            m = _model(ntu=ntu, altitude=altitude)
            cells.append(f"{m.detection_range():.2f}")
        print(f"{altitude:9.1f} | " + " | ".join(f"{c:>6s}" for c in cells))
    print("(hucre = P>=0.5 tespit menzili, yatay m; 0.00 = hic tespit yok)")


def detection_window(m: OpticalDetectionModel, step: float = 0.005) -> tuple[float, float]:
    """Pruvadaki tespit penceresi `(en yakin, en uzak)` yatay mesafe (m).

    Egimli kamerada pencere **bir aralik**: yakin mesafe koninin
    disinda kalir (asagi degil one bakiyor), uzak mesafe kontrast
    sinirina carpar. Tek bir "menzil" sayisi bu araligin ust ucudur ve
    egimin asil etkisini (alt ucun yukselmesi) gizler.
    """
    hits = [
        d
        for d in (step * i for i in range(1, int(20.0 / step)))
        if m.frame_probability(d, 0.0) >= 0.5
    ]
    if not hits:
        return 0.0, 0.0
    return min(hits), max(hits)


def lateral_capture(m: OpticalDetectionModel, step: float = 0.01) -> float:
    """En buyuk yanal kacirma mesafesi (m): seridin yanindan gecerken
    obje hala tespit edilebiliyor mu.

    Araç y ekseninde `offset` kadar yanindan geciyorsa, en yakin
    yaklasma aninda obje tam yanda kalir; ama o anda kerteriz 90°'dir
    ve FOV disindadir. Gercek tespit, obje **pruvada 45°'ye kadar**
    acili iken olur. Bu yuzden tarama: her `offset` icin yol boyunca
    en yuksek olasiligi bul.
    """
    best = 0.0
    offset = 0.0
    while offset <= 5.0:
        peak = 0.0
        x = -5.0
        while x <= 0.0:
            d = math.hypot(x, offset)
            bearing = math.atan2(offset, -x) if x < 0.0 else math.pi / 2.0
            peak = max(peak, m.frame_probability(d, bearing))
            x += step
        if peak >= 0.5:
            best = offset
        elif best > 0.0 or offset > 0.5:
            break
        offset += step
    return best


def section_tilt() -> None:
    """§1 -- kamera acisi."""
    print("\n## 1. Kamera acisi (egim)")
    for altitude in (0.4, 0.5):
        print(f"\nirtifa {altitude:g} m, 6 NTU:")
        print(
            "egim(deg) | yanal tarama(m) | tespit penceresi(m) | pencere boyu(m)"
            " | yanal yakalama(+/-m)"
        )
        for deg in (0, 10, 20, 30, 40, 50, 60):
            m = _model(tilt=math.radians(deg), altitude=altitude)
            near, far = detection_window(m)
            print(
                f"{deg:9d} | {m.swath():15.2f} | {near:7.2f}-{far:<9.2f}"
                f" | {max(0.0, far - near):15.2f} | {lateral_capture(m):20.2f}"
            )


def section_lumens() -> None:
    """§2 -- fener lumeni ve doygunluk."""
    print("\n## 2. Fener lumeni -- gereken ve doygunluk")
    print("menzil(m) | " + " | ".join(f"{n:g} NTU (lm)" for n in NTU_CASES))
    for r in (0.3, 0.5, 0.8, 1.0, 1.5, 2.0):
        cells = []
        for ntu in NTU_CASES:
            water = WaterSpec(turbidity_ntu=ntu)
            cells.append(f"{required_lumens(r, water, LightSpec()):.0f}")
        print(f"{r:9.1f} | " + " | ".join(f"{c:>12s}" for c in cells))
    print("\nDoygunluk kontrolu: lumen tespit menzilini degistirir mi?")
    print("lumen | tespit menzili(m) @6 NTU, irtifa 0.5 m")
    for lm in (500, 1500, 3000, 6000, 12000):
        m = _model(ntu=6.0, altitude=0.5, lumens=float(lm))
        print(f"{lm:5d} | {m.detection_range():.3f}")
    print("(degismiyorsa: kontrast lumenden bagimsiz -- geri sacilma da ayni")
    print(" oranda parliyor. Lumen yalniz pozlamayi duzeltir.)")


def section_separation() -> None:
    """§3 -- fener yerlesimi."""
    print("\n## 3. Fener yerlesimi -- kameradan ayrim")
    print("ayrim(m) | kontrast kazanci(kat) | tespit menzili(m) @6 NTU irtifa 0.5")
    for sep in (0.0, 0.05, 0.10, 0.15, 0.25, 0.40, 0.60):
        m = _model(ntu=6.0, altitude=0.5, separation=sep)
        gain = m.light.contrast_range_gain if m.light else 1.0
        print(f"{sep:8.2f} | {gain:20.3f} | {m.detection_range():.3f}")
    print("\n0.3 m menzilde gorunur kontrast, ayrima gore:")
    for sep in (0.0, 0.25, 0.50):
        m = _model(ntu=6.0, altitude=0.3, separation=sep)
        from uwsim.perception.optics import apparent_contrast

        c03 = apparent_contrast(0.3, m.water, m.target, m.light)
        c05 = apparent_contrast(0.5, m.water, m.target, m.light)
        print(f"  ayrim {sep:.2f} m: C(0.3 m) = {c03:.4f}, C(0.5 m) = {c05:.4f}")


def section_sensitivity() -> None:
    """§4 -- hangi girdi olculmeden cevap kac kat yanilabilir."""
    print("\n## 4. Duyarlilik -- yer tutucular nereyi oynatiyor")
    # Taban = onerilen yerlesim (0.4 m, 20 derece). 0.5 m'de FOV ile
    # kontrast siniri cakistigi icin duyarlilik gorunmez hale geliyordu.
    tilt = math.radians(20.0)
    base = _model(ntu=6.0, altitude=0.4, tilt=tilt)
    ref = base.detection_range()
    print(f"taban: 6 NTU, irtifa 0.4 m, egim 20 derece, menzil {ref:.3f} m")
    cases = (
        ("obje boyu 0.15 m (yari)", {"size": 0.15}),
        ("obje boyu 0.60 m (iki kat)", {"size": 0.60}),
        ("obje kontrasti 0.2 (soluk)", {"contrast": 0.2}),
        ("obje kontrasti 0.9 (siyah)", {"contrast": 0.9}),
        ("esik kontrast 0.01 (insan goz)", {"contrast_th": 0.01}),
        ("esik kontrast 0.10 (kotu dedektor)", {"contrast_th": 0.10}),
        ("n50 = 1.0 (insan gozlemci)", {"n50": 1.0}),
        ("n50 = 16 (32 px gereken CNN)", {"n50": 16.0}),
        ("obje boyu 0.05 m (cozunurluk baglar)", {"size": 0.05}),
        ("obje 0.05 m + n50 = 16", {"size": 0.05, "n50": 16.0}),
        ("fenersiz (dogal isik)", {"no_light": True}),
    )
    for label, over in cases:
        m = _model(ntu=6.0, altitude=0.4, tilt=tilt, **over)
        r = m.detection_range()
        ratio = "sonsuz" if ref == 0.0 else f"{r / ref:.2f}x"
        print(f"  {label:38s} -> {r:.3f} m  ({ratio})")


def section_lane() -> None:
    """§5 -- arama deseninin serit araligi optikten ne cikiyor."""
    print("\n## 5. Serit araligi -- optikten cikan")
    print("irtifa(m) | yanal tarama(m) | yanal yakalama(+/-m) | gereken serit")
    for altitude in (0.3, 0.4, 0.5, 0.8, 1.0):
        m = _model(ntu=6.0, altitude=altitude)
        # Etkin serit genisligi tarama genisligi DEGIL: koninin icinde
        # olmak yetmiyor, kontrast da yetmeli. Olculen yanal yakalama
        # bu yuzden tek dogru olcu.
        capture = lateral_capture(m)
        effective = 2.0 * capture
        lanes = "tespit yok" if effective <= 0.0 else f"{math.ceil(4.0 / effective):d}"
        print(
            f"{altitude:9.1f} | {m.swath():15.2f} | {capture:20.2f} |"
            f" etkin {effective:4.2f} m -> {lanes}"
        )
    print("(mevcut MissionProfile.lane_spacing = 4.0 m, search_depth = 4.0 m,")
    print(" saha bottom_depth = 20.0 m -> irtifa 16 m)")


def section_pattern() -> None:
    """§6 -- arama deseninin tespite etkisi.

    Mevcut `square_search` hedefi kare **merkezinde** varsayiyor
    (`autonomy._run_detection`, obje konumu TBD) ve karar 232 serit
    sayisini tek sayiya yuvarlayarak ortadaki seridi merkezden
    geciriyor. Yani merkez varsayimi altinda kapsama **%100**.

    Obje konumu duyuruldugunda (Madde 7.2.1) bu varsayim dusecek. Bu
    bolum ikisini ayri olcuyor: merkez varsayimiyla ve objenin kare
    icinde duzgun dagildigi varsayimiyla.
    """
    import numpy as np

    from uwsim.mission.autonomy import MissionProfile, square_search
    from uwsim.mission.field import Square

    print("\n## 6. Arama deseni -- kapsama")
    square = Square(name="kare1", x=0.0, y=0.0, size=4.0)
    print("istenen lane_spacing | uretilen serit | gercek aralik(m)")
    for spacing in (4.0, 1.5, 1.0, 0.8, 0.6, 0.3):
        profile = MissionProfile(lane_spacing=spacing)
        points = np.array([[w.x, w.y] for w in square_search(square, profile)])
        lanes = sorted(set(round(float(p[1]), 6) for p in points))
        gap = (
            min(b - a for a, b in zip(lanes, lanes[1:], strict=False))
            if len(lanes) > 1
            else float("nan")
        )
        print(f"{spacing:20.1f} | {len(lanes):14d} | {gap:17.2f}")
    print("-> `spacing = max(1.5, profile.lane_spacing)` tabani yuzunden")
    print("   serit araligi 1.5 m'nin ALTINA inemiyor. Optik 0.5-0.6 m")
    print("   istiyor; desen bunu uretemez (autonomy.py, baska ajanin elinde).")

    profile = MissionProfile(lane_spacing=1.5)
    points = np.array([[w.x, w.y] for w in square_search(square, profile)])
    lanes = sorted(set(round(float(p[1]), 6) for p in points))
    ys = np.linspace(-2.0, 2.0, 801)
    print("\nirtifa | yakalama(+/-m) | merkez varsayimi | obje duzgun dagilimli")
    for altitude in (0.4, 0.5):
        m = _model(ntu=6.0, altitude=altitude, tilt=math.radians(20.0))
        capture = lateral_capture(m)
        covered = sum(1 for y in ys if any(abs(y - lane) <= capture for lane in lanes))
        need = math.ceil(4.0 / (2.0 * capture)) if capture > 0.0 else 0
        print(
            f"{altitude:6.1f} | {capture:14.2f} | %100 (karar 232:"
            f" orta serit merkezden gecer) | %{100.0 * covered / len(ys):.0f}"
            f"  (tam kapsama icin {need} serit gerekir, desen {len(lanes)} veriyor)"
        )


def main() -> None:
    print("# Optik takas olcumleri (source: sim)")
    print("# uwsim.perception.optics; yer tutucular §4'te")
    section_altitude()
    section_tilt()
    section_lumens()
    section_separation()
    section_sensitivity()
    section_lane()
    section_pattern()


if __name__ == "__main__":
    main()
