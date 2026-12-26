"""Algılama katmanı: su altı optiği ve tespit olasılığı.

`uwsim.mission.detection` bir **zamanlama** vekili verir (karar 149-152).
Bu paket onun yerine geçebilen bir **olasılık** modeli verir: sönüm ->
görünür kontrast -> objenin piksel boyu -> tespit olasılığı.

Bu paket de `uwsim`in geri kalanı gibi yarışma yazılımına **asla** içe
aktarılmaz (Madde 7.3.2.3: Komuta Kontrol ekranında simüle veri = maç
puanı sıfır). Çıktıları `source: sim` etiketiyle taşınır.
"""

from uwsim.perception.optics import (
    SOURCE_TAG,
    CameraSpec,
    LightSpec,
    OpticalDetectionModel,
    TargetSpec,
    WaterSpec,
    apparent_contrast,
    attenuation_from_turbidity,
    cycles_on_target,
    horizontal_visibility,
    required_lumens,
    swath_width,
    transfer_probability,
    underwater_half_fov,
)

__all__ = [
    "SOURCE_TAG",
    "CameraSpec",
    "LightSpec",
    "OpticalDetectionModel",
    "TargetSpec",
    "WaterSpec",
    "apparent_contrast",
    "attenuation_from_turbidity",
    "cycles_on_target",
    "horizontal_visibility",
    "required_lumens",
    "swath_width",
    "transfer_probability",
    "underwater_half_fov",
]
