"""Eksen takımları ve dönüşümler (SIM_SPEC Bölüm 3).

Kurallar:
    * Dünya çerçevesi NED: x Kuzey, y Doğu, z **aşağı**. Derinlik pozitif z'dir.
    * Gövde çerçevesi: x ileri, y sağa, z aşağı.
    * Yönelim birim kuaterniyon `q = [qw, qx, qy, qz]`, gövde -> NED.
    * Euler açıları yalnızca giriş/çıkış için, ZYX sırası (roll φ, pitch θ, yaw ψ).
"""

from __future__ import annotations

import numpy as np


def skew(a) -> np.ndarray:
    """Çapraz çarpım matrisi S(a); `S(a) @ b == np.cross(a, b)`."""
    a = np.asarray(a, dtype=float).reshape(3)
    return np.array(
        [
            [0.0, -a[2], a[1]],
            [a[2], 0.0, -a[0]],
            [-a[1], a[0], 0.0],
        ]
    )


#: SIM_SPEC'teki kısa ad.
S = skew


def cross3(a, b) -> np.ndarray:
    """İki 3-vektörün çapraz çarpımı, `np.cross`'tan ~10 kat hızlı.

    `np.cross` genel eksen/yayın desteği için ciddi Python yükü taşır; adım
    döngüsünde saniyede yüz binlerce kez çağrıldığı için burada açık formül
    kullanılır. Sonuç `np.cross(a, b)` ile birebir aynıdır (testle sabitlenir).
    """
    a0, a1, a2 = a[0], a[1], a[2]
    b0, b1, b2 = b[0], b[1], b[2]
    return np.array([a1 * b2 - a2 * b1, a2 * b0 - a0 * b2, a0 * b1 - a1 * b0])


def quat_normalize(q) -> np.ndarray:
    """Kuaterniyonu birim norma çeker. Sıfır norm hata verir."""
    q = np.asarray(q, dtype=float).reshape(4)
    n = float(np.linalg.norm(q))
    if n == 0.0:
        raise ValueError("kuaterniyon normu sıfır")
    return q / n


def rotation_matrix(q) -> np.ndarray:
    """R(q): gövde -> NED dönüşüm matrisi.

    Varsayım: `q` birim kuaterniyondur (gerekirse önce `quat_normalize`).
    """
    qw, qx, qy, qz = np.asarray(q, dtype=float).reshape(4)
    return np.array(
        [
            [
                1 - 2 * (qy * qy + qz * qz),
                2 * (qx * qy - qz * qw),
                2 * (qx * qz + qy * qw),
            ],
            [
                2 * (qx * qy + qz * qw),
                1 - 2 * (qx * qx + qz * qz),
                2 * (qy * qz - qx * qw),
            ],
            [
                2 * (qx * qz - qy * qw),
                2 * (qy * qz + qx * qw),
                1 - 2 * (qx * qx + qy * qy),
            ],
        ]
    )


#: SIM_SPEC'teki kısa ad.
R = rotation_matrix


def quat_multiply(a, b) -> np.ndarray:
    """Hamilton çarpımı a ⊗ b, [w, x, y, z] sırasıyla."""
    aw, ax, ay, az = np.asarray(a, dtype=float).reshape(4)
    bw, bx, by, bz = np.asarray(b, dtype=float).reshape(4)
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def quat_derivative(q, omega_b) -> np.ndarray:
    """q̇ = ½ · q ⊗ [0, ω_b]  (SIM_SPEC 4.1)."""
    w = np.asarray(omega_b, dtype=float).reshape(3)
    return 0.5 * quat_multiply(q, np.array([0.0, w[0], w[1], w[2]]))


def quat_from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ZYX Euler (rad) -> kuaterniyon [qw, qx, qy, qz], gövde -> NED."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def euler_from_quat(q) -> np.ndarray:
    """Kuaterniyon -> ZYX Euler [roll, pitch, yaw] (rad).

    Varsayım: yalnızca giriş/çıkış içindir. θ = ±90°'de yaw/roll ayrışması
    tekildir; o noktada pitch ±90° olarak kırpılır ve roll sıfır alınır.
    """
    qw, qx, qy, qz = quat_normalize(q)
    sin_p = 2.0 * (qw * qy - qz * qx)
    if abs(sin_p) >= 1.0 - 1e-12:
        pitch = np.sign(sin_p) * (np.pi / 2)
        yaw = 2.0 * np.arctan2(qz, qw)
        return np.array([0.0, pitch, np.arctan2(np.sin(yaw), np.cos(yaw))])
    roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    pitch = np.arcsin(sin_p)
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return np.array([roll, pitch, yaw])


def ned_to_body(q, v_n) -> np.ndarray:
    """NED'deki bir vektörü gövde çerçevesine taşır: R(q)ᵀ · v_n."""
    return rotation_matrix(q).T @ np.asarray(v_n, dtype=float).reshape(3)


def body_to_ned(q, v_b) -> np.ndarray:
    """Gövdedeki bir vektörü NED'e taşır: R(q) · v_b."""
    return rotation_matrix(q) @ np.asarray(v_b, dtype=float).reshape(3)
