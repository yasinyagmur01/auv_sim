"""Durum vektörü ve kuaterniyon yardımcıları (SIM_SPEC Bölüm 3).

Durum:
    p_n   : [x, y, z]            NED konumu (m), z aşağı pozitif (= derinlik)
    q     : [qw, qx, qy, qz]     birim kuaterniyon, gövde -> NED
    nu    : [u, v, w, p, q, r]   gövde çerçevesinde **mutlak** hız (yere göre)
    f_thr : [f_0 .. f_{n-1}]     itici itkileri (N) -- M4; birinci derece
                                 gecikmeli olduğu için durumun parçasıdır

Düzleştirilmiş vektör `[p_n, q, nu, f_thr]` sırasındadır; uzunluğu
`13 + n_itici`'dir. İtici yoksa 13'tür.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from uwsim.core.frames import (
    euler_from_quat,
    quat_from_euler,
    quat_normalize,
    rotation_matrix,
)

#: Rijit gövde durumunun uzunluğu: 3 konum + 4 kuaterniyon + 6 hız.
#: Toplam durum uzunluğu `STATE_SIZE + n_itici`'dir.
STATE_SIZE = 13


@dataclass
class State:
    """Aracın anlık durumu. Birimler SI, açılar radyan."""

    p_n: np.ndarray
    q: np.ndarray
    nu: np.ndarray
    f_thr: np.ndarray = field(default_factory=lambda: np.zeros(0))

    def __post_init__(self) -> None:
        self.p_n = np.asarray(self.p_n, dtype=float).reshape(3)
        self.q = np.asarray(self.q, dtype=float).reshape(4)
        self.nu = np.asarray(self.nu, dtype=float).reshape(6)
        self.f_thr = np.asarray(self.f_thr, dtype=float).reshape(-1)
        self._rotation: np.ndarray | None = None
        self._rotation_q: np.ndarray | None = None

    @property
    def rotation(self) -> np.ndarray:
        """R(q), gövde -> NED. İlk erişimde hesaplanır ve saklanır.

        Adım döngüsünde aynı durumu birkaç kuvvet kaynağı kullandığı için
        önbelleğe alınır. `q`'ya yeni bir dizi atanırsa önbellek kimlik
        karşılaştırmasıyla geçersizleşir. (Diziyi yerinde değiştirmek --
        `state.q[0] = ...` -- yakalanmaz; durumu değiştirmek yerine yeni bir
        `State` kurun.)
        """
        if self._rotation is None or self._rotation_q is not self.q:
            self._rotation = rotation_matrix(self.q)
            self._rotation_q = self.q
        return self._rotation

    # --- kolaylık erişimleri ---
    @property
    def depth(self) -> float:
        """Derinlik (m) = NED z bileşeni."""
        return float(self.p_n[2])

    @property
    def v_b(self) -> np.ndarray:
        """Gövde çerçevesinde öteleme hızı [u, v, w]."""
        return self.nu[0:3]

    @property
    def omega_b(self) -> np.ndarray:
        """Gövde çerçevesinde açısal hız [p, q, r]."""
        return self.nu[3:6]

    @property
    def euler(self) -> np.ndarray:
        """ZYX Euler açıları [roll, pitch, yaw] (rad) -- yalnızca çıktı için."""
        return euler_from_quat(self.q)

    @property
    def n_thrusters(self) -> int:
        return int(self.f_thr.size)

    # --- kurucular ve dönüşümler ---
    @classmethod
    def rest(cls, depth: float = 0.0, n_thrusters: int = 0) -> State:
        """Hareketsiz, yatay, verilen derinlikte başlangıç durumu."""
        return cls(
            np.array([0.0, 0.0, float(depth)]),
            np.array([1.0, 0.0, 0.0, 0.0]),
            np.zeros(6),
            np.zeros(int(n_thrusters)),
        )

    @classmethod
    def from_euler(
        cls, p_n, roll: float, pitch: float, yaw: float, nu=None, n_thrusters: int = 0
    ) -> State:
        """Euler açılarından durum kurar (giriş kolaylığı)."""
        return cls(
            p_n,
            quat_from_euler(roll, pitch, yaw),
            np.zeros(6) if nu is None else nu,
            np.zeros(int(n_thrusters)),
        )

    def with_thrusters(self, n: int) -> State:
        """Aynı rijit gövde durumu, `n` iticinin itkisi sıfırdan başlayarak."""
        if self.n_thrusters == n:
            return self
        if self.n_thrusters != 0:
            raise ValueError(
                f"durumda {self.n_thrusters} itici var, {n} isteniyor; itici itkilerini açıkça ver"
            )
        return State(self.p_n.copy(), self.q.copy(), self.nu.copy(), np.zeros(int(n)))

    def to_vector(self) -> np.ndarray:
        """[p_n, q, nu, f_thr] olarak düz vektör (integratör için)."""
        return np.concatenate([self.p_n, self.q, self.nu, self.f_thr])

    @classmethod
    def from_vector(cls, x) -> State:
        """Düz vektörden durum kurar; itici sayısı uzunluktan çıkarılır."""
        x = np.asarray(x, dtype=float).reshape(-1)
        if x.size < STATE_SIZE:
            raise ValueError(f"durum vektörü en az {STATE_SIZE} elemanlı olmalı, {x.size} geldi")
        return cls(x[0:3], x[3:7], x[7:13], x[13:])

    def normalized(self) -> State:
        """Kuaterniyonu birim norma çekilmiş bir kopya döner (her adımdan sonra)."""
        return State(self.p_n.copy(), quat_normalize(self.q), self.nu.copy(), self.f_thr.copy())
