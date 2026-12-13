"""Topluluk (batch) türevi: `N` durumu tek geçişte.

**Neden gerekli.** Ölçülen hız dt = 1 ms, 8 itici, tam 6-DOF ile gerçek
zamanın 2.85 katı (~2850 adım/s, tek çekirdek). 10 dakikalık bir görev
3.5 dakika duvar saati demek; 200 örneklik bir kampanya **12 saat**.
Bu, M11'in Monte Carlo kampanyasını pratikte kullanılamaz yapıyor.
Türev `(13+n,)` yerine `(N, 13+n)` üzerinde çalıştığında NumPy'nin
vektörizasyonu adım başına Python yükünü N'e böler.

**Neyi iddia etmiyor.** Bu, referans `Simulator.derivative`in yerine
geçmez; onun **toplu karşılığıdır** ve doğruluğu ona karşı ölçülür
(T42: 300 rastgele durumda bağıl fark < 1e-12, M5'in çapraz doğrulama
kalıbının aynısı). Referans tanım hâlâ `Simulator`dır.

**Sessiz atlama yok.** Toplu yol yalnızca yerleşik kuvvet kaynaklarını
tanır; dalga (M12) **tanınmayanlar** arasındadır ve dalgalı bir ortam
verildiğinde toplu yol durur (T45). Tanımadığı bir kaynak gördüğünde **durur**: özel bir `τ_ext`
kaynağını sessizce düşürmek, kampanya sonuçlarını kimsenin farketmeyeceği
biçimde yanlış yapardı. `tests/test_extensibility.py`'nin koruduğu
genişletilebilirlik sözleşmesi burada bir red ile korunur.
"""

from __future__ import annotations

import numpy as np

from uwsim.core.simulator import (
    STATE_SIZE,
    AddedMassCoriolis,
    CurrentAcceleration,
    Damping,
    Hydrostatics,
    RigidBodyCoriolis,
    Thrusters,
)

#: Toplu yolun tanıdığı kuvvet kaynakları.
SUPPORTED_SOURCES = (
    Hydrostatics,
    Damping,
    RigidBodyCoriolis,
    AddedMassCoriolis,
    CurrentAcceleration,
    Thrusters,
)


class UnsupportedSourceError(TypeError):
    """Toplu yolun tanımadığı bir kuvvet kaynağı verildi."""


def rotation_batch(q) -> np.ndarray:
    """`(N, 4)` kuaterniyondan `(N, 3, 3)` dönüş matrisi (gövde -> NED).

    `uwsim.core.frames.rotation_matrix`'in toplu karşılığı; aynı
    formül, aynı terim sırası.
    """
    q = np.asarray(q, dtype=float)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    out = np.empty(q.shape[:1] + (3, 3), dtype=float)
    out[:, 0, 0] = 1.0 - 2.0 * (y * y + z * z)
    out[:, 0, 1] = 2.0 * (x * y - w * z)
    out[:, 0, 2] = 2.0 * (x * z + w * y)
    out[:, 1, 0] = 2.0 * (x * y + w * z)
    out[:, 1, 1] = 1.0 - 2.0 * (x * x + z * z)
    out[:, 1, 2] = 2.0 * (y * z - w * x)
    out[:, 2, 0] = 2.0 * (x * z - w * y)
    out[:, 2, 1] = 2.0 * (y * z + w * x)
    out[:, 2, 2] = 1.0 - 2.0 * (x * x + y * y)
    return out


def quat_derivative_batch(q, omega) -> np.ndarray:
    """`q̇ = ½ · q ⊗ [0, ω]`, toplu."""
    q = np.asarray(q, dtype=float)
    omega = np.asarray(omega, dtype=float)
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    p, r, s = omega[:, 0], omega[:, 1], omega[:, 2]
    out = np.empty_like(q)
    out[:, 0] = 0.5 * (-x * p - y * r - z * s)
    out[:, 1] = 0.5 * (w * p - z * r + y * s)
    out[:, 2] = 0.5 * (z * p + w * r - x * s)
    out[:, 3] = 0.5 * (-y * p + x * r + w * s)
    return out


def cross_batch(a, b) -> np.ndarray:
    """`(N, 3) × (N, 3)`; `cross3`'ün toplu karşılığı, aynı terim sırası."""
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    out = np.empty(np.broadcast_shapes(a.shape, b.shape), dtype=float)
    out[..., 0] = a[..., 1] * b[..., 2] - a[..., 2] * b[..., 1]
    out[..., 1] = a[..., 2] * b[..., 0] - a[..., 0] * b[..., 2]
    out[..., 2] = a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]
    return out


def coriolis_force_batch(m_matrix, nu) -> np.ndarray:
    """`C(M, ν)·ν`, toplu. `coriolis_force` ile aynı cebir."""
    m = np.asarray(m_matrix, dtype=float).reshape(6, 6)
    nu = np.asarray(nu, dtype=float)
    nu1, nu2 = nu[:, 0:3], nu[:, 3:6]
    a = nu1 @ m[0:3, 0:3].T + nu2 @ m[0:3, 3:6].T
    b = nu1 @ m[3:6, 0:3].T + nu2 @ m[3:6, 3:6].T
    out = np.empty_like(nu)
    out[:, 0:3] = -cross_batch(a, nu2)
    out[:, 3:6] = -cross_batch(a, nu1) - cross_batch(b, nu2)
    return out


def damping_force_batch(d_lin, d_quad, nu_r) -> np.ndarray:
    """`D(ν_r)·ν_r`, toplu."""
    d_lin = np.asarray(d_lin, dtype=float).reshape(6)
    d_quad = np.asarray(d_quad, dtype=float).reshape(6)
    nu_r = np.asarray(nu_r, dtype=float)
    return (d_lin + d_quad * np.abs(nu_r)) * nu_r


class BatchSimulator:
    """`Simulator`ın toplu karşılığı: `(N, 13+n)` durum üzerinde türev.

    Args:
        vehicle: Araç parametreleri.
        env: Ortam.
        thrusters: İtici kümesi (varsa).
        sources: Kuvvet kaynakları; `None` ise `default_sources()`.
        dof_mask: Serbestlik maskesi.

    Raises:
        UnsupportedSourceError: Tanınmayan bir kuvvet kaynağı verilirse.
    """

    def __init__(self, vehicle, env, thrusters=None, sources=None, dof_mask=None):
        from uwsim.core.simulator import ALL_DOF, default_sources
        from uwsim.physics.rigid_body import check_symmetric

        self.vehicle = vehicle
        self.env = env
        self.thrusters = thrusters
        self.n_thrusters = 0 if thrusters is None else thrusters.n

        base = default_sources() if sources is None else tuple(sources)
        if sources is None:
            # Tekil `Simulator` dalgayı ortamdan okuyup kendiliğinden
            # takıyor (karar 219). Toplu yol da aynısını yapmak
            # **zorunda**: yoksa dalgalı bir ortamda toplu türev dalgayı
            # sessizce atlardı ve iki yol ayrışırdı. Burada eklemek,
            # aşağıdaki denetimin görünür bir red üretmesini sağlar.
            from uwsim.environment.waves import wave_force_from_env

            wave = wave_force_from_env(env)
            if wave is not None:
                base = (*base, wave)
        if thrusters is not None and not any(isinstance(s, Thrusters) for s in base):
            base = (*base, Thrusters(thrusters))
        for source in base:
            if not isinstance(source, SUPPORTED_SOURCES):
                raise UnsupportedSourceError(
                    f"toplu yol {type(source).__name__!r} kuvvet kaynağını tanımıyor "
                    f"(ad: {getattr(source, 'name', '?')!r}). Sessizce düşürmek kampanya "
                    f"sonuçlarını fark edilmeyecek biçimde yanlış yapardı. Ya bu kaynağın "
                    f"toplu karşılığını ekle ya da tekil Simulator ile koş."
                )
        self.sources = base
        self._names = tuple(s.name for s in base)
        self._has = {type(s).__name__ for s in base}

        self.dof_mask = ALL_DOF.copy() if dof_mask is None else np.asarray(dof_mask, dtype=bool)
        check_symmetric(vehicle.m_rb)
        check_symmetric(vehicle.m_a)
        self._free = np.flatnonzero(self.dof_mask)
        m_ff = np.asarray(vehicle.m_total)[np.ix_(self._free, self._free)]
        self._m_ff_inv = np.linalg.inv(m_ff)
        self._table = getattr(vehicle, "submerged_table", None)

    # --- hidrostatik -----------------------------------------------------

    def _submerged(self, depth) -> tuple[np.ndarray, np.ndarray]:
        """`(V_sub, r_b)`; tablo varsa derinliğe göre interpolasyon."""
        n = depth.shape[0]
        if self._table is None:
            return (
                np.full(n, float(self.vehicle.volume)),
                np.broadcast_to(
                    np.asarray(self.vehicle.r_b, dtype=float).reshape(1, 3), (n, 3)
                ).copy(),
            )
        table = self._table
        v = np.interp(depth, table.h, table.v_sub)
        rb = np.column_stack([np.interp(depth, table.h, table.r_b[:, i]) for i in range(3)])
        return v, rb

    def _hydrostatic(self, r_mat, depth) -> np.ndarray:
        from uwsim.physics.hydrostatics import weight

        v_sub, r_b = self._submerged(depth)
        r_g = np.asarray(self.vehicle.r_g, dtype=float).reshape(1, 3)
        w = weight(self.vehicle.mass, self.env.g)
        # `buoyancy` tekil skaler bekler; toplu yolda aynı çarpımı
        # vektör üzerinde kurarız. Formül birebir: ρ·g·V_sub.
        b = float(self.env.rho) * float(self.env.g) * v_sub

        # f = R(q)ᵀ · [0, 0, F] -- yalnızca üçüncü sütun gerekir.
        r_t_col = r_mat[:, 2, :]  # R(q)ᵀ'nin üçüncü sütunu = R'nin üçüncü satırı
        f_g = r_t_col * w
        f_b = r_t_col * (-b)[:, None]
        out = np.empty(r_mat.shape[:1] + (6,), dtype=float)
        out[:, 0:3] = f_g + f_b
        out[:, 3:6] = cross_batch(r_g, f_g) + cross_batch(r_b, f_b)
        return out

    # --- türev -----------------------------------------------------------

    def derivative(self, t: float, x) -> np.ndarray:
        """`ẋ` for `(N, 13+n)`; `Simulator.derivative`in toplu karşılığı.

        Toplama sırası referansla **aynı**: hidrostatik, sönüm, C_RB,
        C_A, akıntı ivmesi, iticiler. Kayan nokta toplaması
        birleşmeli olmadığı için sıra sonucun son bitlerini belirler.
        """
        x = np.atleast_2d(np.asarray(x, dtype=float))
        n = x.shape[0]
        expected = STATE_SIZE + self.n_thrusters
        if x.shape[1] != expected:
            raise ValueError(f"durum {x.shape[1]} sütun, {expected} bekleniyor")

        q = x[:, 3:7]
        nu = x[:, 7:13]
        depth = x[:, 2]
        r_mat = rotation_batch(q)
        v_b = nu[:, 0:3]
        omega = nu[:, 3:6]

        current = np.asarray(self.env.current_n, dtype=float).reshape(3)
        has_current = bool(current.any())
        if has_current:
            # v_c_b = R(q)ᵀ · v_c_n
            v_c_b = np.einsum("nji,j->ni", r_mat, current)
            nu_r = nu.copy()
            nu_r[:, 0:3] -= v_c_b
        else:
            v_c_b = None
            nu_r = nu

        tau = np.zeros((n, 6), dtype=float)
        if "Hydrostatics" in self._has:
            tau += self._hydrostatic(r_mat, depth)
        if "Damping" in self._has:
            tau += -damping_force_batch(self.vehicle.d_lin, self.vehicle.d_quad, nu_r)
        if "RigidBodyCoriolis" in self._has:
            tau += -coriolis_force_batch(self.vehicle.m_rb, nu)
        if "AddedMassCoriolis" in self._has:
            tau += -coriolis_force_batch(self.vehicle.m_a, nu_r)
        if "CurrentAcceleration" in self._has and has_current:
            a_c = np.zeros((n, 6), dtype=float)
            a_c[:, 0:3] = cross_batch(omega, v_c_b)
            tau += -(a_c @ np.asarray(self.vehicle.m_a, dtype=float).T)
        if self.n_thrusters:
            tau += x[:, STATE_SIZE:] @ np.asarray(self.thrusters.b_thr, dtype=float).T

        out = np.zeros((n, expected), dtype=float)
        # ṗ_n = R(q) · v_b
        out[:, 0:3] = np.einsum("nij,nj->ni", r_mat, v_b)
        out[:, 3:7] = quat_derivative_batch(q, omega)
        out[:, 7:13][:, self._free] = tau[:, self._free] @ self._m_ff_inv.T
        return out

    def thruster_derivative(self, f, f_cmd) -> np.ndarray:
        """`ḟ = (f_cmd − f)/T`, toplu. `T = 0` olanlarda türev sıfırdır."""
        if not self.n_thrusters:
            return np.zeros((np.asarray(f).shape[0], 0))
        tau_lag = np.asarray(self.thrusters.time_constant, dtype=float).reshape(self.n_thrusters)
        out = np.zeros_like(np.asarray(f, dtype=float))
        slow = tau_lag > 0.0
        out[:, slow] = (
            np.asarray(f_cmd, dtype=float)[:, slow] - np.asarray(f, dtype=float)[:, slow]
        ) / tau_lag[slow]
        return out


def rk4_batch(sim: BatchSimulator, t: float, x, dt: float) -> np.ndarray:
    """Tek RK4 adımı, toplu. Kuaterniyon adım sonunda normalize edilir."""
    k1 = sim.derivative(t, x)
    k2 = sim.derivative(t + 0.5 * dt, x + 0.5 * dt * k1)
    k3 = sim.derivative(t + 0.5 * dt, x + 0.5 * dt * k2)
    k4 = sim.derivative(t + dt, x + dt * k3)
    out = x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    norm = np.linalg.norm(out[:, 3:7], axis=1, keepdims=True)
    out[:, 3:7] /= np.where(norm > 0.0, norm, 1.0)
    return out


def run_batch(
    sim: BatchSimulator,
    x0,
    duration: float,
    dt: float,
    t0: float = 0.0,
    log_interval: float | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """`N` durumu paralel koşar; `(t, X)` döner, `X` şekli `(K, N, 13+n)`.

    Zaman `t0 + k·dt` olarak **yeniden hesaplanır** (biriktirilmez):
    tekil koşucunun determinizm kuralının aynısı (SIM_SPEC 2.3).
    """
    if dt <= 0.0:
        raise ValueError("dt pozitif olmalı")
    x = np.atleast_2d(np.asarray(x0, dtype=float)).copy()
    n_steps = int(round(duration / dt))
    stride = 1 if log_interval is None else max(1, int(round(log_interval / dt)))
    t_log = [t0]
    x_log = [x.copy()]
    for k in range(n_steps):
        x = rk4_batch(sim, t0 + k * dt, x, dt)
        if (k + 1) % stride == 0 or k == n_steps - 1:
            t_log.append(t0 + (k + 1) * dt)
            x_log.append(x.copy())
    return np.array(t_log), np.array(x_log)
