"""Bağımsız integratörle çapraz doğrulama.

Simülatörün kendi RK4'ü sabit adımlıdır. Burada **aynı türev fonksiyonu**
tamamen farklı bir integratöre (`scipy.integrate.solve_ivp`, varsayılan
DOP853 — 8. mertebe Dormand-Prince, uyarlanabilir adım) verilir ve iki
yörünge karşılaştırılır.

Neyi doğrular, neyi doğrulamaz:

* **Doğrular:** zaman integrasyonunun doğruluğu, adım boyu seçiminin
  yeterliliği, kuaterniyon normalizasyonunun yörüngeyi bozmaması.
* **Doğrulamaz:** türev fonksiyonunun kendisi. İki yol aynı `derivative`i
  çağırdığı için fizikteki bir hata ikisinde de aynı şekilde görünür.
  Fiziğin bağımsız denetimi `tests/test_m2m3_crosscheck.py` (ikinci, elle
  yazılmış uygulama) ve `uwsim.verify.benchmarks` (kapalı form) işidir.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from uwsim.core.frames import quat_multiply, quat_normalize
from uwsim.core.state import STATE_SIZE, State

#: Varsayılan referans integratör: yüksek mertebeli, uyarlanabilir adımlı.
DEFAULT_METHOD = "DOP853"
DEFAULT_RTOL = 1e-11
DEFAULT_ATOL = 1e-12


@dataclass(frozen=True)
class ReferenceComparison:
    """İki yörüngenin karşılaştırması.

    Attributes:
        t: Karşılaştırma zamanları (s).
        position_error: Her anda NED konum farkının normu (m).
        velocity_error: Her anda ν farkının normu (SI).
        angle_error: Her anda kuaterniyonlar arası açı (rad).
        thrust_error: İtici itkisi farkının normu (N); itici yoksa sıfır.
        method: Kullanılan referans integratör.
        rtol: Referansın bağıl toleransı.
        n_eval: Referansın türev değerlendirme sayısı.
    """

    t: np.ndarray
    position_error: np.ndarray
    velocity_error: np.ndarray
    angle_error: np.ndarray
    thrust_error: np.ndarray
    method: str
    rtol: float
    n_eval: int

    @property
    def max_position_error(self) -> float:
        return float(np.max(self.position_error))

    @property
    def max_velocity_error(self) -> float:
        return float(np.max(self.velocity_error))

    @property
    def max_angle_error(self) -> float:
        return float(np.max(self.angle_error))

    @property
    def max_thrust_error(self) -> float:
        return float(np.max(self.thrust_error)) if self.thrust_error.size else 0.0

    def summary(self) -> str:
        return (
            f"{self.method} (rtol={self.rtol:g}, {self.n_eval} türev değerlendirmesi): "
            f"konum {self.max_position_error:.3e} m, "
            f"hız {self.max_velocity_error:.3e}, "
            f"açı {self.max_angle_error:.3e} rad"
        )


def quaternion_angle(q_a, q_b) -> np.ndarray:
    """İki kuaterniyon arasındaki açı (rad); q ve −q aynı dönüş sayılır.

    Bağıl kuaterniyon `q_rel = conj(a) ⊗ b` üzerinden
    `θ = 2·atan2(‖q_rel_vec‖, |q_rel_w|)` ile hesaplanır.

    `2·arccos(|a·b|)` formülü **kullanılmaz**: a ≈ b iken a·b 1'e 1 eps
    yaklaşır ve arccos'un türevi orada sonsuza gittiği için açı ~2e-8'in
    altında ölçülemez, sonra birden tam sıfıra düşer. Yakınsama mertebesi
    ölçümünde bu, 4. mertebenin 2'ye düşmüş gibi görünmesine yol açar;
    atan2 formülü küçük açılarda tam hassasiyet korur.
    """
    a = np.atleast_2d(np.asarray(q_a, dtype=float))
    b = np.atleast_2d(np.asarray(q_b, dtype=float))
    a = a / np.linalg.norm(a, axis=1, keepdims=True)
    b = b / np.linalg.norm(b, axis=1, keepdims=True)

    out = np.zeros(len(a))
    for i in range(len(a)):
        conj = np.array([a[i, 0], -a[i, 1], -a[i, 2], -a[i, 3]])
        rel = quat_multiply(conj, b[i])
        out[i] = 2.0 * np.arctan2(np.linalg.norm(rel[1:4]), abs(rel[0]))
    return out


def solve_reference(
    sim,
    state0: State,
    duration: float,
    t_eval=None,
    method: str = DEFAULT_METHOD,
    rtol: float = DEFAULT_RTOL,
    atol: float = DEFAULT_ATOL,
    normalize: bool = True,
):
    """Simülatörün türevini `solve_ivp` ile integre eder.

    Args:
        sim: `Simulator` örneği (yalnızca `derivative` ve `n_thrusters` kullanılır).
        state0: Başlangıç durumu.
        duration: Süre (s).
        t_eval: Çıktı istenen zamanlar; None ise integratörün seçtiği adımlar.
        method: `solve_ivp` yöntemi.
        rtol, atol: Tolerans.
        normalize: Çıktıdaki kuaterniyonları birim norma çeker. Türev
            analitik olarak normu korur, ama uyarlanabilir integratör küçük
            bir sapma bırakır; karşılaştırmayı bu sapmadan arındırmak için.

    Returns:
        `(t, x)`; `x` biçimi `(len(t), 13 + n_itici)`.

    Raises:
        RuntimeError: Integratör yakınsamazsa.
    """
    from scipy.integrate import solve_ivp

    x0 = state0.with_thrusters(sim.n_thrusters).normalized().to_vector()
    sol = solve_ivp(
        fun=lambda t, x: sim.derivative(t, x),
        t_span=(0.0, float(duration)),
        y0=x0,
        method=method,
        rtol=rtol,
        atol=atol,
        t_eval=None if t_eval is None else np.asarray(t_eval, dtype=float),
        dense_output=False,
    )
    if not sol.success:
        raise RuntimeError(f"referans integratör yakınsamadı: {sol.message}")

    x = np.asarray(sol.y, dtype=float).T.copy()
    if normalize:
        for i in range(x.shape[0]):
            x[i, 3:7] = quat_normalize(x[i, 3:7])
    return np.asarray(sol.t, dtype=float), x, int(sol.nfev)


def compare_with_reference(
    sim,
    state0: State,
    duration: float,
    dt: float,
    log_interval: float | None = None,
    method: str = DEFAULT_METHOD,
    rtol: float = DEFAULT_RTOL,
    atol: float = DEFAULT_ATOL,
) -> ReferenceComparison:
    """Simülatörü koşar, aynı anlarda referansla karşılaştırır."""
    interval = dt if log_interval is None else log_interval
    result = sim.run(duration=duration, dt=dt, state0=state0, log_interval=interval)

    t_ref, x_ref, n_eval = solve_reference(
        sim, state0, duration, t_eval=result.t, method=method, rtol=rtol, atol=atol
    )
    if len(t_ref) != len(result.t):
        raise RuntimeError(
            f"referans {len(t_ref)} nokta döndürdü, simülatör {len(result.t)} kayıt yaptı"
        )

    return ReferenceComparison(
        t=result.t.copy(),
        position_error=np.linalg.norm(result.p_n - x_ref[:, 0:3], axis=1),
        velocity_error=np.linalg.norm(result.nu - x_ref[:, 7:13], axis=1),
        angle_error=quaternion_angle(result.q, x_ref[:, 3:7]),
        thrust_error=(
            np.linalg.norm(result.f_thr - x_ref[:, STATE_SIZE:], axis=1)
            if sim.n_thrusters
            else np.zeros(len(result.t))
        ),
        method=method,
        rtol=rtol,
        n_eval=n_eval,
    )
