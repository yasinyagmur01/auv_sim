"""Sayısal doğrusallaştırma, özdeğerler ve kararlılık marjları (M8).

M5'in dört doğrulama yolu kontrol katmanına şöyle uzar: kontrolcü
kazançları deneme yanılmayla değil, **doğrusallaştırılmış modelin
marjlarıyla** ayarlanır; ve doğrusal modelin kendisi, küçük sinyalde
doğrusal olmayan koşuyla karşılaştırılarak doğrulanır (T26).

İkinci kazanımı daha değerli: karar 42'deki bulgu ("örnek araç ileri
seyirde pitch'te kararsız") şu anda yalnızca zaman serisinden görülüyor.
Doğrusallaştırma onu **analitik** hâle getirir: `A`'nın bir özdeğeri sağ
yarı düzlemde çıkar ve kararsızlığın hangi hızda başladığı taranabilir.

**Yönelim parametrizasyonu.** Durum vektörü kuaterniyon taşır ve norm
kısıtı yüzünden `∂f/∂q` tekildir. Doğrusallaştırmada **Euler açıları**
kullanılır (12 durum: konum 3, Euler 3, hız 6). Bu, θ = ±90° yakınında
geçersizdir -- ama denge noktaları orada değildir; torpido formlu dikey
hareket için kuaterniyon tabanlı bir hata-durumu doğrusallaştırması
gerekir ve o, bu modülün kapsamı dışındadır.

**Giriş.** Giriş doğrudan **wrench**tir (6,): dağıtım ve itici gecikmesi
ayrı, daha hızlı halkalardır. Bu, kontrol tasarımının standart ayrımıdır
ve `τ`dan `f`e geçiş M7'nin işidir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from uwsim.core.frames import euler_from_quat, quat_from_euler
from uwsim.core.state import State

#: Merkezi farkın varsayılan adımları (durum ve giriş için).
DEFAULT_EPS_STATE = 1e-6
DEFAULT_EPS_INPUT = 1e-4

#: 12 durumun adları.
STATE_NAMES = (
    "x",
    "y",
    "z",
    "roll",
    "pitch",
    "yaw",
    "u",
    "v",
    "w",
    "p",
    "q",
    "r",
)
INPUT_NAMES = ("X", "Y", "Z", "K", "M", "N")


def euler_rate_matrix(roll: float, pitch: float) -> np.ndarray:
    """`T(φ, θ)`: gövde açısal hızından Euler açı hızlarına (ZYX).

        φ̇ = p + sinφ·tanθ·q + cosφ·tanθ·r
        θ̇ = cosφ·q − sinφ·r
        ψ̇ = (sinφ/cosθ)·q + (cosφ/cosθ)·r

    θ = ±90°'de tekildir; bu modülün temel sınırı budur.
    """
    sr, cr = math.sin(roll), math.cos(roll)
    ct = math.cos(pitch)
    if abs(ct) < 1e-9:
        raise ValueError(
            f"pitch = {math.degrees(pitch):.1f}°: Euler parametrizasyonu tekil. "
            f"Doğrusallaştırma θ = ±90° yakınında geçerli değildir."
        )
    tt = math.tan(pitch)
    return np.array(
        [
            [1.0, sr * tt, cr * tt],
            [0.0, cr, -sr],
            [0.0, sr / ct, cr / ct],
        ]
    )


def state_to_reduced(state: State) -> np.ndarray:
    """`State` -> 12 elemanlı indirgenmiş durum."""
    return np.concatenate([state.p_n, euler_from_quat(state.q), state.nu])


def reduced_to_state(x: np.ndarray, n_thrusters: int = 0, f_thr=None) -> State:
    """İndirgenmiş durum -> `State`."""
    x = np.asarray(x, dtype=float).reshape(12)
    thr = np.zeros(int(n_thrusters)) if f_thr is None else np.asarray(f_thr, dtype=float)
    return State(p_n=x[0:3], q=quat_from_euler(*x[3:6]), nu=x[6:12], f_thr=thr)


class _ExternalWrench:
    """Doğrusallaştırmanın giriş kanalı: gövde çerçevesinde sabit wrench."""

    name = "linearize_input"

    def __init__(self, value=None) -> None:
        self.value = np.zeros(6) if value is None else np.asarray(value, dtype=float).reshape(6)

    def wrench(self, t, state, vehicle, env) -> np.ndarray:
        return self.value


def trim_wrench(sim, state: State) -> np.ndarray:
    """Verilen durumda bütün kuvvetleri dengeleyen wrench (N, N·m).

    `ν̇ = 0` olması için gereken giriş. Hareketsiz bir durumda bu
    hidrostatiğin tersidir; ileri seyirde sönüm ve Munk momentini de kapsar.
    """
    _, tau = sim.accel(0.0, state)
    return -np.asarray(tau, dtype=float).reshape(6)


@dataclass
class LinearModel:
    """`ẋ = A·x + B·u` (12 durum, 6 giriş), bir denge noktası çevresinde.

    Attributes:
        a: (12, 12) durum matrisi.
        b: (12, 6) giriş matrisi.
        x0: Doğrusallaştırma noktası (indirgenmiş durum).
        u0: O noktadaki denge girişi (wrench).
        residual: `ν̇` ve Euler hızlarının normu -- denge ne kadar iyi
            sağlanmış. **Konum türevleri hariçtir**: ileri seyirde
            `ṗ = R·v_b ≠ 0`'dır ve bu bir denge ihlali değil, serbest
            integratörün doğal davranışıdır. İlk yazımda konum dahil
            edilince 0.8 m/s'lik bir süzülme noktası "artık 0.8" diye
            raporlanıyor, denge sanki bozukmuş gibi görünüyordu.
    """

    a: np.ndarray
    b: np.ndarray
    x0: np.ndarray
    u0: np.ndarray
    residual: float = 0.0

    @property
    def eigenvalues(self) -> np.ndarray:
        """Özdeğerler, gerçek kısma göre azalan sırada."""
        vals = np.linalg.eigvals(self.a)
        return vals[np.argsort(-vals.real)]

    @property
    def unstable(self) -> np.ndarray:
        """Sağ yarı düzlemdeki özdeğerler (serbest hareket modları hariç).

        Konum durumları (`x`, `y`, `z`, `yaw`) açık döngüde integratördür;
        özdeğerleri tam sıfırdır ve bu kararsızlık değildir. Yalnızca
        gerçek kısmı pozitif olanlar bildirilir.
        """
        vals = self.eigenvalues
        return vals[vals.real > 1e-9]

    @property
    def is_stable(self) -> bool:
        """Kararsız (sağ yarı düzlem) mod yok mu."""
        return self.unstable.size == 0

    def transfer(self, c_out, omegas, input_index: int) -> np.ndarray:
        """`C(jωI − A)⁻¹B[:, i]` frekans cevabı."""
        c = np.asarray(c_out, dtype=float).reshape(1, -1)
        b = self.b[:, int(input_index)].reshape(-1, 1)
        eye = np.eye(self.a.shape[0])
        out = np.empty(len(omegas), dtype=complex)
        for k, w in enumerate(omegas):
            out[k] = (c @ np.linalg.solve(1j * w * eye - self.a, b))[0, 0]
        return out


def linearize(
    sim,
    state: State,
    u0=None,
    eps_state: float = DEFAULT_EPS_STATE,
    eps_input: float = DEFAULT_EPS_INPUT,
) -> LinearModel:
    """Denge noktasında merkezi farkla `A` ve `B`.

    Args:
        sim: `Simulator`. **İtici kaynakları ve komut kullanılmaz**; giriş
            doğrudan wrench olarak uygulanır, böylece doğrusal model
            dağıtımdan ve itici gecikmesinden bağımsız kalır.
        state: Doğrusallaştırma noktası.
        u0: O noktadaki denge girişi. None ise `trim_wrench` ile bulunur.
        eps_state, eps_input: Merkezi fark adımları.

    `residual` alanı dengenin ne kadar iyi sağlandığını söyler: büyükse
    verilen nokta denge değildir ve doğrusal model o noktada anlamsızdır.
    """
    from uwsim.core.simulator import Simulator

    inp = _ExternalWrench(np.zeros(6))
    # İtici kaynaklarını dışarıda bırakıp giriş kanalını ekleyen bir ikiz
    # simülatör: orijinal `sim`in kaynaklarından `Thrusters` çıkarılır.
    sources = tuple(s for s in sim.sources if getattr(s, "name", "") != "thrusters")
    twin = Simulator(sim.vehicle, sim.env, dof_mask=sim.dof_mask, sources=(*sources, inp))

    base = state_to_reduced(state)
    if u0 is None:
        inp.value = np.zeros(6)
        u0 = trim_wrench(twin, reduced_to_state(base))
    u0 = np.asarray(u0, dtype=float).reshape(6)

    def f_red(x: np.ndarray, u: np.ndarray) -> np.ndarray:
        inp.value = np.asarray(u, dtype=float).reshape(6)
        st = reduced_to_state(x)
        nu_dot, _ = twin.accel(0.0, st)
        out = np.empty(12)
        out[0:3] = st.rotation @ st.v_b
        out[3:6] = euler_rate_matrix(x[3], x[4]) @ st.omega_b
        out[6:12] = nu_dot
        return out

    # Konum satırları (0:3) hariç: ṗ ≠ 0 denge ihlali değildir.
    residual = float(np.linalg.norm(f_red(base, u0)[3:12]))

    a = np.empty((12, 12))
    for j in range(12):
        step = eps_state * max(1.0, abs(base[j]))
        plus, minus = base.copy(), base.copy()
        plus[j] += step
        minus[j] -= step
        a[:, j] = (f_red(plus, u0) - f_red(minus, u0)) / (2.0 * step)

    b = np.empty((12, 6))
    for j in range(6):
        step = eps_input * max(1.0, abs(u0[j]))
        plus, minus = u0.copy(), u0.copy()
        plus[j] += step
        minus[j] -= step
        b[:, j] = (f_red(base, plus) - f_red(base, minus)) / (2.0 * step)

    inp.value = np.zeros(6)
    return LinearModel(a=a, b=b, x0=base, u0=u0, residual=residual)


def pid_response(gains, omegas, dt: float | None = None) -> np.ndarray:
    """PID'in sürekli zamanlı frekans cevabı `K(jω)`.

    `K(s) = kp + ki/s + kd·s/(τ_d·s + 1)`. `dt` verilirse örnekleyicinin
    ortalama yarım periyot gecikmesi (`exp(−jω·dt/2)`) de çarpılır: ayrık
    bir kontrolcünün faz marjını sürekli zamanlı sanmak, marjı olduğundan
    iyi gösterir.
    """
    w = np.asarray(omegas, dtype=float)
    s = 1j * w
    k = gains.kp + gains.ki / s
    if gains.kd != 0.0:
        k = k + gains.kd * s / (gains.tau_d * s + 1.0)
    if dt:
        k = k * np.exp(-1j * w * dt / 2.0)
    return k


def _wrap_pi(angle: float) -> float:
    """Açıyı `(−π, π]` aralığına sarar."""
    return float(-(math.fmod(-angle + math.pi, 2.0 * math.pi) - math.pi))


@dataclass
class Margins:
    """Kazanç ve faz marjları.

    `gain_margin` dB, `phase_margin` derece. Kesişim bulunamazsa `inf`.
    """

    gain_margin_db: float
    phase_margin_deg: float
    gain_crossover: float
    phase_crossover: float

    @property
    def acceptable(self) -> bool:
        """Mühendislik eşiği: ≥6 dB kazanç, ≥30° faz marjı."""
        return self.gain_margin_db >= 6.0 and self.phase_margin_deg >= 30.0


def margins(loop: np.ndarray, omegas) -> Margins:
    """Açık döngü cevabından kazanç ve faz marjları.

    `loop` = `K(jω)·G(jω)`. Kazanç geçiş frekansı `|L| = 1`, faz geçişi
    `∠L = −180°`. Kesişimler lineer interpolasyonla bulunur.
    """
    w = np.asarray(omegas, dtype=float)
    mag = np.abs(loop)
    phase = np.unwrap(np.angle(loop))

    gain_cross = float("nan")
    phase_margin = float("inf")
    sign = np.sign(mag - 1.0)
    idx = np.flatnonzero(np.diff(sign) != 0)
    if idx.size:
        i = int(idx[0])
        frac = (1.0 - mag[i]) / (mag[i + 1] - mag[i])
        gain_cross = float(w[i] + frac * (w[i + 1] - w[i]))
        ph = phase[i] + frac * (phase[i + 1] - phase[i])
        # Faz marjı (−180, 180] aralığına sarılmak **zorundadır**. `unwrap`
        # fazı sürekli yapar ama dalı keyfidir; sarmazsanız 448° gibi
        # anlamsız bir marj çıkar (ilk yazımda çıktı).
        phase_margin = float(math.degrees(_wrap_pi(ph + math.pi)))

    phase_cross = float("nan")
    gain_margin = float("inf")
    wrapped = phase + math.pi
    idx = np.flatnonzero(np.diff(np.sign(wrapped)) != 0)
    if idx.size:
        i = int(idx[0])
        frac = -wrapped[i] / (wrapped[i + 1] - wrapped[i])
        phase_cross = float(w[i] + frac * (w[i + 1] - w[i]))
        m = mag[i] + frac * (mag[i + 1] - mag[i])
        gain_margin = float(-20.0 * math.log10(m)) if m > 0.0 else float("inf")

    return Margins(gain_margin, phase_margin, gain_cross, phase_crossover=phase_cross)


def pitch_stability_sweep(sim, speeds, depth: float = 10.0) -> dict:
    """İleri hıza göre pitch kararlılığı taraması -- karar 42'nin analitiği.

    Her hızda araç sabit `u` ile süzülürken doğrusallaştırılır ve en büyük
    özdeğerin gerçek kısmı raporlanır. Karar 42 der ki örnek araç ileri
    seyirde pitch'te kararsızdır ve mekanizma `C_A`'dan çıkan Munk
    momentidir (`M = (A_w − A_u)·u·w`). Munk momenti `u` ile büyür, dönme
    sönümü ise sabittir; dolayısıyla bir eşik hız olmalıdır. Bu fonksiyon
    o eşiği **ölçer**.

    Returns:
        `{hız: en büyük özdeğerin gerçek kısmı}`. Değer **tam 0** ise
        kararsız mod yoktur: konum durumları serbest integratör olduğundan
        en büyük gerçek kısım o hâlde 0'a sabitlenir.
    """
    out = {}
    for speed in speeds:
        state = State(
            p_n=np.array([0.0, 0.0, float(depth)]),
            q=np.array([1.0, 0.0, 0.0, 0.0]),
            nu=np.array([float(speed), 0.0, 0.0, 0.0, 0.0, 0.0]),
        )
        model = linearize(sim, state)
        out[float(speed)] = float(model.eigenvalues[0].real)
    return out
