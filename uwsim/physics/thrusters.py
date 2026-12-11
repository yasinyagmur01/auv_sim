"""İtici geometrisi, itki dağıtımı, itki eğrisi ve birinci derece gecikme.

SIM_SPEC 4.7:

    B_thr[:, i] = [ d_i ; r_i × d_i ]          # 6×n, yüklemede bir kez
    f_i_cmd     = thrust_curve_i(pwm_i, V_bat) # tablodan 2B interpolasyon
    ḟ_i         = (f_i_cmd − f_i) / T_i        # birinci derece gecikme
    τ_thr       = B_thr · f

Ters dağıtım (kontrolcü tarafı) kapsam dışıdır; yalnızca `B_thr` ve
sözde-tersi için yardımcı fonksiyon sağlanır.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: İtki vermeyen (ölü bant ortası) tipik PWM değeri, mikrosaniye.
NEUTRAL_PWM = 1500.0


def allocation_matrix(positions, directions) -> np.ndarray:
    """B_thr (6×n): her sütun `[d_i ; r_i × d_i]`.

    Args:
        positions: (n, 3) itici konumları, gövde çerçevesi (m).
        directions: (n, 3) **birim** itki yönleri, gövde çerçevesi.

    Varsayım: itki tek eksenli ve itici gövdeye rijit bağlıdır; pervane
    dönme momenti (tork reaksiyonu) ve itici-itici/itici-gövde etkileşimi
    modellenmez.
    """
    p = np.atleast_2d(np.asarray(positions, dtype=float))
    d = np.atleast_2d(np.asarray(directions, dtype=float))
    if p.shape != d.shape or p.shape[1] != 3:
        raise ValueError(f"positions/directions (n,3) olmalı; {p.shape} ve {d.shape} geldi")
    n = p.shape[0]
    b = np.zeros((6, n))
    b[0:3, :] = d.T
    b[3:6, :] = np.cross(p, d).T
    return b


def pseudo_inverse(b_thr) -> np.ndarray:
    """B_thr'nin Moore-Penrose sözde-tersi (n×6).

    Ters dağıtım (kontrolcü tarafı) bu belgenin kapsamı dışındadır; bu yalnızca
    yardımcı bir fonksiyondur. İtici doyması ve ölü bant dikkate alınmaz, bu
    yüzden ürettiği `f` fiziksel olarak ulaşılamaz olabilir.
    """
    return np.linalg.pinv(np.asarray(b_thr, dtype=float))


def achievable_wrench(b_thr, tau) -> np.ndarray:
    """İstenen τ'nun itici kümesiyle gerçekten üretilebilen bileşeni.

    B_thr'nin görüntü uzayına izdüşüm: `B·B⁺·τ`. Aradaki fark, bu yerleşimle
    hiçbir komutla üretilemeyen bileşendir (ör. 8 iticili örnek araçta roll
    momenti sınırlıdır).
    """
    b = np.asarray(b_thr, dtype=float)
    return b @ (pseudo_inverse(b) @ np.asarray(tau, dtype=float))


# --------------------------------------------------------------------------- #
# İtki eğrisi
# --------------------------------------------------------------------------- #


@dataclass(frozen=True, eq=False)
class ThrustCurve:
    """PWM × voltaj -> itki tablosu, iki boyutlu lineer interpolasyonla.

    Attributes:
        voltage: (nv,) kesin artan batarya gerilimleri (V).
        pwm: (np,) kesin artan PWM değerleri (mikrosaniye).
        thrust: (nv, np) itki (N). `thrust[i, j]`, `voltage[i]` ve `pwm[j]` için.

    Varsayımlar:
        * Tablo dışında uç değerlere **kırpılır** (ekstrapolasyon yapılmaz);
          bu, ölçülmemiş bölgede uydurma itki üretmemek için bilinçli bir
          seçimdir. Kırpma sessizdir, tablonun komut aralığını kapsaması
          konfigürasyonun sorumluluğudur.
        * İtki yalnızca PWM ve gerilime bağlıdır: ilerleme hızının etkisi
          (advance ratio), pervane girdabı ve ivmelenme geçmişi yoktur.
        * Ölü bant tablonun içinde kodlanır (ölü bant aralığında sıfır itki).
    """

    voltage: np.ndarray
    pwm: np.ndarray
    thrust: np.ndarray

    def __post_init__(self) -> None:
        v = np.asarray(self.voltage, dtype=float).reshape(-1)
        p = np.asarray(self.pwm, dtype=float).reshape(-1)
        th = np.asarray(self.thrust, dtype=float)
        if th.shape != (len(v), len(p)):
            raise ValueError(f"thrust biçimi {th.shape}, beklenen ({len(v)}, {len(p)})")
        for name, arr in (("voltage", v), ("pwm", p)):
            if len(arr) < 1:
                raise ValueError(f"{name} boş olamaz")
            if len(arr) > 1 and np.any(np.diff(arr) <= 0):
                raise ValueError(f"{name} kesin artan olmalı")
        for name, arr in (("voltage", v), ("pwm", p), ("thrust", th)):
            arr.setflags(write=False)
            object.__setattr__(self, name, arr)

    @classmethod
    def from_spec(cls, spec) -> ThrustCurve:
        """`loader.load_thruster_spec` çıktısından kurar."""
        return cls(
            voltage=np.atleast_1d(spec["curve.voltage"].value),
            pwm=np.atleast_1d(spec["curve.pwm"].value),
            thrust=np.atleast_2d(spec["curve.thrust"].value),
        )

    def row_at(self, voltage: float) -> np.ndarray:
        """Verilen gerilim için PWM ekseninde itki satırı (np,)."""
        if len(self.voltage) == 1:
            return self.thrust[0]
        return np.array(
            [
                np.interp(float(voltage), self.voltage, self.thrust[:, j])
                for j in range(len(self.pwm))
            ]
        )

    def __call__(self, pwm, voltage: float) -> np.ndarray | float:
        """Komut edilen itki (N). `pwm` skaler ya da (n,) olabilir."""
        row = self.row_at(voltage)
        out = np.interp(np.asarray(pwm, dtype=float), self.pwm, row)
        return float(out) if np.ndim(out) == 0 else out


# --------------------------------------------------------------------------- #
# İtici kümesi
# --------------------------------------------------------------------------- #


@dataclass(frozen=True, eq=False)
class ThrusterBank:
    """n iticinin geometrisi, itki eğrisi ve gecikme zaman sabitleri.

    Attributes:
        b_thr: (6, n) itki dağıtım matrisi.
        curve: İtki eğrisi; None ise komutlar doğrudan newton kabul edilir.
        time_constant: (n,) birinci derece gecikme zaman sabitleri (s).
            Sıfır verilirse gecikme yoktur (komut anında uygulanır).
        names: İtici adları (log ve hata mesajları için).
    """

    b_thr: np.ndarray
    curve: ThrustCurve | None = None
    time_constant: np.ndarray = field(default_factory=lambda: np.zeros(0))
    names: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        b = np.asarray(self.b_thr, dtype=float)
        if b.ndim != 2 or b.shape[0] != 6:
            raise ValueError(f"b_thr (6, n) olmalı, {b.shape} geldi")
        tau = np.asarray(self.time_constant, dtype=float).reshape(-1)
        if tau.size == 0:
            tau = np.zeros(b.shape[1])
        elif tau.size == 1:
            tau = np.full(b.shape[1], float(tau[0]))
        if tau.size != b.shape[1]:
            raise ValueError(f"time_constant {tau.size} eleman, {b.shape[1]} itici var")
        if np.any(tau < 0):
            raise ValueError("zaman sabiti negatif olamaz")
        b.setflags(write=False)
        tau.setflags(write=False)
        object.__setattr__(self, "b_thr", b)
        object.__setattr__(self, "time_constant", tau)
        if not self.names:
            object.__setattr__(self, "names", tuple(f"t{i}" for i in range(b.shape[1])))

    @classmethod
    def from_vehicle(cls, vehicle) -> ThrusterBank:
        """`VehicleParams`tan kurar; itki eğrisi ve T araç dosyasından gelir."""
        model = vehicle.thruster_model
        curve = ThrustCurve.from_spec(model) if model is not None else None
        tau = np.zeros(vehicle.n_thrusters)
        if model is not None and "time_constant" in model:
            tau = np.full(vehicle.n_thrusters, model["time_constant"].as_float())
        return cls(
            b_thr=vehicle.b_thr,
            curve=curve,
            time_constant=tau,
            names=tuple(g.name for g in vehicle.thrusters),
        )

    @property
    def n(self) -> int:
        return int(self.b_thr.shape[1])

    def commanded_thrust(self, command, voltage: float) -> np.ndarray:
        """Komuttan (PWM ya da doğrudan N) hedef itkiyi verir (n,)."""
        cmd = np.atleast_1d(np.asarray(command, dtype=float))
        if cmd.size == 1:
            cmd = np.full(self.n, float(cmd[0]))
        if cmd.size != self.n:
            raise ValueError(f"komut {cmd.size} eleman, {self.n} itici var")
        if self.curve is None:
            return cmd
        return np.atleast_1d(self.curve(cmd, voltage))

    def wrench(self, f) -> np.ndarray:
        """τ_thr = B_thr · f."""
        return self.b_thr @ np.asarray(f, dtype=float).reshape(self.n)

    def lag_derivative(self, f, f_cmd) -> np.ndarray:
        """ḟ = (f_cmd − f) / T. T = 0 olan iticilerde komut anında uygulanır."""
        f = np.asarray(f, dtype=float).reshape(self.n)
        f_cmd = np.asarray(f_cmd, dtype=float).reshape(self.n)
        out = np.zeros(self.n)
        fast = self.time_constant <= 0.0
        slow = ~fast
        out[slow] = (f_cmd[slow] - f[slow]) / self.time_constant[slow]
        return out

    def settle(self, command, voltage: float) -> np.ndarray:
        """Gecikme sonrası kararlı itki (= komut edilen itki)."""
        return self.commanded_thrust(command, voltage)
