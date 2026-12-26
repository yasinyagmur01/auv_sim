"""Bağlı kablo (umbilical): durağan hâl topaklanmış kütle zinciri (M12).

**Neden en büyük bozucu.** HANDOVER §6 kabloyu "muhtemelen en büyük
bozucu" diye işaretliyor ve SIM_SPEC 8.3'ün bozucu listesinde kablo
**hiç yok** -- belgelenmiş bir şartname boşluğu. Şartname ≥50 m bağlı
kablo zorunlu kılıyor (otonomi sırasında yalnızca telemetri taşısa bile
suyun içinde ve akıntıda duruyor).

**Yöntem: durağan kuvvet dengesi, analitik katenere *oturtma* değil.**
Zincir `n` elemana ayrılır; her elemanın ağırlığı, kaldırması ve
sürüklemesi vardır. Gerilim özyinelemesi

    `T_{i+1} = T_i − f_i`

ile uçtan uca yürütülür (`f_i` elemana etkiyen dış kuvvet) ve düğüm
konumları gerilim yönünden çıkar. İki bilinmeyen (`T_0` vektörü) iki
uç nokta kısıtıyla çözülür. Sonuç **ayrık** zincirin gerçek dengesidir;
sürekli katener çözümü onun `n → ∞` limitidir. T39 bu yakınsamayı
ölçer -- yani test döngüsel değil: katener çözümü kuruluma hiç
girmiyor, yalnızca karşılaştırmada çıkıyor.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

#: Çözücünün varsayılan eleman sayısı.
DEFAULT_ELEMENTS = 40
#: Newton çözücüsünün varsayılan tolerans ve adım sınırı.
DEFAULT_TOL = 1e-10
DEFAULT_MAX_ITER = 200


@dataclass(frozen=True)
class CableParams:
    """Kablo özellikleri.

    Args:
        length: Toplam kablo boyu (m). Şartname: ≥ 50 m.
        diameter: Dış çap (m) -- sürükleme alanı için. Varsayılan
            **0.0076**: Blue Robotics Fathom ROV Tether'in ölçülen
            çapı (Khanmeh ve ark., *Sci Data* 2025;13:35). Eski 0.008
            yuvarlanmış bir tahmindi.
        mass_per_length: Havadaki birim boy kütlesi (kg/m).
        cd_normal: Eksene **dik** akışta sürükleme katsayısı. Düz
            silindir için 1.2; **titreşim (strumming) altında 3.5'e
            kadar çıkar** (MIT OCW 2.154, Ders 14). Tek bir 1.2 değeri
            en iyi hâli varsayar: kablo akışa enine yatarsa kuvvet
            0,5 m/s'de 3,2 N'dan 61,5 N'a, strumming'le 179 N'a çıkıyor
            (`docs/ARASTIRMA_FAZ1.md` §8.6). Taramayı koşan taraf
            bu alanı 1.2-3.5 arasında süpürmelidir.
        bending_stiffness: Eğilme rijitliği EI (N·m²). Fathom için
            **0.54** (ölçülmüş, aynı kaynak). Zincir çözücüsü ipi
            moment taşımaz kabul eder, yani bu değeri **kullanmaz**;
            burada durmasının gerekçesi kablo şeklinin ondan
            bağımsız kestirilemeyeceğidir (araştırma eksik #16) ve
            değeri olmayan bir alan yazmamaktır.
            shortcut: zincir çözücüsü eğilmeyi ihmal ediyor (ip
            modeli); kısa ve gergin bölümde eğilme baskın olursa
            (L < ~20·√(EI/w)) çözücü elemanlara moment taşıtacak
            biçimde yükseltilmeli.
        axial_stiffness: Eksenel rijitlik EA (N). Fathom için
            **4.3e4** (aynı kaynak). Çözücü boyu sabit kabul eder
            (uzamaz); 7 N mertebesindeki gerilimde uzama 7/4.3e4 ≈
            %0,016, yani ihmal doğrudur ve sayı o ihmali
            **ölçülebilir** kılar.
        rho: Su yoğunluğu (kg/m³) -- kaldırma ve sürükleme için.
        g: Yerçekimi (m/s²).

    `submerged_weight_per_length` negatifse kablo **yüzücüdür** ve
    zincir yukarı doğru kavislenir; çözücü bu durumu da kaldırır ama
    testler nötr-ağır kabloyla yapıldı.
    """

    length: float = 50.0
    diameter: float = 0.0076
    mass_per_length: float = 0.09
    cd_normal: float = 1.2
    bending_stiffness: float = 0.54
    axial_stiffness: float = 4.3e4
    rho: float = 1025.0
    g: float = 9.81

    def __post_init__(self) -> None:
        if self.length <= 0.0:
            raise ValueError("kablo boyu pozitif olmalı")
        if self.diameter <= 0.0:
            raise ValueError("çap pozitif olmalı")

    @property
    def area_per_length(self) -> float:
        """Birim boyda sürükleme alanı (m²/m) = çap."""
        return float(self.diameter)

    @property
    def volume_per_length(self) -> float:
        """Birim boyda hacim (m³/m)."""
        return math.pi * (0.5 * float(self.diameter)) ** 2

    @property
    def submerged_weight_per_length(self) -> float:
        """Birim boyda **batmış** ağırlık (N/m): ağırlık − kaldırma.

        Katener çözümünde kullanılan `w` budur, havadaki ağırlık değil.
        Bunu karıştırmak kablo ağırlığını 2–3 kat büyük gösterir.
        """
        weight = float(self.mass_per_length) * float(self.g)
        buoyancy = float(self.rho) * float(self.g) * self.volume_per_length
        return weight - buoyancy


@dataclass
class CableShape:
    """Çözülmüş zincir biçimi."""

    nodes: np.ndarray  # (n+1, 3) NED
    tension_top: np.ndarray  # (3,) aracın üzerine etkiyen gerilim (N)
    #: (3,) `anchor` ucundaki (yüzey ucu / şamandıra) gerilim vektörü,
    #: kablonun o uca **uyguladığı** kuvvet. Şamandıra sınır koşulu
    #: bununla kurulur: yüzeyde yüzen bir şamandıra için bu kuvvet,
    #: şamandıraya etkiyen akıntı ve rüzgâr sürüklemesini dengelemek
    #: zorundadır (`uwsim.sensors.buoy.buoy_offset`). Eski model yüzey
    #: ucunu sabit kabul ediyordu, yani şamandıranın serbest olduğunu
    #: hiç görmüyordu (araştırma eksik #12).
    tension_base: np.ndarray
    residual: float
    iterations: int
    converged: bool

    @property
    def n_elements(self) -> int:
        return self.nodes.shape[0] - 1

    @property
    def span(self) -> float:
        """Uçlar arası yatay mesafe (m)."""
        return float(np.linalg.norm(self.nodes[-1, 0:2] - self.nodes[0, 0:2]))

    @property
    def sag(self) -> float:
        """En derin noktanın uçlardan sarkması (m)."""
        return float(self.nodes[:, 2].max() - max(self.nodes[0, 2], self.nodes[-1, 2]))


def _chain_from_tension(
    params: CableParams,
    anchor: np.ndarray,
    t0: np.ndarray,
    n: int,
    current: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Verilen taban gerilimiyle zinciri yürütür.

    Her eleman için gerilim yönü elemanın yönünü verir (ip momenti
    taşımaz, bu yüzden gerilim eksene teğettir). Dış kuvvet eklenerek
    sonraki elemanın gerilimi bulunur.

    Returns:
        `(düğümler, uç gerilimi)`.
    """
    seg = float(params.length) / n
    w = params.submerged_weight_per_length * seg
    drag_coef = 0.5 * params.rho * params.cd_normal * params.area_per_length * seg

    # Sade sayılarla yazıldı: 3 bileşenli numpy vektörleri bu döngüde
    # şamandıralı görev koşusunun %28'ini harcıyordu.
    x, y, z = (float(c) for c in anchor)
    tx, ty, tz = (float(c) for c in t0)
    cx, cy, cz = (float(c) for c in current)
    flows = bool(cx or cy or cz)
    nodes = [(x, y, z)]
    for _ in range(n):
        norm = math.sqrt(tx * tx + ty * ty + tz * tz)
        if norm < 1e-12:
            # Gerilimi sıfır olan bir eleman yön taşımaz; bu, çözümün
            # fiziksel olmadığı anlamına gelir (kablo gevşek). Yön
            # uydurmak yerine aşağı bakan bir birim seçilir ve artık
            # büyük kalır, böylece çözücü bu bölgeden kaçar.
            dx, dy, dz = 0.0, 0.0, 1.0
        else:
            dx, dy, dz = tx / norm, ty / norm, tz / norm
        x, y, z = x + seg * dx, y + seg * dy, z + seg * dz
        nodes.append((x, y, z))

        # Elemana etkiyen dış kuvvet: batmış ağırlık (+z aşağı) ve
        # akıntı sürüklemesi. Sürükleme yalnızca **dik** bileşene
        # uygulanır: teğetsel sürükleme silindirde ~%2 ve ihmal edildi.
        tz -= w
        if flows:
            along = cx * dx + cy * dy + cz * dz
            vx, vy, vz = cx - dx * along, cy - dy * along, cz - dz * along
            k = drag_coef * math.sqrt(vx * vx + vy * vy + vz * vz)
            tx, ty, tz = tx - k * vx, ty - k * vy, tz - k * vz
    return np.array(nodes), np.array([tx, ty, tz])


def solve_static(
    params: CableParams,
    anchor,
    attach,
    current=(0.0, 0.0, 0.0),
    n_elements: int = DEFAULT_ELEMENTS,
    tol: float = DEFAULT_TOL,
    max_iter: int = DEFAULT_MAX_ITER,
) -> CableShape:
    """Durağan hâl zincir biçimi; iki uç nokta sabit.

    Bilinmeyen taban gerilimi `T_0` (3 bileşen) ve kısıt uç noktanın
    `attach` olması (3 denklem). Düzlem dışı bileşen akıntı yoksa
    kendiliğinden sıfır kalır.

    Çözüm Newton yöntemiyle, Jacobi sayısal farkla. Kablo boyu uçlar
    arası mesafeden kısaysa çözüm **yok** ve bu hata olarak bildirilir:
    gevşek bir kabloyu gergin gibi çözmek sessizce yanlış bir gerilim
    üretirdi.
    """
    anchor = np.asarray(anchor, dtype=float).reshape(3)
    attach = np.asarray(attach, dtype=float).reshape(3)
    current = np.asarray(current, dtype=float).reshape(3)
    distance = float(np.linalg.norm(attach - anchor))
    if distance > params.length:
        raise ValueError(
            f"uçlar arası mesafe {distance:.2f} m, kablo boyu {params.length:.2f} m: "
            f"kablo yetmiyor. Gergin bir çözüm yok."
        )
    if n_elements < 2:
        raise ValueError("en az 2 eleman gerekli")

    def residual_of(t0: np.ndarray) -> np.ndarray:
        nodes, _ = _chain_from_tension(params, anchor, t0, n_elements, current)
        return nodes[-1] - attach

    # Başlangıç tahmini: düz çizgi gerilimi + kablo ağırlığı mertebesi.
    total_weight = abs(params.submerged_weight_per_length) * params.length
    direction = (attach - anchor) / max(distance, 1e-9)
    guess = direction * max(total_weight, 1.0) - np.array([0.0, 0.0, 0.5 * total_weight])

    t0 = guess.copy()
    residual = residual_of(t0)
    iterations = 0
    for step_index in range(1, max_iter + 1):
        iterations = step_index
        norm = float(np.linalg.norm(residual))
        if norm < tol:
            break
        scale = max(1e-6, 1e-6 * float(np.linalg.norm(t0)))
        jac = np.empty((3, 3), dtype=float)
        for j in range(3):
            step = np.zeros(3)
            step[j] = scale
            jac[:, j] = (residual_of(t0 + step) - residual) / scale
        try:
            delta = np.linalg.solve(jac, -residual)
        except np.linalg.LinAlgError:
            delta = -np.linalg.pinv(jac) @ residual
        # Adım sınırlama: Newton büyük adımda zinciri ters çevirebilir.
        limit = 0.5 * max(total_weight, 1.0)
        length = float(np.linalg.norm(delta))
        if length > limit:
            delta *= limit / length
        t0 = t0 + delta
        residual = residual_of(t0)

    nodes, tension_end = _chain_from_tension(params, anchor, t0, n_elements, current)
    final = float(np.linalg.norm(nodes[-1] - attach))
    return CableShape(
        nodes=nodes,
        # Taban gerilimi `t0`, anchor düğümünden attach'e doğru bakar;
        # kablonun anchor'a uyguladığı kuvvet tam olarak budur (araç
        # ucunda işaret ters, bkz. `tension_top`).
        tension_base=t0.copy(),
        # Aracın üzerine etkiyen kuvvet, kablonun araçtan **çektiği**
        # gerilimdir: uç gerilimi işaretiyle.
        tension_top=-tension_end,
        residual=final,
        iterations=iterations,
        converged=final < max(tol * 1e3, 1e-6),
    )


def catenary_analytic(length: float, span: float, weight_per_length: float = 1.0):
    """Eşit yükseklikteki iki uç arasında sürekli katener.

    `y(x) = a·cosh(x/a)`; `a = H/w` yatay gerilim bölü birim ağırlık.
    `a` kablo boyu kısıtından çözülür:

        `L = 2a·sinh(span/(2a))`

    Returns:
        `(a, sag, shape)`; `shape(x)` uçlardan ölçülen **sarkma** (m),
        `x ∈ [−span/2, +span/2]`.

    Bu fonksiyon yalnızca **karşılaştırma** içindir; çözücü onu hiç
    kullanmaz, yoksa T39 döngüsel olurdu.
    """
    length = float(length)
    span = float(span)
    if length <= span:
        raise ValueError(f"kablo boyu {length} m, açıklık {span} m'den büyük olmalı")

    # L = 2a sinh(span/2a); a için tek değişkenli, monoton denklem.
    def residual(a: float) -> float:
        return 2.0 * a * math.sinh(span / (2.0 * a)) - length

    low, high = span / 1e6, span * 1e6
    for _ in range(300):
        mid = 0.5 * (low + high)
        if residual(mid) > 0.0:
            low = mid
        else:
            high = mid
    a = 0.5 * (low + high)
    sag = a * (math.cosh(span / (2.0 * a)) - 1.0)

    def shape(x):
        x = np.asarray(x, dtype=float)
        return a * (np.cosh(span / (2.0 * a)) - np.cosh(x / a))

    return a, sag, shape


@dataclass
class CableForce:
    """Kablo gerilimini `τ_ext` olarak uygulayan kuvvet kaynağı.

    `ForceSource` protokolüne uyar, yani `uwsim` içinde **tek satır
    değiştirmeden** takılır (`tests/test_extensibility.py`'nin koruduğu
    sözleşme). Toplu yol (`physics/batch.py`) bu kaynağı tanımaz ve
    **reddeder** -- sessizce düşürmek yerine (karar 165).

    Durağan çözüm her çağrıda yeniden yapılmaz: araç `resolve_every`
    metreden fazla hareket ettiğinde yenilenir. Dinamik kablo (dalga,
    salınım) modellenmiyor; bu bir **durağan** modeldir ve sınırı
    böyle yazılır.
    """

    params: CableParams
    anchor: np.ndarray
    attachment_b: np.ndarray = None  # type: ignore[assignment]
    n_elements: int = DEFAULT_ELEMENTS
    resolve_every: float = 0.25
    name: str = "cable"

    def __post_init__(self) -> None:
        self.anchor = np.asarray(self.anchor, dtype=float).reshape(3)
        self.attachment_b = (
            np.zeros(3)
            if self.attachment_b is None
            else np.asarray(self.attachment_b, dtype=float).reshape(3)
        )
        self._last_p: np.ndarray | None = None
        self._last_shape: CableShape | None = None

    def shape_at(self, p_n, current) -> CableShape:
        """O konum için zincir biçimi; gerekiyorsa yeniden çözülür."""
        p = np.asarray(p_n, dtype=float).reshape(3)
        if (
            self._last_shape is not None
            and self._last_p is not None
            and float(np.linalg.norm(p - self._last_p)) < self.resolve_every
        ):
            return self._last_shape
        shape = solve_static(
            self.params, self.anchor, p, current=current, n_elements=self.n_elements
        )
        self._last_p = p.copy()
        self._last_shape = shape
        return shape

    def wrench(self, t: float, state, vehicle, env) -> np.ndarray:
        """Gövde çerçevesinde kablo kuvveti ve momenti."""
        from uwsim.core.frames import cross3
        from uwsim.environment.current import current_at

        current = current_at(env, t, state.depth)
        attach_n = state.p_n + state.rotation @ self.attachment_b
        shape = self.shape_at(attach_n, current)
        force_b = state.rotation.T @ shape.tension_top
        out = np.zeros(6)
        out[0:3] = force_b
        out[3:6] = cross3(self.attachment_b, force_b)
        return out
