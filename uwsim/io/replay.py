"""Görev koşusunu görsel ikizin oynatacağı sözlüğe çevirir.

Görüntüleyici **fizik hesaplamaz**: buradaki her sayı koşunun kendi
kaydından gelir. Kanal değerleri interpole edilmez (`Channel.at`,
sıfır mertebeden tutma); kareler arası yumuşatma yalnızca ekrandadır.
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any

import numpy as np

from uwsim import SOURCE_TAG

_ROOT = Path(__file__).resolve().parents[2]
TEMPLATE = _ROOT / "viewer" / "index.html"
BUNDLE = _ROOT / "viewer" / "ikiz.bundle.js"


def _rows(values, digits: int = 3) -> list:
    """JSON'a hazır, yuvarlanmış liste; NaN/inf `null` olur (JSON'da yoklar)."""
    array = np.round(np.asarray(values, dtype=float), digits)
    return np.where(np.isfinite(array), array.astype(object), None).tolist()


def replay_from_run(run, label: str, *, max_altitude: float | None = None) -> dict[str, Any]:
    """`MissionRun` -> oynatma sözlüğü.

    Args:
        run: `run_mission` sonucu.
        label: Ekranda koşunun adı.
        max_altitude: Kamera hız kilidinin irtifa sınırı (m); verilirse
            ekran kilidin mümkün olduğu irtifayı işaretler.
    """
    from uwsim.mission.scoring import ARRIVAL_RADIUS, SCORE_ITEMS
    from uwsim.params.loader import load_env, load_vehicle

    sim = run.result.sim
    channels = run.result.channels
    t = np.asarray(sim.t, dtype=float)

    def at(name: str, width: int):
        channel = channels.get(name)
        return np.full((t.size, width), np.nan) if channel is None else channel.at(t)

    env = load_env(run.setup.env)
    vehicle = load_vehicle(run.setup.vehicle, env)
    geometry = run.guidance.field_geometry
    phases = [str(phase) for phase in run.guidance.plan]
    card = run.card
    return {
        "source": SOURCE_TAG,
        "label": str(label),
        "seed": int(run.setup.seed),
        "t": _rows(t),
        "p": _rows(sim.p_n),
        "q": _rows(sim.q, 5),
        "v": _rows(np.linalg.norm(sim.nu[:, 0:3], axis=1)),
        "thrust": _rows(sim.f_thr, 2),
        "nav": _rows(at("nav.p_n", 3)),
        "sigma": _rows(at("nav.sigma_p", 3), 2),
        "phase": at("mission.phase", 1)[:, 0].astype(int).tolist(),
        "phases": phases,
        "events": [
            {"t": round(r.t, 2), "to": str(r.to), "reason": r.reason}
            for r in run.guidance.fsm.history
        ],
        "thrusters": [
            {"name": g.name, "p": _rows(g.position), "d": _rows(g.direction)}
            for g in vehicle.thrusters
        ],
        "field": {
            "bottom": float(geometry.bottom_depth),
            "bounds": [float(b) for b in geometry.bounds],
            "arrival": _rows(geometry.arrival),
            "arrival_radius": ARRIVAL_RADIUS,
            "object_square": run.guidance.object_square,
            "squares": [
                {"name": s.name, "center": _rows(s.center), "corners": _rows(s.corners())}
                for s in geometry.squares
            ],
        },
        "score": {
            "gp": card.gp,
            "sp": round(card.sp, 1),
            "t_finish": card.t_finish,
            "abort": card.abort_reason,
            "items": [
                {
                    "text": item.description,
                    "points": item.points,
                    "ok": bool(card.earned.get(item.key, False)),
                    "t": _item_time(card, item.key),
                }
                for item in SCORE_ITEMS
            ],
        },
        "max_altitude": max_altitude,
    }


def _item_time(card, key: str) -> float | None:
    """Puan kaleminin kazanıldığı an; ekran puanı o anda yakar."""
    name = "tespit_t" if key.startswith("tespit") else f"{key}_t"
    value = card.detail.get(name)
    return None if value is None else round(float(value), 2)


def write_viewer(replays: list[dict[str, Any]], path: str | Path) -> Path:
    """Tek dosyalık, internetsiz açılan görüntüleyici yazar.

    Kütüphane ve veri dosyanın içindedir: çift tıklamayla açılır ve
    sunucu ya da Python kurulu olmayan bir ekip üyesine gönderilebilir.
    """
    if not replays:
        raise ValueError("en az bir koşu gerekir")
    for replay in replays:
        if replay.get("source") != SOURCE_TAG:
            raise ValueError("koşu `source: sim` etiketi taşımıyor (şartname 7.3.2.3)")
    # `</` betik etiketini erken kapatabilir; JSON'da `<\/` eşdeğerdir.
    data = json.dumps(replays, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
    parts = {
        "VERI": data.replace("</", "<\\/"),
        "KOD": BUNDLE.read_text(encoding="utf-8").replace("</script", "<\\/script"),
    }
    html = re.sub(
        r"/\*(VERI|KOD)\*/", lambda m: parts[m.group(1)], TEMPLATE.read_text(encoding="utf-8")
    )
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(html, encoding="utf-8")
    return path
