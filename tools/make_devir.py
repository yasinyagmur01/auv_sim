"""Tek dosyalık devir belgesi üretir: `DEVIR.md`.

Yeni bir sohbete **yalnızca bu dosyayı** vermek yeterli olmalı. Bu yüzden
içeriğin tamamı tek dosyada toplanır: durum ve mimari (`docs/HANDOVER.md`),
ölçülmüş doğrulama sonuçları (`docs/VALIDATION.md`) ve tasarım kararları
(`docs/DECISIONS.md`). Kaynak dosyalar yerinde kalır; bu betik onları
birleştirir, böylece tek dosya elle güncellenmek zorunda kalmaz.

Kullanım:
    python tools/make_devir.py                  # DEVIR.md üret
    python tools/make_devir.py --check          # güncel mi, üretmeden bak
"""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
OUT = REPO_ROOT / "DEVIR.md"

#: (başlık, dosya, bölümün girişinde ne yazsın)
PARTS = (
    (
        "Bölüm A — Durum, mimari, sıradaki iş",
        REPO_ROOT / "docs" / "HANDOVER.md",
        "Projenin o anki durumu: ne yapıldı, nasıl çalışıyor, ne kaldı.",
    ),
    (
        "Bölüm B — Doğrulama sonuçları (ölçülmüş)",
        REPO_ROOT / "docs" / "VALIDATION.md",
        "`python -m uwsim.verify.report` ile üretilen rapor. Buradaki her "
        "sayı o koşuda gerçekten ölçülmüştür.",
    ),
    (
        "Bölüm B2 — Donanım hazırlık planı",
        REPO_ROOT / "docs" / "DONANIM_HAZIRLIK.md",
        "Tezgah ve havuz ölçüm planı: her `YER TUTUCU` değeri hangi ölçümle "
        "değişir, hangi sırayla.",
    ),
    (
        "Bölüm C — Tasarım kararları",
        REPO_ROOT / "docs" / "DECISIONS.md",
        "Neden böyle yapıldığının numaralı kaydı. Bir kararı değiştirmeden "
        "önce gerekçesini burada oku.",
    ),
)

HEADER = """\
# uwsim — devir belgesi (tek dosya)

> **Yeni bir sohbete bu dosyayı ver.** İçinde projenin durumu, mimarisi,
> ölçülmüş doğrulama sonuçları ve bütün tasarım kararları var. Başka bir
> dosyayı okumadan devam edilebilir.
>
> Bu dosya **üretilir**: `python tools/make_devir.py`. Elle düzenleme;
> değişiklik `docs/HANDOVER.md`, `docs/VALIDATION.md` ya da
> `docs/DECISIONS.md` dosyalarına yapılır.

Proje kökü: `{root}`

{counts}

---

## İçindekiler

{toc}

---

"""


def _anchor(title: str) -> str:
    """GitHub'ın başlık çapası kuralı: küçük harfe çevir, noktalama işaretlerini
    at (harf, rakam, boşluk, tire, alt çizgi kalır), boşlukları tireye çevir.

    Elle uydurulmuş bir çapa bağlantıyı sessizce kırar; kuralı birebir
    uygulamak tek güvenli yol.
    """
    kept = [c for c in title.lower() if c.isalnum() or c in " -_"]
    return "".join(kept).replace(" ", "-")


def _demote(text: str, by: int = 1) -> str:
    """Markdown başlıklarını `by` seviye aşağı iter.

    Birleştirilen her dosyanın kendi `#` başlığı var; tek dosyada bunlar
    alt bölüm olmalı, yoksa içindekiler bozulur.
    """
    out = []
    in_fence = False
    for line in text.split("\n"):
        stripped = line.lstrip()
        if stripped.startswith("```"):
            in_fence = not in_fence
        if not in_fence and stripped.startswith("#"):
            hashes = len(stripped) - len(stripped.lstrip("#"))
            line = "#" * min(hashes + by, 6) + stripped[hashes:]
        out.append(line)
    return "\n".join(out)


def build() -> str:
    missing = [p for _, p, _ in PARTS if not p.exists()]
    if missing:
        raise SystemExit(
            "eksik kaynak: "
            + ", ".join(str(p.relative_to(REPO_ROOT)) for p in missing)
            + "\n`docs/VALIDATION.md` yoksa önce `python -m uwsim.verify.report` koş."
        )

    bodies = []
    toc = []
    for title, path, intro in PARTS:
        toc.append(f"- [{title}](#{_anchor(title)}) — {intro}")
        bodies.append(
            f"## {title}\n\n"
            f"> Kaynak: `{path.relative_to(REPO_ROOT).as_posix()}`\n\n"
            + _demote(path.read_text(encoding="utf-8").strip(), by=2)
        )

    counts = _counts()
    return (
        HEADER.format(root=REPO_ROOT, counts=counts, toc="\n".join(toc))
        + "\n\n---\n\n".join(bodies)
        + "\n"
    )


def _counts() -> str:
    """Kaç test, kaç karar, kaç satır kod — tek bakışta ölçek."""
    try:
        n_tests = sum(
            1
            for p in (REPO_ROOT / "tests").glob("test_*.py")
            for line in p.read_text(encoding="utf-8").split("\n")
            if line.startswith("def test_")
        )
    except OSError:
        n_tests = 0
    import re

    decisions = REPO_ROOT / "docs" / "DECISIONS.md"
    n_dec = 0
    if decisions.exists():
        found = [
            int(m.group(1))
            for m in re.finditer(r"^(\d+)\. \*\*", decisions.read_text(encoding="utf-8"), re.M)
        ]
        n_dec = max(found) if found else 0
    code = sum(
        len(p.read_text(encoding="utf-8").split("\n"))
        for folder in ("uwsim", "tools", "examples")
        for p in (REPO_ROOT / folder).rglob("*.py")
    )
    return (
        f"- {n_tests} test fonksiyonu ({n_dec} tasarım kararı, "
        f"~{code} satır kod). Parametreli testler birden çok koşu ürettiği\n"
        f"  için `pytest` daha yüksek bir sayı bildirir.\n"
        f"- Üretildiği an: `python tools/make_devir.py`"
    )


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="üretmeden güncel mi bak")
    args = ap.parse_args(argv)

    text = build()
    if args.check:
        if not OUT.exists():
            print("DEVIR.md yok")
            return 1
        current = OUT.read_text(encoding="utf-8")
        same = hashlib.sha256(current.encode()).hexdigest() == (
            hashlib.sha256(text.encode()).hexdigest()
        )
        print("güncel" if same else "GÜNCEL DEĞİL — `python tools/make_devir.py` koş")
        return 0 if same else 1

    OUT.write_text(text, encoding="utf-8")
    words = len(text.split())
    print(f"yazıldı: {OUT}")
    print(f"  {len(text)} karakter, ~{words} kelime, {len(text.splitlines())} satır")
    return 0


if __name__ == "__main__":
    sys.exit(main())
