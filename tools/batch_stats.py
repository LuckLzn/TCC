#!/usr/bin/env python3
"""Fase 4: repetibilidade lote a lote e taxa de acerto da detecção de eventos.

Lê um CSV de anotações com uma linha por torra:

    arquivo,perfil,massa_verde_g,massa_torrada_g,fc_manual_s
    data/mtmt_lote1_20261110_0930.csv,MTMT,50.0,42.7,515
    ...

Para cada perfil calcula média (μ), desvio padrão (σ) e coeficiente de variação
(CV) de: perda de massa, cor final (H e L*), tempo até o FC, tempo total, DTR e
IAE. A detecção do FC é considerada correta quando foi acústica (não fallback)
e ficou a até --tol segundos da anotação manual.

    python tools/batch_stats.py anotacoes.csv --tol 15 --out resultados.md
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import pandas as pd

from analyze_roast import analyze
from roast_common import describe, load_log

METRICS = [
    ("mass_loss_pct", "Perda de massa [%]"),
    ("final_hue", "Matiz final H [°]"),
    ("final_L", "L* final"),
    ("l_verde", "L* do grão verde (referência da câmera)"),
    ("u_preaq_pct", "Potência no fim do pré-aquecimento [%]"),
    ("k_vazio", "K da câmara vazia [°C/%] (controle da vazão)"),
    ("preaq_overshoot_c", "Overshoot do pré-aquecimento [°C]"),
    ("preaq_estavel_s", "BT estável antes da carga [s]"),
    ("u_maillard_pct", "Potência média na Maillard [%]"),
    ("fc_time_s", "Tempo até o FC [s]"),
    ("drop_time_s", "Tempo total [s]"),
    ("dtr", "DTR"),
    ("tp_time_s", "Turning point [s]"),
    ("tp_bt_c", "BT no turning point [°C]"),
    ("fc_bt_c", "BT no FC [°C]"),
    ("drop_bt_c", "BT no DROP [°C]"),
    # IAE como em Fenz (2024): por fase e da torra inteira, e normalizado pela duração.
    ("iae_seca_c_s", "IAE secagem [°C·s]"),
    ("iae_piro_c_s", "IAE pirólise [°C·s]"),
    ("iae_torra_c_s", "IAE torra [°C·s]"),
    ("miae_c", "MIAE (IAE/tempo) [°C]"),
    ("iae_c_s", "IAE após 60 s [°C·s]"),
    ("mean_abs_err_c", "Erro absoluto médio após 60 s [°C]"),
]


def _num(v) -> float | None:
    """Célula vazia (NaN) vira None."""
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return None if math.isnan(f) else f


def summarize(ann: pd.DataFrame, base: Path, tol_s: float) -> tuple[pd.DataFrame, pd.DataFrame]:
    per_roast = []
    for _, a in ann.iterrows():
        path = Path(a["arquivo"])
        if not path.is_absolute() and not path.exists():
            path = base / path  # relativo à pasta do arquivo de anotações
        r = analyze(load_log(path), mass_in=_num(a.get("massa_verde_g")),
                    mass_out=_num(a.get("massa_torrada_g")), fc_manual_s=_num(a.get("fc_manual_s")))
        r["arquivo"] = path.name
        r["perfil"] = a["perfil"]
        fc_ok = (r.get("fc_source") == "acustico" and r.get("fc_error_s") is not None
                 and abs(r["fc_error_s"]) <= tol_s)
        r["fc_detect_ok"] = bool(fc_ok)
        per_roast.append(r)
    roasts = pd.DataFrame(per_roast)

    stats = []
    for prof, grp in roasts.groupby("perfil", sort=False):
        for key, label in METRICS:
            if key not in grp:
                continue
            d = describe([float(x) if x is not None else math.nan for x in grp[key]])
            stats.append({"perfil": prof, "metrica": label, **d})
        stats.append({"perfil": prof, "metrica": "Acerto na detecção do FC [%]",
                      "n": int(len(grp)), "mean": 100.0 * grp["fc_detect_ok"].mean(),
                      "std": math.nan, "cv_pct": math.nan})
        stats.append({"perfil": prof, "metrica": "Corte por cor [%]",
                      "n": int(len(grp)), "mean": 100.0 * (grp["drop_reason"] == "COLOR").mean(),
                      "std": math.nan, "cv_pct": math.nan})
    return roasts, pd.DataFrame(stats)


def to_markdown(stats: pd.DataFrame) -> str:
    lines = ["| Perfil | Métrica | n | μ | σ | CV [%] |", "|---|---|---|---|---|---|"]
    for _, s in stats.iterrows():
        f = lambda v: "—" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.3f}"
        lines.append(f"| {s['perfil']} | {s['metrica']} | {s['n']} | {f(s['mean'])} | {f(s['std'])} | {f(s['cv_pct'])} |")
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("anotacoes", type=Path)
    ap.add_argument("--tol", type=float, default=15.0, help="tolerância da detecção do FC [s]")
    ap.add_argument("--out", type=Path, help="tabela em Markdown (padrão: <anotacoes>_estatistica.md)")
    args = ap.parse_args(argv)

    ann = pd.read_csv(args.anotacoes)
    roasts, stats = summarize(ann, args.anotacoes.resolve().parent, args.tol)
    md = to_markdown(stats)
    print(md)
    out = args.out or args.anotacoes.with_name(args.anotacoes.stem + "_estatistica.md")
    out.write_text(md, encoding="utf-8")
    roasts.to_csv(out.with_suffix(".lotes.csv"), index=False)
    print(f"tabela salva em {out} e detalhes por lote em {out.with_suffix('.lotes.csv')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
