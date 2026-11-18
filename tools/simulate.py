#!/usr/bin/env python3
"""Simula uma torra completa (planta FOPDT + PID + feedforward) e grava um CSV
no mesmo formato do modo LOG do firmware.

Serve para: (1) verificar um perfil novo antes de gastar café; (2) testar as
ferramentas de análise (analyze_roast.py, batch_stats.py) sem o hardware.
A cor (matiz) é sintética e só ilustrativa. A simulação de referência da lógica
real do firmware (FSM em C++) é o teste nativo firmware/test/test_closed_loop.

    python tools/simulate.py --profile mtmt --plot
    python tools/simulate.py --profile htst --k 2.2 --tau 110 --theta 10 --seed 3
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

from roast_common import LOG_COLUMNS, Fopdt, Gains, bean_l_star, simulate_roast, tune

ROOT = Path(__file__).resolve().parent.parent


def synthetic_hue(bt: float) -> float:
    """Matiz aproximado: verde (~75°) até 150 °C, caindo até ~15° perto de 225 °C."""
    return float(np.clip(75.0 - max(bt - 150.0, 0.0) * 0.8, 12.0, 75.0))


def to_log_rows(profile: dict, res, t0_ms: int = 100000) -> list[dict]:
    rows = []
    dry_end = profile["dry_end_temp_c"]
    t_tp = min(profile["points"], key=lambda p: p[1])[0]  # DRY_END só depois do vale
    state = "DRYING"
    prev = None
    ror_hist: list[tuple[float, float]] = []
    for t, bt, sp, u in zip(res.t, res.bt, res.sp, res.u):
        event = ""
        if prev is None:
            event = "CHARGE"
        if state == "DRYING" and bt >= dry_end and t >= t_tp:
            state, event = "MAILLARD", "DRY_END"
        if res.fc_time is not None and t >= res.fc_time and state != "DEVELOPMENT":
            state, event = "DEVELOPMENT", "FC"
        if res.drop_time is not None and t >= res.drop_time:
            event = "DROP"
        ror_hist.append((t, bt))
        win = [p for p in ror_hist if p[0] > t - 30]
        ror = 60.0 * np.polyfit([p[0] for p in win], [p[1] for p in win], 1)[0] if len(win) >= 3 else 0.0
        hue = synthetic_hue(bt)
        dev = t - res.fc_time if res.fc_time is not None and t >= res.fc_time else 0.0
        rows.append({
            "t_ms": t0_ms + int(t * 1000), "state": "COOLING" if event == "DROP" else state,
            "bt": round(bt, 2), "sp": round(sp, 2), "ror": round(ror, 2), "heater": round(u, 1),
            "fan": profile["fan_roast_pct"], "hue": round(hue, 2), "sat": 0.5, "val": 0.4,
            "L": round(min(bean_l_star(bt), 55.0), 2), "a": 8.0, "b": 15.0, "cam_ok": 1, "pops": 0, "armed": 0,
            "snr": 1.0, "event": event, "drop": res.drop_reason if event == "DROP" else "",
            "roast_s": t, "dev_s": dev, "dtr": round(dev / t, 4) if t > 0 else 0.0,
            "fc_s": res.fc_time if res.fc_time is not None and t >= res.fc_time else -1,
            "fault": "NONE",
            "cam_n": 5, "cam_ntot": 6, "cam_vf": 0.9, "cam_link_ms": 200, "cam_bad": 0, "cam_rst": 0,
        })
        prev = t
    return rows


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default="mtmt")
    ap.add_argument("--k", type=float, default=2.6, help="ganho da planta simulada [°C/%%]")
    ap.add_argument("--tau", type=float, default=90.0)
    ap.add_argument("--theta", type=float, default=8.0)
    ap.add_argument("--model", nargs=3, type=float, metavar=("K", "TAU", "THETA"),
                    help="modelo usado pelo controlador (padrão: igual à planta)")
    ap.add_argument("--gains", nargs=3, type=float, metavar=("KP", "KI", "KD"),
                    help="ganhos do PID (padrão: SIMC do modelo)")
    ap.add_argument("--fc-temp", type=float, default=194.0,
                    help="BT em que o FC 'acontece' (190-198 °C nos ensaios; o fallback do perfil limita)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args(argv)

    profile = json.loads((ROOT / "profiles" / f"{args.profile.lower()}.json").read_text(encoding="utf-8"))
    plant = Fopdt(args.k, args.tau, args.theta)
    model = Fopdt(*args.model) if args.model else plant
    gains = Gains(*args.gains) if args.gains else tune(model, "simc")
    res = simulate_roast(profile, plant, model, gains, fc_temp=args.fc_temp, seed=args.seed)

    out = args.out or ROOT / "data" / f"sim_{profile['name'].lower()}_seed{args.seed}.csv"
    out.parent.mkdir(parents=True, exist_ok=True)
    rows = to_log_rows(profile, res)
    with out.open("w", newline="", encoding="utf-8") as fh:
        fh.write("# SIMULADO por tools/simulate.py (não são dados experimentais)\n")
        w = csv.DictWriter(fh, fieldnames=LOG_COLUMNS)
        w.writeheader()
        w.writerows(rows)

    print(f"perfil {profile['name']}: FC em {res.fc_time:.0f} s, DROP em {res.drop_time:.0f} s "
          f"({res.drop_reason}, BT {res.bt[-1]:.1f} °C, L* {bean_l_star(res.bt[-1]):.1f}), DTR = {res.dtr:.3f}")
    print(f"IAE = {res.iae:.0f} °C·s   |e| médio = {res.mean_abs_err:.2f} °C   |e| máx = {res.max_abs_err:.2f} °C")
    print(f"CSV salvo em {out}")
    if args.plot:
        from analyze_roast import plot_log
        from roast_common import load_log

        png = out.with_suffix(".png")
        plot_log(load_log(out), png, title=f"Simulação — {profile['name']}")
        print(f"gráfico salvo em {png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
