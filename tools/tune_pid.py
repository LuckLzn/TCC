#!/usr/bin/env python3
"""Fase 1/2: calcula os ganhos do PID a partir do FOPDT e compara os métodos por simulação.

Métodos: Ziegler-Nichols (curva de reação, PI e PID), Cohen-Coon (PI e PID) e
SIMC de Skogestad (PI). Cada conjunto de ganhos é testado numa torra simulada
(planta FOPDT + feedforward, igual ao firmware) e comparado pelo IAE (eq. 7),
erro absoluto médio (RNF-01) e erro máximo.

    python tools/tune_pid.py --k 2.6 --tau 90 --theta 8 --profile mtmt
    python tools/tune_pid.py --from-json data/degrau60_..._fopdt.json --plot
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from roast_common import METHODS, Fopdt, simulate_roast, tune

ROOT = Path(__file__).resolve().parent.parent


def load_profile(name: str) -> dict:
    return json.loads((ROOT / "profiles" / f"{name.lower()}.json").read_text(encoding="utf-8"))


def compare(model: Fopdt, profile: dict, plant: Fopdt | None = None, use_ff: bool = True,
            noise_c: float = 0.25):
    plant = plant or model
    rows = []
    for m in METHODS:
        g = tune(model, m)
        r = simulate_roast(profile, plant, model, g, use_ff=use_ff, noise_c=noise_c)
        rows.append((m, g, r))
    return rows


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--k", type=float)
    ap.add_argument("--tau", type=float)
    ap.add_argument("--theta", type=float)
    ap.add_argument("--tamb", type=float, default=25.0)
    ap.add_argument("--from-json", type=Path, help="saída do identify_fopdt.py")
    ap.add_argument("--profile", default="mtmt")
    ap.add_argument("--no-ff", action="store_true", help="simula sem feedforward")
    ap.add_argument("--mismatch", type=float, default=0.0,
                    help="erro relativo do modelo (ex.: 0.2 = planta 20%% mais lenta e fraca)")
    ap.add_argument("--noise", type=float, default=0.25, help="ruído da medição [°C] (0 = ideal)")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args(argv)

    if args.from_json:
        d = json.loads(args.from_json.read_text(encoding="utf-8"))["least_squares"]
        model = Fopdt(d["k"], d["tau"], d["theta"], d.get("t_amb", args.tamb))
    elif None not in (args.k, args.tau, args.theta):
        model = Fopdt(args.k, args.tau, args.theta, args.tamb)
    else:
        ap.error("informe --k --tau --theta ou --from-json")

    plant = model
    if args.mismatch:
        f = args.mismatch
        plant = Fopdt(model.k * (1 - f), model.tau * (1 + f), model.theta * (1 + f), model.t_amb)

    profile = load_profile(args.profile)
    rows = compare(model, profile, plant, use_ff=not args.no_ff, noise_c=args.noise)
    print(f"modelo K={model.k:.3f} tau={model.tau:.1f} theta={model.theta:.1f}  perfil {profile['name']}"
          f"  feedforward={'não' if args.no_ff else 'sim'}  descasamento={args.mismatch:.0%}")
    print(f"{'método':<8} {'Kp':>8} {'Ki':>9} {'Kd':>8} {'IAE °C·s':>10} {'|e| médio':>10} {'|e| máx':>8}"
          f" {'VT(u) %':>9}  RNF-01")
    for m, g, r in rows:
        ok = "ok" if r.mean_abs_err <= 1.5 else "NÃO"
        print(f"{m:<8} {g.kp:8.3f} {g.ki:9.5f} {g.kd:8.3f} {r.iae:10.0f} {r.mean_abs_err:10.2f} {r.max_abs_err:8.2f}"
              f" {r.u_tv:9.0f}  {ok}")

    best = min(rows, key=lambda x: x[2].iae)
    simc = next(x for x in rows if x[0] == "simc")
    print("\nVT(u) = variação total da potência: valores altos indicam derivada amplificando o ruído.")
    print(f"menor IAE: {best[0]}.  Recomendado para começar: SIMC (PI, robusto a atraso e ruído):")
    print(f"  {simc[1].command()}")
    print("  (envie ao torrador e depois SAVE)")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
        a1.plot(rows[0][2].t, rows[0][2].sp, "k--", lw=1.2, label="SP")
        for m, _, r in rows:
            a1.plot(r.t, r.bt, lw=1.2, label=f"{m} (IAE {r.iae:.0f})")
            a2.plot(r.t, r.u, lw=1.0, label=m)
        a1.set_ylabel("BT [°C]")
        a1.legend(fontsize=8)
        a1.grid(alpha=0.3)
        a2.set_ylabel("potência [%]")
        a2.set_xlabel("tempo desde a carga [s]")
        a2.grid(alpha=0.3)
        fig.suptitle(f"Comparação de sintonias — perfil {profile['name']}")
        fig.tight_layout()
        out = ROOT / "data" / f"sintonia_{profile['name'].lower()}.png"
        out.parent.mkdir(exist_ok=True)
        fig.savefig(out, dpi=150)
        print(f"gráfico salvo em {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
