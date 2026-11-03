#!/usr/bin/env python3
"""Fase 1: identifica o modelo FOPDT (K, tau, theta) a partir do ensaio ao degrau.

    G(s) = K e^(-theta s) / (tau s + 1)          (TCC, eq. 1)

Entrada: CSV do serial_logger.py gravado com --step (estado STEP_TEST). O degrau
é localizado automaticamente (primeira variação da coluna heater).

Dois métodos são reportados para comparação:
  - mínimos quadrados não lineares (scipy.optimize.least_squares) — recomendado;
  - método dos dois pontos de Smith (28,3 % e 63,2 %).

Saída: parâmetros na tela, comando MODEL;... para o firmware, JSON e gráfico.

    python tools/identify_fopdt.py data/degrau60_20260910_101500.csv --plot
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from roast_common import Fopdt, fopdt_step, load_log


def find_step(u: np.ndarray, min_jump: float = 5.0) -> tuple[int, float]:
    """
    Retorna o índice (idx) do degrau e a amplitude da variação (du).
    Lida com:
    - Degrau que acontece no meio do teste.
    - Teste que já começa com potência constante desde o início (idx = 0).
    """
    du_diff = np.diff(u)
    idx_list = np.nonzero(np.abs(du_diff) >= min_jump)[0]
    
    if len(idx_list) == 0:
        # Cenário: O arquivo inteiro tem potência constante (ex: começou em 30 e foi até o fim)
        val_inicial = u[0]
        if val_inicial > 0.0:
            print(f"Aviso: Potência constante de {val_inicial}% detectada desde o início. Considerando t=0.")
            return 0, float(val_inicial)
        else:
            raise ValueError("Nenhum degrau de potência encontrado (potência zero o tempo todo).")
            
    # Cenário normal: O degrau aconteceu no meio do arquivo no índice idx_list[0] + 1
    idx = int(idx_list[0] + 1)
    
    # Calcula a amplitude real do salto (média depois - média antes)
    du = float(np.mean(u[idx:]) - np.mean(u[:idx]))
    return idx, du


def fit_least_squares(t: np.ndarray, y: np.ndarray, du: float, y0: float) -> tuple[Fopdt, float]:
    span = max(y[-1] - y0, 1e-3)
    k0 = span / du
    # chute inicial de tau: instante em que atinge 63 %
    i63 = int(np.argmax(y >= y0 + 0.632 * span)) or len(t) // 3
    x0 = [k0, max(t[i63], 5.0), 5.0]

    def resid(p):
        return fopdt_step(t, p[0], p[1], p[2], du, y0) - y

    r = least_squares(resid, x0, bounds=([1e-4, 1.0, 0.0], [100.0, 5000.0, 300.0]))
    rmse = float(np.sqrt(np.mean(r.fun ** 2)))
    return Fopdt(k=float(r.x[0]), tau=float(r.x[1]), theta=float(r.x[2]), t_amb=float(y0)), rmse


def fit_two_point(t: np.ndarray, y: np.ndarray, du: float, y0: float) -> Fopdt:
    yss = y[-1]
    span = yss - y0
    t28 = float(np.interp(y0 + 0.283 * span, y, t))
    t63 = float(np.interp(y0 + 0.632 * span, y, t))
    tau = 1.5 * (t63 - t28)
    theta = max(t63 - tau, 0.0)
    return Fopdt(k=span / du, tau=tau, theta=theta, t_amb=float(y0))


def identify(df, pre_s: float = 10.0):
    u = df["heater"].to_numpy(dtype=float)
    y = df["bt"].to_numpy(dtype=float)
    t_all = df["t"].to_numpy(dtype=float)
    i0, du = find_step(u)
    t_step = t_all[i0]
    pre = (t_all >= t_step - pre_s) & (t_all < t_step)
    y0 = float(np.mean(y[pre])) if pre.any() else float(y[i0])
    t = t_all[i0:] - t_step
    yy = y[i0:]
    lsq, rmse = fit_least_squares(t, yy, du, y0)
    two = fit_two_point(t, np.maximum.accumulate(yy), du, y0)
    # Regime permanente: a inclinação final deve ser pequena perto do fim do ensaio
    tail = t > t[-1] - 60
    slope = float(np.polyfit(t[tail], yy[tail], 1)[0] * 60) if tail.sum() > 5 else float("nan")
    return {
        "t_step": float(t_step), "du": du, "y0": y0,
        "least_squares": lsq, "rmse": rmse, "two_point": two,
        "final_slope_c_per_min": slope, "t": t, "y": yy,
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path)
    ap.add_argument("--plot", action="store_true", help="salva <csv>_fopdt.png")
    ap.add_argument("--json", type=Path, help="arquivo de saída (padrão: <csv>_fopdt.json)")
    args = ap.parse_args(argv)

    res = identify(load_log(args.csv))
    m: Fopdt = res["least_squares"]
    tp: Fopdt = res["two_point"]
    print(f"degrau: {res['du']:.1f}% em t = {res['t_step']:.0f} s, T0 = {res['y0']:.1f} °C")
    print(f"mínimos quadrados: K = {m.k:.4f} °C/%  tau = {m.tau:.1f} s  theta = {m.theta:.1f} s  (RMSE {res['rmse']:.2f} °C)")
    print(f"dois pontos      : K = {tp.k:.4f} °C/%  tau = {tp.tau:.1f} s  theta = {tp.theta:.1f} s")
    if abs(res["final_slope_c_per_min"]) > 1.0:
        print(f"AVISO: a temperatura ainda subia {res['final_slope_c_per_min']:.1f} °C/min no fim do ensaio;"
              " prolongue o degrau até o regime permanente (≈ 5 tau).")
    print("\nenvie ao torrador (e depois SAVE):")
    print(f"  MODEL;{m.k:.4f};{m.tau:.1f};{m.theta:.1f};{m.t_amb:.1f}")
    print(f"próximo passo: python tools/tune_pid.py --k {m.k:.4f} --tau {m.tau:.1f} --theta {m.theta:.1f}")

    out = args.json or args.csv.with_name(args.csv.stem + "_fopdt.json")
    out.write_text(json.dumps({
        "least_squares": m.to_dict(), "rmse_c": res["rmse"], "two_point": tp.to_dict(),
        "step": {"t_s": res["t_step"], "du": res["du"]},
    }, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"parâmetros salvos em {out}")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        t, y = res["t"], res["y"]
        fig, ax = plt.subplots(figsize=(8, 4.5))
        ax.plot(t, y, ".", ms=3, color="0.4", label="medido")
        ax.plot(t, fopdt_step(t, m.k, m.tau, m.theta, res["du"], res["y0"]), lw=2,
                label=f"FOPDT MQ: K={m.k:.3f}, τ={m.tau:.0f} s, θ={m.theta:.1f} s")
        ax.plot(t, fopdt_step(t, tp.k, tp.tau, tp.theta, res["du"], res["y0"]), "--", lw=1.5,
                label=f"dois pontos: τ={tp.tau:.0f} s, θ={tp.theta:.1f} s")
        ax.set_xlabel("tempo após o degrau [s]")
        ax.set_ylabel("BT [°C]")
        ax.grid(alpha=0.3)
        ax.legend()
        fig.tight_layout()
        png = args.csv.with_name(args.csv.stem + "_fopdt.png")
        fig.savefig(png, dpi=150)
        print(f"gráfico salvo em {png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
