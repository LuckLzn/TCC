#!/usr/bin/env python3
"""Fase 4: métricas de uma torra a partir do CSV do serial_logger.py.

Calcula (seção 3.5.4):
  - IAE (eq. 7) e erro absoluto médio/máximo entre SP e BT na torra, ignorando
    os primeiros --settle segundos após a carga (transitório da carga fria);
  - tempo até o first crack e origem da detecção (FC acústico ou FC_FALLBACK);
  - tempo total, tempo de desenvolvimento e DTR;
  - cor final (média das últimas amostras válidas da câmera antes do DROP);
  - perda de massa, se as massas forem informadas;
  - erro da detecção automática frente à anotação manual (--fc-manual).

    python tools/analyze_roast.py data/mtmt_lote1_....csv --mass-in 50 --mass-out 42.6 --fc-manual 512 --plot
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import pandas as pd

from roast_common import ROAST_STATES, event_time, iae, load_log


def analyze(df: pd.DataFrame, settle_s: float = 60.0, mass_in: float | None = None,
            mass_out: float | None = None, fc_manual_s: float | None = None,
            color_samples: int = 5) -> dict:
    t_charge = event_time(df, "CHARGE")
    if t_charge is None:
        raise ValueError("evento CHARGE não encontrado: o arquivo é de uma torra?")
    t_fc_abs = event_time(df, "FC", "FC_FALLBACK")
    fc_source = None
    if t_fc_abs is not None:
        fc_source = "acustico" if (df.loc[df["t"] == t_fc_abs, "event"] == "FC").any() else "fallback"
    t_drop_abs = event_time(df, "DROP")

    roast = df[df["state"].isin(ROAST_STATES)]
    track = roast[(roast["t"] - t_charge) >= settle_s]
    e = (track["sp"] - track["bt"]).to_numpy()
    ts = float(np.median(np.diff(df["t"]))) if len(df) > 1 else 1.0

    out: dict = {
        "profile_states": sorted(df["state"].unique().tolist()),
        "t_charge_s": t_charge,
        "iae_c_s": iae(track["sp"], track["bt"], ts) if len(track) else math.nan,
        "mean_abs_err_c": float(np.mean(np.abs(e))) if len(e) else math.nan,
        "max_abs_err_c": float(np.max(np.abs(e))) if len(e) else math.nan,
        "fc_time_s": (t_fc_abs - t_charge) if t_fc_abs is not None else None,
        "fc_source": fc_source,
        "fc_bt_c": float(df.loc[df["t"] == t_fc_abs, "bt"].iloc[0]) if t_fc_abs is not None else None,
        "drop_time_s": (t_drop_abs - t_charge) if t_drop_abs is not None else None,
        "drop_reason": (df.loc[df["t"] == t_drop_abs, "drop"].iloc[0] if t_drop_abs is not None else None),
        "drop_bt_c": float(df.loc[df["t"] == t_drop_abs, "bt"].iloc[0]) if t_drop_abs is not None else None,
    }
    # Turning point: mínimo da BT entre a carga e o fim da secagem. Calculado depois da
    # torra porque a leitura oscila logo após a carga (17/11/2026: subiu 4 °C e voltou
    # a cair 19 °C), o que torna a detecção em tempo real pouco confiável.
    t_dry = event_time(df, "DRY_END")
    drying = df[(df["t"] >= t_charge) & ((df["t"] <= t_dry) if t_dry is not None else
                                         (df["state"] == "DRYING"))]
    if len(drying):
        i_tp = drying["bt"].idxmin()
        out["tp_time_s"] = float(drying.loc[i_tp, "t"] - t_charge)
        out["tp_bt_c"] = float(drying.loc[i_tp, "bt"])
    # IAE por fase, como em Fenz (2024): secagem (CHARGE -> DRY_END) e pirólise
    # (DRY_END -> DROP), sem descartar o transitório da carga; MIAE = IAE / duração.
    t_end = t_drop_abs if t_drop_abs is not None else roast["t"].max()
    def _iae(t0, t1):
        seg = df[(df["t"] >= t0) & (df["t"] < t1) & (df["sp"] > 0)]
        return iae(seg["sp"], seg["bt"], ts) if len(seg) else math.nan
    if t_dry is not None:
        out["iae_seca_c_s"] = _iae(t_charge, t_dry)
        out["iae_piro_c_s"] = _iae(t_dry, t_end)
    out["iae_torra_c_s"] = _iae(t_charge, t_end)
    if out["drop_time_s"]:
        out["miae_c"] = out["iae_torra_c_s"] / out["drop_time_s"]
    if out["fc_time_s"] is not None and out["drop_time_s"]:
        dev = out["drop_time_s"] - out["fc_time_s"]
        out["dev_time_s"] = dev
        out["dtr"] = dev / out["drop_time_s"]
    else:
        out["dev_time_s"] = None
        out["dtr"] = None

    before_drop = df if t_drop_abs is None else df[df["t"] <= t_drop_abs]
    cam_rows = before_drop["cam_ok"] == 1
    if "cam_n" in df.columns:  # só leituras novas: janelas vazias repetem a cor anterior
        cam_rows &= before_drop["cam_n"] > 0
    cam = before_drop[cam_rows].tail(color_samples)
    for col in ("hue", "sat", "val", "L", "a", "b"):
        out[f"final_{col}"] = float(cam[col].mean()) if len(cam) else None
    # L* do grão verde logo após a carga (leito já fluidizado): referência da câmera.
    # Com exposição, ganho, LED e ROI fixos ele se repete de lote a lote; se variar,
    # o alvo absoluto de drop_l_star deixa de valer (17/11/2026: 47,4 a 54,8 entre torras).
    green = before_drop[cam_rows & (before_drop["t"] >= t_charge + 15.0)
                        & (before_drop["t"] <= t_charge + 45.0)]
    out["l_verde"] = float(green["L"].median()) if len(green) else None

    # Pré-aquecimento (último trecho PREHEAT antes da carga): overshoot e potência no fim.
    # Com a câmara vazia, (BT − 24 °C)/potência é o ganho K da câmara, que cai quando a vazão
    # de ar sobe; nas LTLT de 17/11/2026 ele acompanhou a cor (menos potência = grão mais
    # claro na mesma BT). Serve de controle do soprador entre os lotes.
    pre = df[(df["t"] < t_charge) & (df["state"] == "PREHEAT")]
    if len(pre):
        starts = df[(df["t"] < t_charge) & (df["event"] == "START")]["t"]
        if len(starts):
            pre = pre[pre["t"] >= starts.iloc[-1]]
        fim = pre[pre["t"] >= t_charge - 20.0]
        out["preaq_overshoot_c"] = float((pre["bt"] - pre["sp"]).max())
        # Segundos seguidos com a BT a ±1,5 °C do SP até a carga (o firmware pede 60 s).
        fora = pre[(pre["bt"] - pre["sp"]).abs() > 1.5]
        ult_fora = fora["t"].max() if len(fora) else pre["t"].min() - 1.0
        out["preaq_estavel_s"] = float(t_charge - ult_fora - 1.0)
        out["u_preaq_pct"] = float(fim["heater"].mean()) if len(fim) else None
        if len(fim) and fim["heater"].mean() > 1.0:
            out["k_vazio"] = float((fim["bt"].mean() - 24.0) / fim["heater"].mean())

    # Potência média na Maillard (DRY_END -> FC): com a BT seguindo a mesma curva, mais
    # potência = mais calor indo para o grão. Nas três LTLT de 17/11/2026 ela acompanhou a cor
    # na mesma BT (54 % -> L* 28 a 208 °C; 58 % -> L* 22).
    if t_dry is not None and t_fc_abs is not None:
        mai = df[(df["t"] >= t_dry) & (df["t"] < t_fc_abs)]
        out["u_maillard_pct"] = float(mai["heater"].mean()) if len(mai) else None

    if mass_in and mass_out:
        out["mass_loss_pct"] = 100.0 * (mass_in - mass_out) / mass_in
    if fc_manual_s is not None and out["fc_time_s"] is not None:
        out["fc_manual_s"] = fc_manual_s
        out["fc_error_s"] = out["fc_time_s"] - fc_manual_s
    # Diagnóstico da câmera durante a torra: cam_nok (sem leitura válida por 3 s),
    # frame_nok (janela de 1 s sem quadro válido) e lacunas do enlace UART.
    out["cam_nok_s"] = int((roast["cam_ok"] != 1).sum())
    if "cam_n" in df.columns:
        out["cam_frame_nok_s"] = int((roast["cam_n"] == 0).sum())
        out["cam_no_capture_s"] = int((roast["cam_ntot"] == 0).sum())  # nem um quadro capturado
        out["cam_link_gap_s"] = int((roast["cam_link_ms"] > 1500).sum()
                                    + (roast["cam_link_ms"] < 0).sum())
    if "cam_rst" in df.columns and len(roast):
        # Contadores acumulados: o que aconteceu durante a torra é a diferença.
        rst, bad = roast["cam_rst"].fillna(0), roast["cam_bad"].fillna(0)
        out["cam_resets"] = int(rst.max() - rst.min())
        out["cam_bad_lines"] = int(bad.max() - bad.min())
    faults = sorted(set(df["fault"]) - {"NONE", ""})
    out["faults"] = faults
    return out


def plot_log(df: pd.DataFrame, path: Path, title: str = "") -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t_charge = event_time(df, "CHARGE") or 0.0
    t = df["t"] - t_charge
    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(10, 8), sharex=True,
                                     gridspec_kw={"height_ratios": [3, 1.3, 1.3]})
    a1.plot(t, df["sp"].where(df["sp"] > 0), "k--", lw=1.2, label="SP")
    a1.plot(t, df["bt"], color="#b5451b", lw=1.6, label="BT")
    a1.set_ylabel("temperatura [°C]")
    ax_r = a1.twinx()
    ax_r.plot(t, df["ror"], color="#2a6fb0", lw=1, alpha=0.8, label="RoR")
    ax_r.set_ylabel("RoR [°C/min]", color="#2a6fb0")
    ax_r.set_ylim(-10, 40)  # o pico logo após a carga não interessa (como no Artisan)
    for _, row in df[df["event"] != ""].iterrows():
        x = row["t"] - t_charge
        for ax in (a1, a2, a3):
            ax.axvline(x, color="0.6", lw=0.8, ls=":")
        a1.annotate(row["event"], (x, a1.get_ylim()[1]), rotation=90, va="top", ha="right", fontsize=8)
    a1.legend(loc="upper left")
    a1.grid(alpha=0.3)
    a2.plot(t, df["heater"], color="#c0392b", lw=1, label="resistência")
    a2.plot(t, df["fan"], color="#16a085", lw=1, label="soprador")
    a2.set_ylabel("[%]")
    a2.legend(loc="upper left", fontsize=8)
    a2.grid(alpha=0.3)
    cam = df["cam_ok"] == 1
    a3.plot(t[cam], df.loc[cam, "hue"], color="#8e5b2c", lw=1.2, label="matiz H [°]")
    if "cam_n" in df.columns:  # janelas sem quadro válido (cor repetida)
        nok = cam & (df["cam_n"] == 0)
        a3.plot(t[nok], df.loc[nok, "hue"], "x", color="#c0392b", ms=4, label="frame_nok")
        a3.legend(loc="upper right", fontsize=8)
    a3.set_ylabel("H [°]")
    a3.set_xlabel("tempo desde a carga [s]")
    a3.grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path)
    ap.add_argument("--settle", type=float, default=60.0, help="s ignorados após a carga")
    ap.add_argument("--mass-in", type=float, help="massa de café verde [g]")
    ap.add_argument("--mass-out", type=float, help="massa após a torra [g]")
    ap.add_argument("--fc-manual", type=float, help="FC anotado pelo operador [s desde a carga]")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args(argv)

    df = load_log(args.csv)
    res = analyze(df, args.settle, args.mass_in, args.mass_out, args.fc_manual)
    res["file"] = args.csv.name
    for k, v in res.items():
        print(f"{k:>16}: {v:.3f}" if isinstance(v, float) else f"{k:>16}: {v}")
    out = args.csv.with_name(args.csv.stem + "_resumo.json")
    out.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"resumo salvo em {out}")
    if args.plot:
        png = args.csv.with_suffix(".png")
        plot_log(df, png, title=args.csv.stem)
        print(f"gráfico salvo em {png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
