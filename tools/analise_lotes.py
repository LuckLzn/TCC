#!/usr/bin/env python3
"""Fase 4: análise unificada dos lotes de torra (HTST, MTMT, LTLT).

Lê os logs gravados pelo monitor.py (ou pelo serial_logger.py) organizados em
subpastas, uma por perfil, dentro de data/py_monitor_log/Torras_Oficiais/:

    tools/analise_lotes.py
    data/py_monitor_log/Torras_Oficiais/
      HTST/  torra_20261120_101500.csv  torra_...csv
      MTMT/  ...
      LTLT/  ...
      resultados/          (criada pelo script)

Um arquivo do monitor.py é uma sessão inteira e pode conter mais de uma torra:
o script separa as torras a cada evento START (ou reinício do controlador) e só
usa as que têm CHARGE e DROP (torra abortada fica de fora; use
--incluir-incompletas para mantê-la).

Saída (pasta resultados/ dentro de Torras_Oficiais/):
    comparacao_<PERFIL>.png   torras do mesmo perfil sobrepostas (BT e RoR) + curva esperada
    media_perfis.png          média ± 1σ de cada perfil x curva esperada de cada perfil (BT e RoR)
    snr_<PERFIL>.png          SNR do detector de crack de cada torra, limiar e janela armada
    cor_<PERFIL>.png          evolução cromática (L* e matiz H) das torras do perfil + alvo de corte
    cor_media_perfis.png      média ± 1σ de L* e H de cada perfil x alvo de L* de cada perfil
    potencia_<PERFIL>.png     potência da resistência de cada lote + média do perfil
    potencia_media_perfis.png média ± 1σ da potência de cada perfil
    tabela_resultados.md      tabela por lote e estatística por perfil (μ, σ, CV)
    lotes.csv                 todas as métricas, uma linha por torra
    estatisticas.csv          μ, σ, CV por perfil e métrica

Todas as curvas usam o instante do CHARGE como t = 0. As métricas vêm do
analyze_roast.analyze (IAE eq. 7, MIAE, erro médio, DTR, FC, cor final...).

Detecção do FC: sem anotação do operador, a taxa é "FC detectado pela acústica"
(evento FC) contra "fallback" (FC_FALLBACK por temperatura ou fim da curva).
O limiar do detector não está no log de torra: o script o lê da linha
"# crack thr=... b/l=..." (resposta ao STATUS que o monitor.py grava no CSV).
Se o arquivo não tiver essa linha, use --limiar. Se o CRACK foi alterado no meio
de uma sessão, o último valor gravado no arquivo vale para todas as torras dele.

Uso:
    python tools/analise_lotes.py
    python tools/analise_lotes.py --limiar 5.0 --settle 60
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import warnings
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from analyze_roast import analyze  # noqa: E402
from roast_common import LOG_COLUMNS, describe, parse_log_line  # noqa: E402

HERE = Path(__file__).resolve().parent
# Torras oficiais: ..\data\py_monitor_log\Torras_Oficiais\{HTST,MTMT,LTLT}\ (relativo a tools/)
BASE_PADRAO = HERE.parent / "data" / "2. Oficial Roasting"
PERFIS = ["HTST", "MTMT", "LTLT"]
COR_PERFIL = {"HTST": "#e67e22", "MTMT": "#2980b9", "LTLT": "#27ae60"}
COR_ALVO = {"HTST": "clara", "MTMT": "média", "LTLT": "escura"}
BASE_COLS = LOG_COLUMNS[:24]  # colunas que o analyze exige (até "fault")
STR_COLS = ("state", "event", "drop", "fault")

METRICAS = [
    ("iae_torra_c_s", "IAE torra (CHARGE→DROP) [°C·s]"),
    ("miae_c", "MIAE (IAE/tempo) [°C]"),
    ("iae_seca_c_s", "IAE secagem [°C·s]"),
    ("iae_piro_c_s", "IAE pirólise [°C·s]"),
    ("iae_c_s", "IAE após 60 s [°C·s]"),
    ("mean_abs_err_c", "Erro absoluto médio após 60 s [°C] (RNF-01)"),
    ("max_abs_err_c", "Erro absoluto máximo após 60 s [°C]"),
    ("tp_time_s", "Turning point [s]"),
    ("tp_bt_c", "BT no turning point [°C]"),
    ("fc_time_s", "Tempo até o FC [s]"),
    ("fc_bt_c", "BT no FC [°C]"),
    ("drop_time_s", "Tempo total [s]"),
    ("drop_bt_c", "BT no DROP [°C]"),
    ("dev_time_s", "Tempo de desenvolvimento [s]"),
    ("dtr", "DTR"),
    ("final_L", "L* final"),
    ("final_hue", "Matiz final H [°]"),
    ("u_preaq_pct", "Potência no fim do pré-aquecimento [%]"),
    ("u_maillard_pct", "Potência média na Maillard (DRY_END→FC) [%]"),
    ("t_arme_s", "Arme do detector acústico [s]"),
    ("bt_arme_c", "BT no arme [°C]"),
    ("fc_apos_arme_s", "FC após o arme [s]"),
    ("snr_max_pre_arme", "SNR máx. antes do arme"),
    ("snr_max_pos_arme", "SNR máx. após o arme (armed=1)"),
    ("s_acima_limiar_pre", "Segundos acima do limiar antes do arme (falso positivo potencial)"),
    ("margem_pos_arme", "SNR máx. pós-arme / limiar"),
]


# ---------------------------------------------------------------------------
# Leitura dos logs
# ---------------------------------------------------------------------------
def ler_log(path: Path) -> pd.DataFrame | None:
    """Lê um log do monitor.py (linhas H,/D,) ou um CSV comum do serial_logger.py."""
    cols: list[str] | None = None
    rows: list[dict] = []
    with path.open(encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            s = raw.strip()
            if s.startswith("H,"):
                cols = s[2:].split(",")
            elif s.startswith("D,"):
                r = parse_log_line(s, cols) if cols else None
                if r is None:
                    r = parse_log_line(s, LOG_COLUMNS)
                if r is None and cols is None:
                    r = parse_log_line(s, BASE_COLS)  # firmware antigo, sem diagnóstico da câmera
                if r is not None:
                    rows.append(r)
    if rows:
        df = pd.DataFrame(rows)
    else:
        try:
            df = pd.read_csv(path, comment="#", keep_default_na=False, na_values=[""])
        except Exception:
            return None
        if "t_ms" not in df.columns:
            return None
    for c in BASE_COLS:
        if c not in df.columns:
            df[c] = "" if c in STR_COLS else 0.0
    for c in STR_COLS:
        df[c] = df[c].fillna("").astype(str)
    return df.reset_index(drop=True)


def dividir_torras(df: pd.DataFrame) -> list[pd.DataFrame]:
    """Separa a sessão em torras: a cada START ou quando o relógio do controlador volta."""
    cortes = {0}
    cortes |= set(np.flatnonzero((df["event"] == "START").to_numpy()).tolist())
    cortes |= set((np.flatnonzero(np.diff(df["t_ms"].to_numpy(dtype=float)) < 0) + 1).tolist())
    idx = sorted(cortes) + [len(df)]
    out = []
    for a, b in zip(idx[:-1], idx[1:]):
        seg = df.iloc[a:b].copy().reset_index(drop=True)
        seg["t"] = (seg["t_ms"] - seg["t_ms"].iloc[0]) / 1000.0
        out.append(seg)
    return out


def ler_limiar(path: Path) -> float | None:
    """Último limiar do crack gravado no arquivo ("# crack thr=1.80 b/l=1.50 ..." do STATUS)."""
    padrao = re.compile(r"#\s*crack thr=([0-9.]+)\s+b/l=([0-9.]+)")
    thr = None
    with path.open(encoding="utf-8", errors="replace") as fh:
        for linha in fh:
            m = padrao.search(linha)
            if m:
                thr = float(m.group(1))
    return thr


# ---------------------------------------------------------------------------
# Curva esperada (perfil) e RoR
# ---------------------------------------------------------------------------
def curva_esperada(perfil: dict) -> tuple[np.ndarray, np.ndarray]:
    pts = np.array(perfil["points"], dtype=float)
    t = np.arange(0.0, pts[-1, 0] + 1.0, 1.0)
    return t, np.interp(t, pts[:, 0], pts[:, 1])


def ror_regressao(t: np.ndarray, y: np.ndarray, janela: int = 30) -> np.ndarray:
    """RoR [°C/min] por regressão linear numa janela de 30 amostras, como o firmware (ror.cpp)."""
    out = np.full(len(y), np.nan)
    for i in range(len(y)):
        j = max(0, i - janela + 1)
        tt, yy = t[j:i + 1], y[j:i + 1]
        if len(tt) < 3:
            continue
        tm = tt.mean()
        out[i] = 60.0 * np.sum((tt - tm) * (yy - yy.mean())) / np.sum((tt - tm) ** 2)
    return out


def media_desvio(m: np.ndarray, minimo: int = 2) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Média e desvio (ddof=1) ignorando NaN; só onde há pelo menos `minimo` torras."""
    n = np.sum(~np.isnan(m), axis=0)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        mu = np.nanmean(m, axis=0)
        sd = np.nanstd(m, axis=0, ddof=1)
    mu[n < minimo] = np.nan
    sd[n < minimo] = np.nan
    return mu, sd, n


# ---------------------------------------------------------------------------
# Carga das torras
# ---------------------------------------------------------------------------
def achar_pasta(base: Path, perfil: str) -> Path | None:
    for p in base.iterdir():
        if p.is_dir() and p.name.upper() == perfil:
            return p
    return None


def carregar_torras(pasta: Path, perfil: str, settle: float, incluir_incompletas: bool,
                    limiar_padrao: float | None) -> list[dict]:
    torras = []
    for arq in sorted(pasta.glob("*.csv")):
        df = ler_log(arq)
        if df is None or df.empty:
            print(f"  [aviso] {perfil}/{arq.name}: formato não reconhecido, ignorado")
            continue
        limiar = ler_limiar(arq)
        if limiar is None:
            limiar = limiar_padrao
        if limiar is None:
            print(f"  [aviso] {perfil}/{arq.name}: limiar do crack não encontrado no log "
                  "(nenhum STATUS gravado); use --limiar para desenhá-lo")
        segs = dividir_torras(df)
        validas = [s for s in segs if (s["event"] == "CHARGE").any()]
        for k, seg in enumerate(validas, start=1):
            nome = arq.stem + (f"#{k}" if len(validas) > 1 else "")
            if not (seg["event"] == "DROP").any() and not incluir_incompletas:
                print(f"  [aviso] {perfil}/{nome}: sem DROP (abortada?), ignorada")
                continue
            try:
                res = analyze(seg, settle_s=settle)
            except Exception as e:  # noqa: BLE001
                print(f"  [aviso] {perfil}/{nome}: análise falhou ({e}), ignorada")
                continue
            if res["faults"]:
                print(f"  [aviso] {perfil}/{nome}: falhas no log: {', '.join(res['faults'])}")
            t_charge = res["t_charge_s"]
            t_fim = res["drop_time_s"] if res["drop_time_s"] else float(seg["t"].max() - t_charge)
            r = {"nome": nome, "arquivo": arq.name, "perfil": perfil, "df": seg, "res": res,
                 "t_charge": t_charge, "t_fim": t_fim, "limiar": limiar}
            res.update(metricas_acustica(r))
            torras.append(r)
    return torras


def serie_na_grade(r: dict, coluna: str, grade: np.ndarray) -> np.ndarray:
    df = r["df"]
    t = df["t"].to_numpy(dtype=float) - r["t_charge"]
    y = df[coluna].to_numpy(dtype=float)
    m = (t >= 0) & (t <= r["t_fim"])
    if m.sum() < 2:
        return np.full(len(grade), np.nan)
    return np.interp(grade, t[m], y[m], left=np.nan, right=np.nan)


# ---------------------------------------------------------------------------
# Gráficos
# ---------------------------------------------------------------------------
def plot_perfil(perfil: str, torras: list[dict], esperada: tuple, ylim_ror: tuple, out: Path) -> None:
    te, bte = esperada
    rore = ror_regressao(te, bte)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 8.5), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 2]})
    cmap = plt.get_cmap("tab10")
    for i, r in enumerate(torras):
        df, res = r["df"], r["res"]
        t = df["t"].to_numpy(dtype=float) - r["t_charge"]
        m = (t >= 0) & (t <= r["t_fim"])
        cor = cmap(i % 10)
        a1.plot(t[m], df["bt"].to_numpy()[m], color=cor, lw=1.3, label=r["nome"])
        a2.plot(t[m], df["ror"].to_numpy()[m], color=cor, lw=1.1)
        if res.get("fc_time_s") is not None:
            ac = res.get("fc_source") == "acustico"
            a1.plot(res["fc_time_s"], res["fc_bt_c"], "^", color=cor, mfc=cor if ac else "white", ms=8)
        if res.get("drop_time_s"):
            a1.plot(res["drop_time_s"], res["drop_bt_c"], "x", color=cor, ms=8, mew=2)
    a1.plot(te, bte, "k--", lw=2, label="curva esperada (perfil)")
    a2.plot(te, rore, "k--", lw=2, label="RoR esperado")
    a1.plot([], [], "^", color="0.4", label="FC acústico (cheio) / fallback (vazado)")
    a1.plot([], [], "x", color="0.4", mew=2, label="DROP")
    a1.set_ylabel("BT [°C]")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=8, loc="lower right", ncol=2)
    a1.set_title(f"{perfil} ({COR_ALVO[perfil]}): repetibilidade, {len(torras)} torras")
    a2.set_ylabel("RoR [°C/min]")
    a2.set_xlabel("tempo desde a carga [s]")
    a2.set_ylim(*ylim_ror)
    a2.grid(alpha=0.3)
    a2.legend(fontsize=8, loc="upper right")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_medias(por_perfil: dict[str, list[dict]], esperadas: dict, ylim_ror: tuple, out: Path) -> None:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 8.5), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 2]})
    for perfil, torras in por_perfil.items():
        if not torras:
            continue
        cor = COR_PERFIL[perfil]
        grade = np.arange(0.0, max(r["t_fim"] for r in torras) + 1.0, 1.0)
        mb = np.vstack([serie_na_grade(r, "bt", grade) for r in torras])
        mr = np.vstack([serie_na_grade(r, "ror", grade) for r in torras])
        mu_b, sd_b, _ = media_desvio(mb)
        mu_r, sd_r, _ = media_desvio(mr)
        a1.plot(grade, mu_b, color=cor, lw=2, label=f"{perfil} média (n={len(torras)})")
        a1.fill_between(grade, mu_b - sd_b, mu_b + sd_b, color=cor, alpha=0.18, lw=0)
        a2.plot(grade, mu_r, color=cor, lw=1.8)
        a2.fill_between(grade, mu_r - sd_r, mu_r + sd_r, color=cor, alpha=0.18, lw=0)
        te, bte = esperadas[perfil]
        a1.plot(te, bte, "--", color=cor, lw=1.6, label=f"{perfil} esperada")
        a2.plot(te, ror_regressao(te, bte), "--", color=cor, lw=1.4)
        fc = [r["res"]["fc_time_s"] for r in torras if r["res"].get("fc_time_s") is not None]
        fcbt = [r["res"]["fc_bt_c"] for r in torras if r["res"].get("fc_bt_c") is not None]
        if fc:
            a1.plot(np.mean(fc), np.mean(fcbt), "^", color=cor, ms=9, mec="k")
    a1.set_ylabel("BT [°C]")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=9, loc="lower right", ncol=2)
    a1.set_title("Média ± 1σ dos lotes (contínuo) x curva esperada de cada perfil (tracejado); ▲ = FC médio")
    a2.set_ylabel("RoR [°C/min]")
    a2.set_xlabel("tempo desde a carga [s]")
    a2.set_ylim(*ylim_ror)
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Tabelas
# ---------------------------------------------------------------------------
def metricas_acustica(r: dict) -> dict:
    """Arme, SNR antes/depois do arme e segundos acima do limiar (se o limiar for conhecido)."""
    df, res, lim = r["df"], r["res"], r["limiar"]
    t = df["t"].to_numpy(dtype=float) - r["t_charge"]
    snr = df["snr"].to_numpy(dtype=float)
    bt = df["bt"].to_numpy(dtype=float)
    armed = df["armed"].to_numpy(dtype=float) == 1
    em_torra = (t >= 0) & (t <= r["t_fim"])
    out = {"limiar_crack": lim, "t_arme_s": None, "bt_arme_c": None, "fc_apos_arme_s": None,
           "snr_max_pre_arme": None, "snr_max_pos_arme": None, "s_acima_limiar_pre": None,
           "s_acima_limiar_pos": None, "margem_pos_arme": None}
    fc = res.get("fc_time_s")
    arm = em_torra & armed
    if arm.any():
        i = int(np.flatnonzero(arm)[0])
        out["t_arme_s"], out["bt_arme_c"] = float(t[i]), float(bt[i])
        if fc is not None:
            out["fc_apos_arme_s"] = fc - out["t_arme_s"]
        out["snr_max_pos_arme"] = float(np.max(snr[arm]))
        fim_pre = t[i]
    else:
        fim_pre = fc if fc is not None else r["t_fim"]
    pre = em_torra & (t < fim_pre)
    if pre.any():
        out["snr_max_pre_arme"] = float(np.max(snr[pre]))
    if lim:
        out["s_acima_limiar_pre"] = int(np.sum(snr[pre] > lim))
        if arm.any():
            out["s_acima_limiar_pos"] = int(np.sum(snr[arm] > lim))
            out["margem_pos_arme"] = out["snr_max_pos_arme"] / lim
    return out


def plot_snr(perfil: str, torras: list[dict], out: Path) -> None:
    """SNR (pico por segundo) de cada torra: cinza antes do arme, colorido com armed=1, limiar e FC."""
    n = len(torras)
    fig, axs = plt.subplots(n, 1, figsize=(11, 2.3 * n + 1.3), sharex=True, squeeze=False)
    axs = axs[:, 0]
    cor = COR_PERFIL[perfil]
    for ax, r in zip(axs, torras):
        df, res = r["df"], r["res"]
        t = df["t"].to_numpy(dtype=float) - r["t_charge"]
        snr = df["snr"].to_numpy(dtype=float)
        armed = df["armed"].to_numpy(dtype=float) == 1
        m = (t >= 0) & (t <= r["t_fim"]) & (snr > 0)
        ax.plot(t[m], snr[m], color="0.65", lw=0.9)
        a = m & armed
        if a.any():
            ax.plot(t[a], snr[a], color=cor, lw=1.6, marker=".", ms=4)
            ax.axvspan(t[a].min(), t[a].max() + 1.0, color=cor, alpha=0.10, lw=0)
        if r["limiar"]:
            ax.axhline(r["limiar"], color="#c0392b", ls="--", lw=1.4)
        fc = res.get("fc_time_s")
        ac = res.get("fc_source") == "acustico"
        if fc is not None:
            ax.axvline(fc, color="#1e8449" if ac else "#c0392b", ls="-" if ac else ":", lw=1.6)
        topo = max(10.0, float(np.max(snr[m])) * 1.4) if m.any() else 10.0
        ax.set_yscale("log")
        ax.set_ylim(0.5, topo)
        ax.grid(alpha=0.3, which="both")
        ax.set_ylabel("SNR (pico/s)")
        origem = "sem FC" if fc is None else ("FC acústico" if ac else "FC por FALLBACK")
        lim = f"limiar {r['limiar']:g}" if r["limiar"] else "limiar desconhecido"
        ax.set_title(f"{perfil} · {r['nome']}: {origem}, {lim}", loc="left", fontsize=9)
    axs[-1].set_xlabel("tempo desde a carga [s]")
    h = [axs[0].plot([], [], color="0.65", lw=1)[0],
         axs[0].plot([], [], color=cor, lw=1.6, marker=".")[0],
         axs[0].plot([], [], color="#c0392b", ls="--")[0],
         axs[0].plot([], [], color="#1e8449")[0],
         axs[0].plot([], [], color="#c0392b", ls=":")[0]]
    fig.legend(h, ["SNR antes do arme", "SNR com detector armado (armed=1)", "limiar (threshold)",
                   "FC acústico", "FC por fallback"], loc="upper center", ncol=5, fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out, dpi=150)
    plt.close(fig)


def pontos_cor(r: dict, coluna: str) -> tuple[np.ndarray, np.ndarray]:
    """Leituras novas da câmera (cam_ok = 1, cam_n > 0) entre a carga e o DROP, em t desde a carga."""
    df = r["df"]
    t = df["t"].to_numpy(dtype=float) - r["t_charge"]
    ok = (df["cam_ok"].to_numpy(dtype=float) == 1) & (df["L"].to_numpy(dtype=float) > 0)
    if "cam_n" in df.columns:  # janela sem quadro válido repete a cor anterior: fora
        ok &= df["cam_n"].to_numpy(dtype=float) > 0
    m = ok & (t >= 0) & (t <= r["t_fim"])
    return t[m], df[coluna].to_numpy(dtype=float)[m]


def serie_cor(r: dict, coluna: str, grade: np.ndarray) -> np.ndarray:
    t, y = pontos_cor(r, coluna)
    if len(t) < 2:
        return np.full(len(grade), np.nan)
    return np.interp(grade, t, y, left=np.nan, right=np.nan)


def plot_cor_perfil(perfil: str, torras: list[dict], alvo_l: float | None, out: Path) -> None:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 8.5), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 2]})
    cmap = plt.get_cmap("tab10")
    for i, r in enumerate(torras):
        cor = cmap(i % 10)
        tl, yl = pontos_cor(r, "L")
        th, yh = pontos_cor(r, "hue")
        if len(tl) == 0:
            continue
        a1.plot(tl, yl, color=cor, lw=1.3, label=r["nome"])
        a2.plot(th, yh, color=cor, lw=1.3)
        res = r["res"]
        if res.get("fc_time_s") is not None:
            ac = res.get("fc_source") == "acustico"
            a1.plot(res["fc_time_s"], np.interp(res["fc_time_s"], tl, yl), "^", color=cor, ms=8,
                    mfc=cor if ac else "white")
        if res.get("drop_time_s"):
            a1.plot(res["drop_time_s"], np.interp(res["drop_time_s"], tl, yl), "x", color=cor, ms=8, mew=2)
    if alvo_l:
        a1.axhline(alvo_l, color="k", ls="--", lw=1.8, label=f"alvo de corte: L* ≤ {alvo_l:g}")
    a1.plot([], [], "^", color="0.4", label="FC acústico (cheio) / fallback (vazado)")
    a1.plot([], [], "x", color="0.4", mew=2, label="DROP")
    a1.set_ylabel("L* (CIELAB)")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=8, loc="upper right", ncol=2)
    a1.set_title(f"{perfil} ({COR_ALVO[perfil]}): evolução cromática, {len(torras)} torras")
    a2.set_ylabel("matiz H [°]")
    a2.set_xlabel("tempo desde a carga [s]")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_cor_medias(por_perfil: dict[str, list[dict]], alvos_l: dict, out: Path) -> None:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 8.5), sharex=True,
                                 gridspec_kw={"height_ratios": [3, 2]})
    for perfil, torras in por_perfil.items():
        cor = COR_PERFIL[perfil]
        grade = np.arange(0.0, max(r["t_fim"] for r in torras) + 1.0, 1.0)
        mu_l, sd_l, _ = media_desvio(np.vstack([serie_cor(r, "L", grade) for r in torras]))
        mu_h, sd_h, _ = media_desvio(np.vstack([serie_cor(r, "hue", grade) for r in torras]))
        a1.plot(grade, mu_l, color=cor, lw=2, label=f"{perfil} média (n={len(torras)})")
        a1.fill_between(grade, mu_l - sd_l, mu_l + sd_l, color=cor, alpha=0.18, lw=0)
        a2.plot(grade, mu_h, color=cor, lw=1.8)
        a2.fill_between(grade, mu_h - sd_h, mu_h + sd_h, color=cor, alpha=0.18, lw=0)
        if alvos_l.get(perfil):
            a1.axhline(alvos_l[perfil], color=cor, ls="--", lw=1.5,
                       label=f"{perfil} alvo L* ≤ {alvos_l[perfil]:g}")
        dt = [r["res"]["drop_time_s"] for r in torras if r["res"].get("drop_time_s")]
        dl = [r["res"]["final_L"] for r in torras if r["res"].get("final_L") is not None]
        if dt and dl:
            a1.plot(np.mean(dt), np.mean(dl), "x", color=cor, ms=10, mew=2.5)
    a1.set_ylabel("L* (CIELAB)")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=9, loc="upper right", ncol=2)
    a1.set_title("Cor: média ± 1σ dos lotes (contínuo) x alvo de corte de cada perfil (tracejado); x = DROP médio")
    a2.set_ylabel("matiz H [°]")
    a2.set_xlabel("tempo desde a carga [s]")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_pot_perfil(perfil: str, torras: list[dict], out: Path) -> None:
    """Potência aplicada à resistência [%] de cada lote, com a média do perfil."""
    fig, ax = plt.subplots(figsize=(11, 5.5))
    cmap = plt.get_cmap("tab10")
    grade = np.arange(0.0, max(r["t_fim"] for r in torras) + 1.0, 1.0)
    for i, r in enumerate(torras):
        cor = cmap(i % 10)
        df, res = r["df"], r["res"]
        t = df["t"].to_numpy(dtype=float) - r["t_charge"]
        y = df["heater"].to_numpy(dtype=float)
        m = (t >= 0) & (t <= r["t_fim"])
        ax.plot(t[m], y[m], color=cor, lw=1.0, alpha=0.8, label=r["nome"])
        if res.get("fc_time_s") is not None:
            ac = res.get("fc_source") == "acustico"
            ax.plot(res["fc_time_s"], np.interp(res["fc_time_s"], t[m], y[m]), "^", color=cor,
                    ms=8, mfc=cor if ac else "white")
        if res.get("drop_time_s"):
            ax.plot(res["drop_time_s"], np.interp(res["drop_time_s"], t[m], y[m]), "x", color=cor,
                    ms=8, mew=2)
    mu, sd, _ = media_desvio(np.vstack([serie_na_grade(r, "heater", grade) for r in torras]))
    ax.plot(grade, mu, "k", lw=2.4, label=f"média (n={len(torras)})")
    ax.fill_between(grade, mu - sd, mu + sd, color="k", alpha=0.12, lw=0)
    ax.axhline(99.0, color="0.4", ls=":", lw=1.2, label="teto do dimmer (99 %)")
    ax.plot([], [], "^", color="0.4", label="FC acústico (cheio) / fallback (vazado)")
    ax.plot([], [], "x", color="0.4", mew=2, label="DROP")
    ax.set_ylim(-3, 105)
    ax.set_ylabel("potência da resistência [%]")
    ax.set_xlabel("tempo desde a carga [s]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right", ncol=2)
    ax.set_title(f"{perfil} ({COR_ALVO[perfil]}): saída do atuador, {len(torras)} torras")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def plot_pot_medias(por_perfil: dict[str, list[dict]], out: Path) -> None:
    fig, ax = plt.subplots(figsize=(11, 5.5))
    for perfil, torras in por_perfil.items():
        cor = COR_PERFIL[perfil]
        grade = np.arange(0.0, max(r["t_fim"] for r in torras) + 1.0, 1.0)
        mu, sd, _ = media_desvio(np.vstack([serie_na_grade(r, "heater", grade) for r in torras]))
        ax.plot(grade, mu, color=cor, lw=2, label=f"{perfil} média (n={len(torras)})")
        ax.fill_between(grade, mu - sd, mu + sd, color=cor, alpha=0.18, lw=0)
        fc = [r["res"]["fc_time_s"] for r in torras if r["res"].get("fc_time_s") is not None]
        if fc:
            ax.axvline(np.mean(fc), color=cor, ls=":", lw=1.2)
    ax.axhline(99.0, color="0.4", ls=":", lw=1.2, label="teto do dimmer (99 %)")
    ax.set_ylim(-3, 105)
    ax.set_ylabel("potência da resistência [%]")
    ax.set_xlabel("tempo desde a carga [s]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=9, loc="upper right", ncol=2)
    ax.set_title("Saída do atuador: média ± 1σ dos lotes; linha pontilhada vertical = FC médio")
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)


def _f(v, casas: int = 2) -> str:
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return "—"
    return f"{v:.{casas}f}" if isinstance(v, (int, float, np.floating)) else str(v)


def estatisticas(torras: list[dict]) -> list[dict]:
    linhas = []
    for key, label in METRICAS:
        vals = [r["res"].get(key) for r in torras]
        if all(v is None for v in vals):
            continue
        d = describe([float(v) if v is not None else math.nan for v in vals])
        linhas.append({"metrica": label, **d})
    n = len(torras)
    ac = [r["res"].get("fc_source") == "acustico" for r in torras]
    linhas.append({"metrica": "FC detectado pela acústica [%]", "n": n,
                   "mean": 100.0 * sum(ac) / n, "std": math.nan, "cv_pct": math.nan})
    linhas.append({"metrica": "FC por fallback (acústica não detectou) [%]", "n": n,
                   "mean": 100.0 * (n - sum(ac)) / n, "std": math.nan, "cv_pct": math.nan})
    cor = [r["res"].get("drop_reason") == "COLOR" for r in torras]
    linhas.append({"metrica": "Corte por cor (COLOR) [%]", "n": n, "mean": 100.0 * sum(cor) / n,
                   "std": math.nan, "cv_pct": math.nan})
    return linhas


def tabela_md(por_perfil: dict[str, list[dict]], stats: dict[str, list[dict]]) -> str:
    md = ["# Resultados dos lotes", "",
          "IAE = Σ|SP−BT|·Ts (eq. 7); MIAE = IAE da torra / tempo de torra; erro médio e IAE após 60 s "
          "descontam o transitório da carga (RNF-01 ≤ 1,5 °C). σ amostral (n−1).", ""]
    for perfil, torras in por_perfil.items():
        if not torras:
            continue
        md += [f"## {perfil} ({COR_ALVO[perfil]}), n = {len(torras)}", "",
               "| Lote | IAE [°C·s] | MIAE [°C] | Erro médio >60 s [°C] | FC [s] | FC origem | BT FC [°C] "
               "| Total [s] | DTR | Corte | L* final |",
               "|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in torras:
            x = r["res"]
            md.append(f"| {r['nome']} | {_f(x.get('iae_torra_c_s'), 0)} | {_f(x.get('miae_c'))} "
                      f"| {_f(x.get('mean_abs_err_c'))} | {_f(x.get('fc_time_s'), 0)} | {x.get('fc_source') or '—'} "
                      f"| {_f(x.get('fc_bt_c'), 1)} | {_f(x.get('drop_time_s'), 0)} | {_f(x.get('dtr'), 3)} "
                      f"| {x.get('drop_reason') or '—'} | {_f(x.get('final_L'), 1)} |")
        md += ["", "Detector acústico (SNR = pico por segundo da relação banda/piso):", "",
               "| Lote | Limiar | Arme [s] | BT arme [°C] | SNR máx. pré-arme | SNR máx. pós-arme "
               "| s > limiar pré-arme | FC origem | FC após arme [s] |",
               "|---|---|---|---|---|---|---|---|---|"]
        for r in torras:
            x = r["res"]
            md.append(f"| {r['nome']} | {_f(r['limiar'])} | {_f(x.get('t_arme_s'), 0)} "
                      f"| {_f(x.get('bt_arme_c'), 1)} | {_f(x.get('snr_max_pre_arme'))} "
                      f"| {_f(x.get('snr_max_pos_arme'))} | {_f(x.get('s_acima_limiar_pre'), 0)} "
                      f"| {x.get('fc_source') or '—'} | {_f(x.get('fc_apos_arme_s'), 0)} |")
        md += ["", "| Métrica | n | μ | σ | CV [%] |", "|---|---|---|---|---|"]
        for s in stats[perfil]:
            md.append(f"| {s['metrica']} | {s['n']} | {_f(s['mean'], 3)} | {_f(s['std'], 3)} | {_f(s['cv_pct'], 2)} |")
        md.append("")
    return "\n".join(md) + "\n"


def lotes_df(por_perfil: dict[str, list[dict]]) -> pd.DataFrame:
    linhas = []
    for perfil, torras in por_perfil.items():
        for r in torras:
            d = {"perfil": perfil, "lote": r["nome"], "arquivo": r["arquivo"]}
            d.update({k: v for k, v in r["res"].items() if isinstance(v, (int, float, str, type(None)))})
            linhas.append(d)
    return pd.DataFrame(linhas)


# ---------------------------------------------------------------------------
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", type=Path, default=BASE_PADRAO,
                    help="pasta com as subpastas HTST/MTMT/LTLT (padrão: data/py_monitor_log/Torras_Oficiais)")
    ap.add_argument("--perfis", type=Path, default=HERE.parent / "profiles", help="pasta dos JSON dos perfis")
    ap.add_argument("--saida", type=Path, help="pasta de saída (padrão: <base>/resultados)")
    ap.add_argument("--limiar", type=float, help="limiar do crack (threshold) se o log não tiver o STATUS")
    ap.add_argument("--settle", type=float, default=60.0, help="s ignorados após a carga no erro médio")
    ap.add_argument("--ror-ylim", type=float, nargs=2, default=(-5.0, 35.0), metavar=("MIN", "MAX"))
    ap.add_argument("--incluir-incompletas", action="store_true", help="mantém torras sem DROP")
    args = ap.parse_args(argv)

    base = args.base.resolve()
    saida = (args.saida or base / "resultados")
    saida.mkdir(parents=True, exist_ok=True)

    por_perfil: dict[str, list[dict]] = {}
    esperadas: dict[str, tuple] = {}
    alvos_l: dict[str, float | None] = {}
    for perfil in PERFIS:
        pasta = achar_pasta(base, perfil)
        js = args.perfis / f"{perfil.lower()}.json"
        if pasta is None:
            print(f"{perfil}: pasta não encontrada em {base}, pulando")
            continue
        print(f"{perfil}: lendo {pasta}")
        torras = carregar_torras(pasta, perfil, args.settle, args.incluir_incompletas, args.limiar)
        if not torras:
            print(f"  nenhuma torra completa em {pasta}")
            continue
        por_perfil[perfil] = torras
        if js.exists():
            pj = json.loads(js.read_text(encoding="utf-8"))
            esperadas[perfil] = curva_esperada(pj)
            alvos_l[perfil] = pj.get("drop_l_star") or None
        else:
            print(f"  [aviso] {js} não existe: sem curva esperada para {perfil}")
            esperadas[perfil] = (np.array([0.0]), np.array([np.nan]))
        print(f"  {len(torras)} torras: {', '.join(r['nome'] for r in torras)}")

    if not por_perfil:
        print("nenhuma torra encontrada; confira as subpastas HTST/MTMT/LTLT", file=sys.stderr)
        return 1

    for perfil, torras in por_perfil.items():
        png = saida / f"comparacao_{perfil}.png"
        plot_perfil(perfil, torras, esperadas[perfil], tuple(args.ror_ylim), png)
        print(f"gráfico salvo em {png}")
        png = saida / f"snr_{perfil}.png"
        plot_snr(perfil, torras, png)
        print(f"gráfico salvo em {png}")
        png = saida / f"cor_{perfil}.png"
        plot_cor_perfil(perfil, torras, alvos_l.get(perfil), png)
        print(f"gráfico salvo em {png}")
        png = saida / f"potencia_{perfil}.png"
        plot_pot_perfil(perfil, torras, png)
        print(f"gráfico salvo em {png}")
    png = saida / "media_perfis.png"
    plot_medias(por_perfil, esperadas, tuple(args.ror_ylim), png)
    print(f"gráfico salvo em {png}")
    png = saida / "cor_media_perfis.png"
    plot_cor_medias(por_perfil, alvos_l, png)
    print(f"gráfico salvo em {png}")
    png = saida / "potencia_media_perfis.png"
    plot_pot_medias(por_perfil, png)
    print(f"gráfico salvo em {png}")

    stats = {p: estatisticas(t) for p, t in por_perfil.items()}
    md = tabela_md(por_perfil, stats)
    (saida / "tabela_resultados.md").write_text(md, encoding="utf-8")
    lotes_df(por_perfil).to_csv(saida / "lotes.csv", index=False)
    pd.DataFrame([{"perfil": p, **s} for p, ss in stats.items() for s in ss]).to_csv(
        saida / "estatisticas.csv", index=False)
    print(md)
    print(f"tabelas salvas em {saida}")
    return 0


if __name__ == "__main__":
    sys.exit(main())