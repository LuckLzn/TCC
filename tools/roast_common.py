"""Funções compartilhadas pelas ferramentas de análise do torrador.

- Leitura dos CSV gravados pelo serial_logger.py (modo LOG do firmware).
- Modelo FOPDT, simulação discreta do PID (idêntica à do firmware) e sintonia.
- Métricas da Fase 4: IAE (eq. 7), erro médio, DTR, estatística lote a lote.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import pandas as pd

LOG_COLUMNS = [
    "t_ms", "state", "bt", "sp", "ror", "heater", "fan", "hue", "sat", "val", "L", "a", "b",
    "cam_ok", "pops", "armed", "snr", "event", "drop", "roast_s", "dev_s", "dtr", "fc_s", "fault",
    # Diagnóstico da câmera (última linha $CAM): quadros válidos e capturados na janela de
    # 1 s (cam_n = 0: frame_nok, cor repetida), fração de pixels úteis e idade da linha (UART).
    "cam_n", "cam_ntot", "cam_vf", "cam_link_ms",
    # Acumulados desde o boot do controlador: linhas $CAM corrompidas e reinícios da câmera.
    "cam_bad", "cam_rst",
]
ROAST_STATES = ("DRYING", "MAILLARD", "DEVELOPMENT")


# ---------------------------------------------------------------------------
# Leitura de logs
# ---------------------------------------------------------------------------
def parse_log_line(line: str, columns: list[str] | None = None) -> dict | None:
    """Converte uma linha 'D,...' do firmware em dicionário. Outras linhas -> None."""
    line = line.strip()
    if not line.startswith("D,"):
        return None
    cols = columns or LOG_COLUMNS
    parts = line[2:].split(",")
    if len(parts) != len(cols):
        return None
    row: dict = {}
    for k, v in zip(cols, parts):
        if k in ("state", "event", "drop", "fault"):
            row[k] = v
        else:
            try:
                row[k] = float(v)
            except ValueError:
                return None
    return row


def load_log(path: str | Path) -> pd.DataFrame:
    """Lê um CSV do logger. Adiciona a coluna t (s) relativa à 1ª amostra."""
    df = pd.read_csv(path, comment="#", keep_default_na=False, na_values=[""])
    for col in ("state", "event", "drop", "fault"):
        if col in df.columns:
            df[col] = df[col].fillna("").astype(str)
    df["t"] = (df["t_ms"] - df["t_ms"].iloc[0]) / 1000.0
    return df


def event_time(df: pd.DataFrame, *names: str) -> float | None:
    """Tempo (coluna t) da primeira linha com um dos eventos informados."""
    hit = df[df["event"].isin(names)]
    return float(hit["t"].iloc[0]) if len(hit) else None


# ---------------------------------------------------------------------------
# Modelo FOPDT
# ---------------------------------------------------------------------------
@dataclass
class Fopdt:
    k: float      # ganho estático [°C/%]
    tau: float    # constante de tempo [s]
    theta: float  # tempo morto [s]
    t_amb: float = 25.0

    def to_dict(self) -> dict:
        return asdict(self)


def fopdt_step(t: np.ndarray, k: float, tau: float, theta: float, du: float, y0: float) -> np.ndarray:
    """Resposta ao degrau de amplitude du aplicada em t = 0."""
    ts = np.clip(np.asarray(t, dtype=float) - theta, 0.0, None)
    return y0 + k * du * (1.0 - np.exp(-ts / tau))


class FopdtPlant:
    """Planta discreta (Euler) com atraso, igual à usada no teste nativo em C++."""

    def __init__(self, m: Fopdt, ts: float = 1.0, temp0: float | None = None):
        self.m = m
        self.ts = ts
        self.temp = m.t_amb if temp0 is None else temp0
        self.buf = [0.0] * max(int(round(m.theta / ts)), 0)

    def step(self, u: float, sink: float = 0.0) -> float:
        """sink: calor absorvido pelos grãos frios, em °C equivalentes de K·u."""
        self.buf.append(u)
        u_eff = self.buf.pop(0)
        self.temp += self.ts * (self.m.k * u_eff + self.m.t_amb - self.temp - sink) / self.m.tau
        return self.temp


# ---------------------------------------------------------------------------
# PID discreto (espelho de firmware/lib/roaster_core/src/pid.cpp)
# ---------------------------------------------------------------------------
@dataclass
class Gains:
    kp: float
    ki: float
    kd: float = 0.0

    def command(self) -> str:
        return f"GAINS;{self.kp:.4f};{self.ki:.5f};{self.kd:.4f}"


class Pid:
    def __init__(self, g: Gains, ts: float = 1.0, out_min: float = 0.0, out_max: float = 100.0,
                 i_band: float = 0.0):
        self.g, self.ts, self.lo, self.hi = g, ts, out_min, out_max
        self.i_band = i_band  # integra só com |e| <= i_band (0 = sempre), como setIntegralBand
        self.i = 0.0
        self.prev_pv: float | None = None

    def reset(self, pv: float) -> None:
        self.i = 0.0
        self.prev_pv = pv

    def update(self, sp: float, pv: float, ff: float = 0.0) -> float:
        e = sp - pv
        p = self.g.kp * e
        d = 0.0 if self.prev_pv is None else -self.g.kd * (pv - self.prev_pv) / self.ts
        self.prev_pv = pv
        i_cand = self.i + self.g.ki * self.ts * e
        u_cand = ff + p + i_cand + d
        out_of_band = self.i_band > 0 and abs(e) > self.i_band
        if not ((u_cand > self.hi and e > 0) or (u_cand < self.lo and e < 0) or out_of_band):
            self.i = i_cand
        return float(min(max(ff + p + self.i + d, self.lo), self.hi))


def feedforward(m: Fopdt, sp: float, dsp_dt: float) -> float:
    if m.k <= 0:
        return 0.0
    return (sp - m.t_amb + m.tau * dsp_dt) / m.k


# ---------------------------------------------------------------------------
# Sintonia
# ---------------------------------------------------------------------------
def tune(m: Fopdt, method: str) -> Gains:
    """Ganhos a partir do FOPDT. Métodos: zn, cc, simc (PI) e zn_pid, cc_pid."""
    k, tau, th = m.k, m.tau, max(m.theta, 1e-3)
    r = th / tau
    if method == "zn":  # Ziegler-Nichols (curva de reação), PI
        kc, ti, td = 0.9 * tau / (k * th), th / 0.3, 0.0
    elif method == "zn_pid":
        kc, ti, td = 1.2 * tau / (k * th), 2.0 * th, 0.5 * th
    elif method == "cc":  # Cohen-Coon, PI
        kc = (1 / k) * (1 / r) * (0.9 + r / 12)
        ti = th * (30 + 3 * r) / (9 + 20 * r)
        td = 0.0
    elif method == "cc_pid":
        kc = (1 / k) * (1 / r) * (4 / 3 + r / 4)
        ti = th * (32 + 6 * r) / (13 + 8 * r)
        td = th * 4 / (11 + 2 * r)
    elif method == "simc":  # Skogestad SIMC, PI com tau_c = theta
        tau_c = th
        kc = tau / (k * (tau_c + th))
        ti = min(tau, 4 * (tau_c + th))
        td = 0.0
    else:
        raise ValueError(f"método desconhecido: {method}")
    return Gains(kp=kc, ki=kc / ti, kd=kc * td)


METHODS = ["zn", "zn_pid", "cc", "cc_pid", "simc"]


# ---------------------------------------------------------------------------
# Perfis e simulação de uma torra
# ---------------------------------------------------------------------------
def profile_setpoint(points: list[list[float]], t: float) -> tuple[float, float]:
    """SP(t) e dSP/dt por interpolação linear (mesma regra do firmware)."""
    ts = [p[0] for p in points]
    ys = [p[1] for p in points]
    if t <= ts[0]:
        return ys[0], 0.0
    for i in range(1, len(ts)):
        if t < ts[i]:
            slope = (ys[i] - ys[i - 1]) / (ts[i] - ts[i - 1])
            return ys[i - 1] + slope * (t - ts[i - 1]), slope
    return ys[-1], 0.0


@dataclass
class SimResult:
    t: np.ndarray
    bt: np.ndarray
    sp: np.ndarray
    u: np.ndarray
    fc_time: float | None
    drop_time: float | None
    iae: float
    mean_abs_err: float
    max_abs_err: float
    dtr: float
    u_tv: float  # variação total da potência (esforço/"nervosismo" do atuador) [%]
    drop_reason: str = "DTR"  # DTR (teto), COLOR ou MAX_TEMP


def bean_l_star(bt: float) -> float:
    """L* da câmera em função da BT no desenvolvimento: ≈ −0,5 L* por °C, L* 25 a ~209 °C.

    Ajuste das torras MTMT e LTLT de 17/11/2026 (−0,50 e −0,53 L*/°C; L* 25 a 209,8 e 208,5 °C).
    """
    return 25.0 - 0.5 * (bt - 209.0)


def simulate_roast(profile: dict, plant: Fopdt, model: Fopdt, gains: Gains,
                   fc_temp: float = 200.0, charge_temp: float | None = None, settle_s: float = 60.0,
                   use_ff: bool = True, t_max: float = 1800.0, noise_c: float = 0.25,
                   seed: int = 1, bean_sink: float = 90.0, charge_tau_s: float = 20.0,
                   l_noise: float = 0.4, color_samples: int = 5,
                   color_min_dtr: float | None = None) -> SimResult:
    """Simula do CHARGE até o DROP. O FC é marcado quando a BT cruza fc_temp.

    Espelha o firmware: a leitura parte da temperatura de carga (padrão: charge_temp_c
    do perfil) e cai pelo calor absorvido pelos grãos (bean_sink·exp(−t/30 s), como nas
    torras de 16 e 17/11/2026); o SP parte da BT e converge para a curva com
    charge_tau_s; o feedforward usa a inclinação da curva.
    A medição imita o MAX6675: ruído gaussiano (noise_c) e quantização de 0,25 °C.
    Corte como no firmware: DTR alvo (teto), depois cor (L* de bean_l_star com ruído
    l_noise, color_samples leituras seguidas no alvo e DTR >= color_min_dtr), depois BT máx.
    """
    rng = np.random.default_rng(seed)
    if charge_temp is None:
        charge_temp = float(profile.get("charge_temp_c", profile["points"][0][1]))
    pl = FopdtPlant(plant, temp0=charge_temp)
    pid = Pid(gains)
    pid.reset(charge_temp)
    charge_offset = charge_temp - profile_setpoint(profile["points"], 0.0)[0]
    pts = profile["points"]
    dev_ror = profile["dev_ror_c_per_min"] / 60.0
    dtr_target = profile["dtr_target"]
    max_bt = profile["drop_max_bt_c"]
    l_target = profile.get("drop_l_star", 0.0)
    if color_min_dtr is None:
        color_min_dtr = profile.get("color_min_dtr", 0.10)
    t_fc = bt_fc = None
    drop = None
    drop_reason = "DTR"
    color_hits = 0
    rows = []
    t = 0.0
    while t < t_max:
        bt = pl.temp + (rng.normal(0.0, noise_c) if noise_c > 0 else 0.0)
        if noise_c > 0:
            bt = round(bt / 0.25) * 0.25
        if t_fc is None and bt >= min(fc_temp, profile.get("fc_fallback_temp_c", fc_temp)):
            t_fc, bt_fc = t, bt  # FC acústico em fc_temp ou fallback por temperatura do perfil
        if t_fc is None:
            sp, slope = profile_setpoint(pts, t)
            if charge_tau_s > 0 and t < 8 * charge_tau_s:
                sp += charge_offset * math.exp(-t / charge_tau_s)
        else:
            sp = min(bt_fc + dev_ror * (t - t_fc), max_bt)
            slope = dev_ror if sp < max_bt else 0.0
            dtr_now = (t - t_fc) / t
            l_star = bean_l_star(bt) + (rng.normal(0.0, l_noise) if l_noise > 0 else 0.0)
            color_hits = color_hits + 1 if l_target > 0 and l_star <= l_target else 0
            if t - t_fc >= dtr_target * t_fc / (1 - dtr_target):
                drop, drop_reason = t, "DTR"
            elif color_hits >= color_samples and dtr_now >= color_min_dtr:
                drop, drop_reason = t, "COLOR"
            elif bt >= max_bt:
                drop, drop_reason = t, "MAX_TEMP"
        ff = feedforward(model, sp, slope) if use_ff else 0.0
        u = pid.update(sp, bt, ff)
        rows.append((t, bt, sp, u))
        if drop is not None:
            break
        pl.step(u, bean_sink * math.exp(-t / 30.0) if t_fc is None else 0.0)
        t += 1.0
    arr = np.array(rows)
    tt, bt, sp, u = arr.T
    mask = tt >= settle_s
    err = np.abs(sp[mask] - bt[mask])
    dtr = (drop - t_fc) / drop if drop and t_fc is not None else 0.0
    return SimResult(tt, bt, sp, u, t_fc, drop, float(err.sum()), float(err.mean()),
                     float(err.max()), dtr, float(np.abs(np.diff(u)).sum()), drop_reason)


# ---------------------------------------------------------------------------
# Métricas da Fase 4
# ---------------------------------------------------------------------------
def iae(sp: np.ndarray, pv: np.ndarray, ts: float = 1.0) -> float:
    """Eq. (7): IAE = sum |e(k)| * Ts."""
    return float(np.sum(np.abs(np.asarray(sp) - np.asarray(pv))) * ts)


def describe(values: list[float]) -> dict:
    """Média, desvio padrão amostral e coeficiente de variação (%)."""
    v = np.asarray([x for x in values if x is not None and not math.isnan(x)], dtype=float)
    if len(v) == 0:
        return {"n": 0, "mean": math.nan, "std": math.nan, "cv_pct": math.nan}
    mean = float(v.mean())
    std = float(v.std(ddof=1)) if len(v) > 1 else 0.0
    cv = 100.0 * std / abs(mean) if mean else math.nan
    return {"n": int(len(v)), "mean": mean, "std": std, "cv_pct": cv}
