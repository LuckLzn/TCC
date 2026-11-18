import numpy as np
import pandas as pd
import pytest

from identify_fopdt import find_step, identify
from roast_common import Fopdt, FopdtPlant, Gains, Pid, fopdt_step, simulate_roast, tune


def step_log(k=2.4, tau=80.0, theta=7.0, du=60.0, noise=0.25, pre=30, n=900, seed=0):
    rng = np.random.default_rng(seed)
    plant = FopdtPlant(Fopdt(k, tau, theta, 26.0))
    t, bt, heater = [], [], []
    for i in range(n):
        u = 0.0 if i < pre else du
        y = plant.temp + rng.normal(0, noise)
        t.append(i * 1000)
        bt.append(round(y / 0.25) * 0.25)
        heater.append(u)
        plant.step(u)
    df = pd.DataFrame({"t_ms": t, "bt": bt, "heater": heater})
    df["t"] = (df["t_ms"] - df["t_ms"].iloc[0]) / 1000.0
    return df


def test_find_step():
    assert find_step(np.array([0, 0, 0, 60, 60])) == (3, 60.0)
    with pytest.raises(ValueError):
        find_step(np.zeros(10))


def test_identify_recovers_parameters():
    res = identify(step_log())
    m = res["least_squares"]
    assert m.k == pytest.approx(2.4, rel=0.03)
    assert m.tau == pytest.approx(80.0, rel=0.08)
    assert m.theta == pytest.approx(7.0, abs=2.0)
    assert res["y0"] == pytest.approx(26.0, abs=0.5)
    # método dos dois pontos: mais grosseiro, mas na mesma ordem de grandeza
    assert res["two_point"].tau == pytest.approx(80.0, rel=0.3)


def test_fopdt_step_shape():
    t = np.array([0.0, 5.0, 10.0, 10.0 + 50.0, 1e4])
    y = fopdt_step(t, 2.0, 50.0, 10.0, 10.0, 20.0)
    assert y[0] == y[1] == y[2] == 20.0
    assert y[3] == pytest.approx(20.0 + 20.0 * (1 - np.exp(-1)))
    assert y[4] == pytest.approx(40.0)


@pytest.mark.parametrize("method", ["zn", "zn_pid", "cc", "cc_pid", "simc"])
def test_tuning_methods_give_positive_gains(method):
    g = tune(Fopdt(2.6, 90.0, 8.0), method)
    assert g.kp > 0 and g.ki > 0 and g.kd >= 0


def test_simc_values():
    g = tune(Fopdt(2.6, 90.0, 8.0), "simc")
    assert g.kp == pytest.approx(90.0 / (2.6 * 16.0))
    assert g.ki == pytest.approx(g.kp / 64.0)


def test_pid_anti_windup_matches_firmware_semantics():
    pid = Pid(Gains(1.0, 1.0))
    pid.reset(0.0)
    for _ in range(100):
        pid.update(200.0, 0.0)
    assert pid.i <= 100.0
    assert pid.update(0.0, 10.0) < 100.0


def test_simulated_roast_meets_rnf01_with_simc_and_feedforward():
    import json
    from pathlib import Path

    prof = json.loads((Path(__file__).resolve().parents[2] / "profiles" / "mtmt.json").read_text())
    m = Fopdt(2.6, 90.0, 8.0)
    # Só o DTR: o corte por cor é testado em test_analysis e a BT máxima não deve interferir.
    prof = {**prof, "drop_l_star": 0, "drop_max_bt_c": 250}
    r = simulate_roast(prof, m, m, tune(m, "simc"))
    assert r.mean_abs_err <= 1.5
    assert r.dtr == pytest.approx(prof["dtr_target"], abs=0.01)
    r_noff = simulate_roast(prof, m, m, tune(m, "simc"), use_ff=False)
    assert r_noff.iae > r.iae  # o feedforward melhora o rastreamento da rampa


def test_pid_integral_band_matches_firmware():
    pid = Pid(Gains(0.0, 0.5), i_band=8.0)
    pid.reset(0.0)
    pid.update(20.0, 0.0)          # fora da banda: congela
    assert pid.i == 0.0
    pid.update(8.0, 0.0)           # na borda: integra
    assert pid.i == pytest.approx(4.0)
    pid.update(30.0, 0.0)          # fora: mantém
    assert pid.i == pytest.approx(4.0)
