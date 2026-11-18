import json
import math
from pathlib import Path

import pandas as pd
import pytest

import gen_profiles
from analyze_roast import analyze
from batch_stats import summarize, to_markdown
from roast_common import LOG_COLUMNS, describe, iae, load_log, parse_log_line

ROOT = Path(__file__).resolve().parents[2]


def make_log(path: Path, fc_event="FC", offset=2.0, hue_end=25.0, drop="DTR"):
    """Log sintético: carga em t=10 s, FC em t=410 s, DROP em t=510 s, erro constante `offset`."""
    rows = []
    for i in range(600):
        t = float(i)
        state, event = "PREHEAT", ""
        if i == 10:
            event = "CHARGE"
        if i >= 10:
            state = "DRYING" if i < 200 else ("MAILLARD" if i < 410 else "DEVELOPMENT")
        if i == 410:
            event = fc_event
        if i >= 510:
            state = "COOLING"
        if i == 510:
            event, state = "DROP", "COOLING"
        sp = 100.0 + 0.2 * i
        row = {c: 0 for c in LOG_COLUMNS}
        row.update(t_ms=1000 * i + 5000, state=state, bt=sp - offset, sp=sp, event=event,
                   drop=drop if event == "DROP" else "", fault="NONE", cam_ok=1,
                   cam_n=4, cam_ntot=5, cam_vf=0.8, cam_link_ms=200,
                   hue=hue_end if i > 400 else 60.0, L=50.0 if i < 100 else 30.0)
        if i in (300, 301, 450):  # janelas sem quadro válido: cor repetida, sem cam_nok
            row.update(cam_n=0, cam_vf=0.0, hue=99.0)
        row.update(cam_rst=1 if i >= 420 else 0, cam_bad=3 if i >= 300 else 1)
        rows.append(row)
    pd.DataFrame(rows, columns=LOG_COLUMNS).to_csv(path, index=False)
    return path


def test_parse_log_line():
    line = "D," + ",".join(["1000", "DRYING"] + ["1.5"] * 15 + ["", ""] + ["1"] * 4 + ["NONE"]
                           + ["3", "4", "0.85", "120", "2", "0"])
    row = parse_log_line(line)
    assert row["state"] == "DRYING" and row["bt"] == 1.5 and row["event"] == ""
    assert row["cam_n"] == 3 and row["cam_link_ms"] == 120
    assert parse_log_line("# comentario") is None
    assert parse_log_line("D,1,2") is None


def test_iae_and_describe():
    assert iae([10, 10, 10], [9, 11, 10]) == 2.0
    d = describe([10.0, 12.0, 14.0])
    assert d["mean"] == 12.0 and d["std"] == 2.0 and d["cv_pct"] == pytest.approx(100 * 2 / 12)
    assert describe([])["n"] == 0


def test_analyze_metrics(tmp_path):
    df = load_log(make_log(tmp_path / "a.csv"))
    r = analyze(df, settle_s=60, mass_in=50, mass_out=42.5, fc_manual_s=395)
    n_track = 510 - 70  # linhas de torra após os 60 s de acomodação (t = 70..509)
    assert r["iae_c_s"] == pytest.approx(2.0 * n_track)
    assert r["mean_abs_err_c"] == pytest.approx(2.0)
    assert r["fc_time_s"] == 400 and r["fc_source"] == "acustico"
    assert r["drop_time_s"] == 500
    assert r["dtr"] == pytest.approx(100 / 500)
    assert r["mass_loss_pct"] == pytest.approx(15.0)
    assert r["fc_error_s"] == 5
    assert r["final_hue"] == pytest.approx(25.0)
    assert r["l_verde"] == pytest.approx(50.0)  # grão verde: 15 a 45 s após a carga
    assert r["preaq_overshoot_c"] == pytest.approx(-2.0)  # BT 2 °C abaixo do SP no pré-aquecimento


def test_analyze_camera_diagnostics(tmp_path):
    df = load_log(make_log(tmp_path / "c.csv"))
    r = analyze(df, settle_s=60)
    assert r["cam_nok_s"] == 0
    assert r["cam_frame_nok_s"] == 3
    assert r["cam_link_gap_s"] == 0
    assert r["cam_resets"] == 1 and r["cam_bad_lines"] == 2
    assert r["tp_time_s"] is not None and r["tp_bt_c"] == min(df.loc[df["state"] == "DRYING", "bt"])
    assert r["final_hue"] == 25.0  # janela repetida (hue=99) fica fora da cor final


def test_batch_stats_and_detection_rate(tmp_path):
    make_log(tmp_path / "l1.csv", hue_end=25.0)
    make_log(tmp_path / "l2.csv", hue_end=27.0)
    make_log(tmp_path / "l3.csv", fc_event="FC_FALLBACK", hue_end=26.0, drop="COLOR")
    ann = pd.DataFrame({
        "arquivo": ["l1.csv", "l2.csv", "l3.csv"], "perfil": ["MTMT"] * 3,
        "massa_verde_g": [50, 50, 50], "massa_torrada_g": [42.5, 42.0, float("nan")],
        "fc_manual_s": [405, 440, 400],
    })
    roasts, stats = summarize(ann, tmp_path, tol_s=15)
    assert roasts["fc_detect_ok"].tolist() == [True, False, False]  # 2º fora da tolerância, 3º fallback
    hue = stats[stats["metrica"].str.startswith("Matiz")].iloc[0]
    assert hue["mean"] == pytest.approx(26.0) and hue["std"] == pytest.approx(1.0)
    loss = stats[stats["metrica"].str.startswith("Perda")].iloc[0]
    assert loss["n"] == 2  # massa ausente não entra na estatística
    rate = stats[stats["metrica"].str.startswith("Acerto")].iloc[0]
    assert rate["mean"] == pytest.approx(100 / 3)
    color = stats[stats["metrica"].str.startswith("Corte por cor")].iloc[0]
    assert color["mean"] == pytest.approx(100 / 3)
    assert "| MTMT |" in to_markdown(stats)


def test_profiles_are_valid_and_header_is_current():
    for f in (ROOT / "profiles").glob("*.json"):
        gen_profiles.validate(json.loads(f.read_text(encoding="utf-8")), f.name)
    profiles = [gen_profiles.load_profile(f) for f in sorted((ROOT / "profiles").glob("*.json"))]
    profiles.sort(key=lambda p: gen_profiles.ORDER.index(p["name"]))
    assert gen_profiles.render(profiles) == gen_profiles.OUT.read_text(encoding="utf-8"), \
        "rode python tools/gen_profiles.py"


def test_profile_validation_rejects_bad_input():
    bad = json.loads((ROOT / "profiles" / "mtmt.json").read_text(encoding="utf-8"))
    bad["points"] = [[0, 100], [0, 120]]
    with pytest.raises(ValueError):
        gen_profiles.validate(bad)
    bad = json.loads((ROOT / "profiles" / "mtmt.json").read_text(encoding="utf-8"))
    bad["points"][-1][1] = 260
    with pytest.raises(ValueError):
        gen_profiles.validate(bad)


def test_color_targets_light_medium_dark_and_cut_by_color():
    """HTST clara, MTMT média, LTLT escura: alvos distintos e a cor corta antes do teto de DTR."""
    from roast_common import Fopdt, simulate_roast, tune
    prof = {n: json.loads((ROOT / "profiles" / f"{n}.json").read_text(encoding="utf-8"))
            for n in ("htst", "mtmt", "ltlt")}
    assert prof["htst"]["drop_l_star"] > prof["mtmt"]["drop_l_star"] > prof["ltlt"]["drop_l_star"] > 0
    m = Fopdt(2.8927, 78.93, 5.13)
    for p in prof.values():
        r = simulate_roast(p, m, m, tune(m, "simc"), fc_temp=199.0)
        assert r.drop_reason == "COLOR", p["name"]
        assert p["color_min_dtr"] <= r.dtr < p["dtr_target"], p["name"]
