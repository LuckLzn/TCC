#!/usr/bin/env python3
"""Gera o header C++ com os perfis de torra a partir dos JSON em profiles/.

Uso:
    python tools/gen_profiles.py            # lê profiles/*.json
    python tools/gen_profiles.py --check    # só valida, não escreve

O header gerado (firmware/lib/roaster_core/src/default_profiles.h) é usado pelo
firmware e pelos testes. Rode este script sempre que editar um perfil.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PROFILES_DIR = ROOT / "profiles"
OUT = ROOT / "firmware" / "lib" / "roaster_core" / "src" / "default_profiles.h"
MAX_POINTS = 16
ORDER = ["HTST", "MTMT", "LTLT"]

FIELDS = [
    "charge_temp_c", "fan_roast_pct", "fan_cool_pct", "dry_end_temp_c",
    "fc_arm_temp_c", "fc_fallback_temp_c", "dev_ror_c_per_min", "dtr_target",
    "drop_l_star", "drop_hue_deg", "drop_color_hold_s", "drop_max_bt_c", "drop_color_decay",
    "color_min_dtr",
]


def _no_duplicate_keys(pairs: list) -> dict:
    keys = [k for k, _ in pairs]
    dup = sorted({k for k in keys if keys.count(k) > 1})
    if dup:
        raise ValueError(f"chave repetida no JSON: {', '.join(dup)} (o último valor venceria em silêncio)")
    return dict(pairs)


def load_profile(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=_no_duplicate_keys)
    validate(data, path.name)
    return data


def validate(p: dict, src: str = "") -> None:
    def fail(msg: str) -> None:
        raise ValueError(f"{src}: {msg}")

    for key in ["name", "points", *FIELDS]:
        if key not in p:
            fail(f"campo obrigatório ausente: {key}")
    pts = p["points"]
    if not 2 <= len(pts) <= MAX_POINTS:
        fail(f"o perfil precisa de 2 a {MAX_POINTS} pontos")
    for (t0, _), (t1, _) in zip(pts, pts[1:]):
        if t1 <= t0:
            fail("os tempos dos pontos devem ser estritamente crescentes")
    if not 0 < p["dtr_target"] < 0.5:
        fail("dtr_target deve estar entre 0 e 0,5")
    if p["drop_max_bt_c"] <= p["fc_arm_temp_c"]:
        fail("drop_max_bt_c deve ser maior que fc_arm_temp_c")
    if p["fc_fallback_temp_c"] < p["fc_arm_temp_c"]:
        fail("fc_fallback_temp_c deve ser >= fc_arm_temp_c")
    if not 0 <= p["drop_l_star"] < 100:
        fail("drop_l_star deve estar entre 0 (desativado) e 100")
    if not 0 <= p["color_min_dtr"] < p["dtr_target"]:
        fail("color_min_dtr deve estar entre 0 e dtr_target")
    if p["drop_color_hold_s"] < 0:
        fail("drop_color_hold_s não pode ser negativo")
    # A curva descreve a torra inteira, a partir da carga: o primeiro ponto é a temperatura
    # de carga e o vale (turning point) faz parte do perfil.
    if abs(pts[0][1] - p["charge_temp_c"]) > 3:
        fail(f"a curva deve começar na carga: points[0] = {pts[0][1]} °C, "
             f"charge_temp_c = {p['charge_temp_c']} °C")
    if max(bt for _, bt in pts) >= 250:
        fail("nenhum ponto pode chegar ao limite de segurança de 250 °C")


def c_float(v: float) -> str:
    return f"{float(v):.3f}f"


def render(profiles: list[dict]) -> str:
    out = [
        "// ARQUIVO GERADO por tools/gen_profiles.py a partir de profiles/*.json.",
        "// Não edite à mão: altere o JSON e rode o script novamente.",
        "#pragma once",
        '#include "profile.h"',
        "",
        "namespace roaster {",
        "",
        "inline Profile makeProfile(const char* name, const ProfilePoint* pts, size_t n) {",
        "  Profile p;",
        "  p.name = name;",
        "  p.n_points = n > Profile::kMaxPoints ? Profile::kMaxPoints : n;",
        "  for (size_t i = 0; i < p.n_points; ++i) p.points[i] = pts[i];",
        "  return p;",
        "}",
        "",
    ]
    for p in profiles:
        ident = p["name"].lower()
        pts = ", ".join(f"{{{c_float(t)}, {c_float(bt)}}}" for t, bt in p["points"])
        out.append(f"// {p.get('description', '')}")
        out.append(f"inline Profile profile_{ident}() {{")
        out.append(f"  static const ProfilePoint pts[] = {{{pts}}};")
        out.append(f'  Profile p = makeProfile("{p["name"]}", pts, {len(p["points"])});')
        for f in FIELDS:
            out.append(f"  p.{f} = {c_float(p[f])};")
        out.append("  return p;")
        out.append("}")
        out.append("")
    out.append("// Busca por nome (sem diferenciar maiúsculas). Retorna false se não existir.")
    out.append("inline bool profileByName(const char* name, Profile& out) {")
    out.append("  auto eq = [](const char* a, const char* b) {")
    out.append("    for (; *a && *b; ++a, ++b)")
    out.append("      if ((*a | 0x20) != (*b | 0x20)) return false;")
    out.append("    return *a == *b;")
    out.append("  };")
    for p in profiles:
        ident = p["name"].lower()
        out.append(f'  if (eq(name, "{p["name"]}")) {{ out = profile_{ident}(); return true; }}')
    out.append("  return false;")
    out.append("}")
    out.append("")
    out.append("}  // namespace roaster")
    out.append("")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", action="store_true", help="só valida os JSON")
    ap.add_argument("--out", type=Path, default=OUT)
    args = ap.parse_args(argv)

    files = sorted(PROFILES_DIR.glob("*.json"))
    if not files:
        print("nenhum perfil encontrado em", PROFILES_DIR, file=sys.stderr)
        return 1
    profiles = [load_profile(f) for f in files]
    profiles.sort(key=lambda p: ORDER.index(p["name"]) if p["name"] in ORDER else len(ORDER))
    names = [p["name"].upper() for p in profiles]
    if len(set(names)) != len(names):
        print("nomes de perfil duplicados", file=sys.stderr)
        return 1
    if args.check:
        print("OK:", ", ".join(names))
        return 0
    args.out.write_text(render(profiles), encoding="utf-8")
    shown = args.out.relative_to(ROOT) if args.out.resolve().is_relative_to(ROOT) else args.out
    print(f"gerado {shown} com {len(profiles)} perfis: {', '.join(names)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
