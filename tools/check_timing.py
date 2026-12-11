#!/usr/bin/env python3
"""
Auditoria de integridade temporal (RNF-02 e RNF-04) nos logs CSV oficiais.
Uso (a partir da raiz ou de ./tools/):
    python tools/check_timing.py
"""

import csv
from pathlib import Path
import statistics

# Lotes descartados na triagem operacional da Seção 5.2 (preserva n = 5 por perfil)
EXCLUDED_FILES = {
    "torra_20261119_235653.csv",  # LTLT: descolamento do módulo de LED
    "torra_20261126_001814.csv",  # HTST: 6ª batelada cronológica
    "torra_20261126_003218.csv",  # MTMT: 6ª batelada cronológica
}

PROFILES = ["HTST", "MTMT", "LTLT"]
JITTER_TOL_MS = 50.0  # limiar (ms) para sinalizar atraso ou perda de amostra


def load_t_ms(csv_path: Path) -> list[float]:
  """Extrai a coluna t_ms ignorando linhas vazias ou comentários (#)."""
  with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
    valid_lines = [
        line for line in f if line.strip() and not line.lstrip().startswith("#")
    ]

  reader = csv.DictReader(valid_lines)
  if not reader.fieldnames:
    raise ValueError(f"Cabeçalho inválido em {csv_path.name}")

  col_name = next(
      (c for c in reader.fieldnames if c.strip().lower() == "t_ms"),
      None,
  )
  if col_name is None:
    raise KeyError(
        f"Coluna 't_ms' ausente em {csv_path.name}. Colunas: {reader.fieldnames}"
    )

  return [
      float(row[col_name].strip())
      for row in reader
      if row.get(col_name) and row[col_name].strip()
  ]


def main() -> None:
  repo_root = Path(__file__).resolve().parent.parent
  base_dir = repo_root / "data" / "2. Oficial Roasting"

  if not base_dir.exists():
    raise FileNotFoundError(f"Diretório não encontrado: {base_dir}")

  all_dts: list[float] = []
  profile_dts: dict[str, list[float]] = {p: [] for p in PROFILES}
  total_files = 0
  total_outliers = 0
  non_monotonic = 0

  print(
      f"{'Perfil':<6} | {'Arquivo':<26} | {'Amostras':>8} | {'Dur.(s)':>7} | "
      f"{'dt_med(ms)':>10} | {'dt_std(ms)':>10} | {'Min/Max(ms)':>13} |"
      f" {'Deriva(ms)':>10}"
  )
  print("-" * 108)

  for profile in PROFILES:
    prof_dir = base_dir / profile
    csv_files = sorted(prof_dir.glob("*.csv"))

    for csv_file in csv_files:
      if csv_file.name in EXCLUDED_FILES:
        continue

      t = load_t_ms(csv_file)
      if len(t) < 2:
        continue

      dts = [t[i] - t[i - 1] for i in range(1, len(t))]
      nominal_dt = statistics.median(dts)

      mean_dt = statistics.mean(dts)
      std_dt = statistics.stdev(dts) if len(dts) > 1 else 0.0
      min_dt = min(dts)
      max_dt = max(dts)
      duration_s = (t[-1] - t[0]) / 1000.0
      drift_ms = (t[-1] - t[0]) - (len(dts) * nominal_dt)

      outliers = sum(1 for dt in dts if abs(dt - nominal_dt) > JITTER_TOL_MS)
      non_mono = sum(1 for dt in dts if dt <= 0)

      total_files += 1
      total_outliers += outliers
      non_monotonic += non_mono
      all_dts.extend(dts)
      profile_dts[profile].extend(dts)

      print(
          f"{profile:<6} | {csv_file.name:<26} | {len(t):>8d} |"
          f" {duration_s:>7.1f} | {mean_dt:>10.2f} | {std_dt:>10.2f} |"
          f" {min_dt:>5.0f}/{max_dt:<7.0f} | {drift_ms:>+10.1f}"
      )

  print("-" * 108)
  if not all_dts:
    print("Nenhum arquivo válido processado.")
    return

  global_mean = statistics.mean(all_dts)
  global_std = statistics.stdev(all_dts)
  global_min = min(all_dts)
  global_max = max(all_dts)

  print(f"\n=== CONSOLIDADO ({total_files} LOTES VALIDADOS) ===")
  print(f"Total de intervalos (Δt) : {len(all_dts)}")
  print(
      f"Passo médio global       : {global_mean:.2f} ± {global_std:.2f} ms"
  )
  print(
      f"Amplitude (Min / Max)    : {global_min:.1f} ms / {global_max:.1f} ms"
  )
  print(
      f"Amostras fora de ±{JITTER_TOL_MS:.0f} ms : {total_outliers}"
      f" ({total_outliers / len(all_dts) * 100:.3f}%)"
  )
  print(f"Inversões de relógio     : {non_monotonic}")

  print("\n=== POR PERFIL ===")
  for profile in PROFILES:
    p_dts = profile_dts[profile]
    if p_dts:
      print(
          f"{profile:<6}: {statistics.mean(p_dts):.2f} ±"
          f" {statistics.stdev(p_dts):.2f} ms (min={min(p_dts):.0f},"
          f" max={max(p_dts):.0f})"
      )


if __name__ == "__main__":
  main()