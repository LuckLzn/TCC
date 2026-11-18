#!/usr/bin/env python3
"""Grava a telemetria do torrador (modo LOG do firmware) em CSV e envia comandos.

Exemplos:
    # Fase 1: ensaio ao degrau de 60 % por 20 min (grava data/degrau60_<data>.csv)
    python tools/serial_logger.py --port /dev/ttyUSB0 --step 60 --duration 1200 --label degrau60

    # Fase 4: torra autônoma do perfil MTMT (a torra termina sozinha em DONE)
    python tools/serial_logger.py --port COM5 --start MTMT --label mtmt_lote1

Enquanto grava, qualquer linha digitada no terminal é enviada ao torrador
(ex.: CHARGE, DROP, STATUS, CAM:INFO). Ctrl+C encerra e, por segurança, envia ABORT
se a resistência ainda estiver ligada.
"""
from __future__ import annotations

import argparse
import csv
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from roast_common import LOG_COLUMNS, parse_log_line

ROOT = Path(__file__).resolve().parent.parent


def open_port(port: str, baud: int):
    import serial  # pyserial

    ser = serial.serial_for_url(port, baud, timeout=0.2)  # aceita também socket:// e loop://
    time.sleep(2.0)  # a abertura da porta reinicia o ESP32 (DTR/RTS)
    ser.reset_input_buffer()
    return ser


def send(ser, cmd: str) -> None:
    ser.write((cmd.strip() + "\n").encode("ascii", errors="ignore"))
    ser.flush()


def stdin_forwarder(ser, stop: threading.Event) -> None:
    for line in sys.stdin:
        if stop.is_set():
            break
        if line.strip():
            send(ser, line)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="porta serial (ex.: /dev/ttyUSB0, COM5)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--label", default="torra", help="prefixo do arquivo CSV")
    ap.add_argument("--out", type=Path, default=ROOT / "data", help="pasta de saída")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--start", metavar="PERFIL", help="envia START;<PERFIL> (HTST, MTMT, LTLT)")
    g.add_argument("--step", type=float, metavar="PCT", help="ensaio ao degrau: STEP;<PCT>")
    ap.add_argument("--duration", type=float, default=0, help="encerra após N segundos (0 = sem limite)")
    ap.add_argument("--auto-charge", action="store_true",
                    help="envia CHARGE automaticamente quando o pré-aquecimento terminar")
    ap.add_argument("--cmd", action="append", default=[],
                    help="comando extra enviado antes de iniciar (pode repetir), ex.: --cmd 'GAINS;2;0.03;0'")
    args = ap.parse_args(argv)

    args.out.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = args.out / f"{args.label}_{stamp}.csv"

    ser = open_port(args.port, args.baud)
    send(ser, "MODE;LOG")
    for c in args.cmd:
        send(ser, c)
    if args.start:
        send(ser, f"START;{args.start}")
    elif args.step is not None:
        send(ser, f"STEP;{args.step}")

    stop = threading.Event()
    threading.Thread(target=stdin_forwarder, args=(ser, stop), daemon=True).start()

    columns = LOG_COLUMNS
    t0 = time.time()
    last_heater = 0.0
    last_state = ""
    charge_sent = False
    stable_s = 0  # segundos seguidos com a BT na banda da carga (PREHEAT)
    rows = 0
    print(f"gravando em {path} (Ctrl+C para parar)")
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(columns)
        try:
            while True:
                raw = ser.readline().decode("utf-8", errors="replace").strip()
                if raw.startswith("H,"):
                    columns = raw[2:].split(",")
                    continue
                if raw.startswith("#"):
                    print(raw)
                    continue
                row = parse_log_line(raw, columns)
                if row is not None:
                    w.writerow([row[c] for c in columns])
                    fh.flush()
                    rows += 1
                    last_heater = row.get("heater", 0.0)
                    state = row.get("state", "")
                    ev = row.get("event", "")
                    print(f"\r{state:<12} BT={row['bt']:6.1f}  SP={row['sp']:6.1f}  RoR={row['ror']:5.1f}"
                          f"  pot={row['heater']:5.1f}%  H={row['hue']:5.1f}  {ev:<12}", end="", flush=True)
                    if ev:
                        print()
                    stable_s = stable_s + 1 if state == "PREHEAT" and _preheat_in_band(row) else 0
                    if args.auto_charge and not charge_sent and stable_s >= PREHEAT_SETTLE_S:
                        send(ser, "CHARGE")
                        charge_sent = True
                    if args.start and state == "DONE" and last_state != "DONE":
                        print("\ntorra concluída")
                        break
                    if state == "FAULT" and last_state != "FAULT":
                        print(f"\nFALHA: {row.get('fault')}")
                    last_state = state
                if args.duration and time.time() - t0 >= args.duration:
                    print("\nduração atingida")
                    break
        except KeyboardInterrupt:
            print("\ninterrompido")
        finally:
            stop.set()
            if last_heater > 0.5 or args.step is not None:
                send(ser, "ABORT")
            ser.close()
    print(f"{rows} amostras gravadas em {path}")
    return 0


# Mesmo critério do firmware (FsmConfig::preheat_band_c / preheat_settle_s): BT a ±1,5 °C
# da carga por 60 s seguidos (linhas a 1 Hz). O CSV não traz a flag "pronto".
PREHEAT_BAND_C = 1.5
PREHEAT_SETTLE_S = 60


def _preheat_in_band(row: dict) -> bool:
    return abs(row["sp"] - row["bt"]) <= PREHEAT_BAND_C


if __name__ == "__main__":
    sys.exit(main())
