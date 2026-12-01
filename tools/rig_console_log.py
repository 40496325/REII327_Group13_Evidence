#!/usr/bin/env python3
"""Crane console (COM12) with a timestamped log - evidence for the integration tests.

Type console commands exactly as in idf.py monitor (TROLLEY PWM 40 30, LOAD WATCH 10,
PINTEST, ...). Every line sent and received is written with the PC time to

    Increment 4/results/integration/<test>/<YYYYMMDD_HHMMSS>/console.log

Local commands (not sent to the crane):
    :note <text>   write a NOTE line (what you measured on the scope / meter / tape)
    :mark <label>  write a MARK line (e.g. ":mark 10 kg hung")
    :q             quit

When you quit, the log is split into evidence files in the same folder:
    <TAG>.csv       one CSV per status line type (TROLLEY, TROLLEY_SIDES, DRIVE, MAGNET,
                    LOAD, ESTOP, LIGHT, AUTO, ...) with the PC time - plot or tabulate them
    notes.csv       every :note / :mark
    handshake.csv   every PINTEST step with the breakout terminal (A1.x / B1.x) added and
                    empty 'measured', 'pass' and 'initials' columns for the package owners

Close idf.py monitor and the dashboard first (one program per COM port).

    python rig_console_log.py --port COM12 --test hoist
    python rig_console_log.py --port COM12 --test pintest
    python rig_console_log.py --split <folder>        # re-split an existing console.log
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import re
import sys
import threading
from pathlib import Path

from breakout_map import label

HERE = Path(__file__).resolve().parent
DEFAULT_OUT = HERE.parent / "results" / "integration"
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
STATUS = re.compile(r"^RIG,([A-Z_]+(?:,[A-Z_]+)?),([a-z_0-9]+=.*)$")
PINTEST = re.compile(r"^RIG,PINTEST,(\d+)/(\d+),([^,]*),([^,]*),(.*)$")


def now() -> str:
    return dt.datetime.now().isoformat(timespec="milliseconds")


class Console:
    def __init__(self, port: str, baud: int, log_path: Path):
        import serial  # pyserial

        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.05
        self.ser.dtr = False  # no auto-reset when the port opens (same as the dashboard)
        self.ser.rts = False
        self.ser.open()
        self.log = log_path.open("a", encoding="utf-8")
        self.lock = threading.Lock()
        self.alive = True
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def write_log(self, kind: str, text: str) -> None:
        with self.lock:
            if self.log.closed:
                return
            self.log.write(f"{now()}\t{kind}\t{text}\n")
            self.log.flush()

    def _reader(self) -> None:
        buf = b""
        while self.alive:
            try:
                chunk = self.ser.read(512)
            except Exception as e:  # port unplugged / crane reset over USB
                if not self.alive:  # closed by us on quit
                    return
                self.write_log("ERR", f"serial read failed: {e}")
                print(f"\n!! serial read failed: {e}")
                self.alive = False
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = ANSI.sub("", raw.decode("utf-8", "replace")).strip()
                if line:
                    self.write_log("RX", line)
                    print(line)

    def send(self, text: str) -> None:
        self.write_log("TX", text)
        self.ser.write((text + "\n").encode())

    def close(self) -> None:
        self.alive = False
        self.thread.join(timeout=0.5)
        try:
            self.ser.close()
        finally:
            with self.lock:
                self.log.close()


def split(folder: Path) -> list[Path]:
    """console.log -> <TAG>.csv, notes.csv, handshake.csv. Returns the files written."""
    log = folder / "console.log"
    rows: dict[str, list[dict]] = {}
    notes, hand = [], []
    for raw in log.read_text(encoding="utf-8").splitlines():
        parts = raw.split("\t", 2)
        if len(parts) != 3:
            continue
        t, kind, text = parts
        if kind in ("NOTE", "MARK"):
            notes.append({"time": t, "kind": kind, "text": text})
            continue
        if kind != "RX":
            continue
        m = PINTEST.match(text)
        if m:
            n, total, pins, signal, rest = m.groups()   # rest = "<what is set>,<what to measure>"
            # v5.3.1 prints "A1.11=J7.9" and no commas inside the fields; v5.3.0 printed "J7.9"
            setv, expected = rest.split(",", 1) if rest.count(",") == 1 else (rest, "")
            hand.append({"time": t, "step": f"{n}/{total}",
                         "breakout": pins if re.search(r"[AB]1\.\d", pins) else label(pins),
                         "signal": signal, "set": setv, "expected": expected,
                         "measured": "", "pass": "", "initials": ""})
            continue
        m = STATUS.match(text)
        if not m:
            continue
        tag = m.group(1).replace(",", "_")
        rec = {"time": t}
        for kv in m.group(2).split(","):
            if "=" in kv:
                k, v = kv.split("=", 1)
                rec[k] = v
        rows.setdefault(tag, []).append(rec)

    written = []

    def dump(name: str, recs: list[dict]) -> None:
        if not recs:
            return
        keys: list[str] = []
        for r in recs:
            keys += [k for k in r if k not in keys]
        p = folder / name
        with p.open("w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(recs)
        written.append(p)

    for tag, recs in rows.items():
        dump(f"{tag}.csv", recs)
    dump("notes.csv", notes)
    dump("handshake.csv", hand)
    return written


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="crane console port, e.g. COM12")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--test", default="general",
                    help="test name -> results/integration/<test>/ (pintest, hoist, lateral, drive, magnet, reii, system)")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="results root")
    ap.add_argument("--split", type=Path, help="only split an existing session folder's console.log")
    a = ap.parse_args()

    if a.split:
        for p in split(a.split):
            print("wrote", p)
        return 0
    if not a.port:
        ap.error("--port is required (or --split <folder>)")

    folder = a.out / a.test / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    folder.mkdir(parents=True, exist_ok=True)
    con = Console(a.port, a.baud, folder / "console.log")
    con.write_log("NOTE", f"session start, test={a.test}, port={a.port}")
    print(f"Logging to {folder}\nType crane commands; ':note text', ':mark label', ':q' to quit.")
    try:
        while con.alive:
            try:
                line = input()
            except EOFError:
                break
            s = line.strip()
            if not s:
                continue
            if s in (":q", ":quit", ":exit"):
                break
            if s.startswith(":note "):
                con.write_log("NOTE", s[6:])
            elif s.startswith(":mark "):
                con.write_log("MARK", s[6:])
            else:
                con.send(s)
    except KeyboardInterrupt:
        pass
    finally:
        con.write_log("NOTE", "session end")
        con.close()
    for p in split(folder):
        print("wrote", p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
