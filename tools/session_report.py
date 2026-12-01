#!/usr/bin/env python3
"""Turn one dashboard session into report / slide evidence (B6 "session summary").

    python session_report.py ..\\results\\dashboard\\20261127_101500
    python session_report.py --latest            # newest folder in results/dashboard/

Reads telemetry.csv (one row per 20 Hz command) and events.log written by the
dashboard, and writes next to them:

    summary.json   every number below, machine-readable
    SUMMARY.md     the same as tables to paste into the report
    link.png       RTT histogram + rolling loss (ICD Table 32: PER < 5 %, RTT < 4.15 ms)
    motion.png     trolley / hoist position and speed, load, currents, faults over time
    (one PNG per trolley run that reaches 1 m: run_<n>_trolley.png)

What it measures
  Link (FR12/FR13, ICD Table 32)   commands, ACKs, PER, RTT min/mean/p95/max, ARC,
                                   lost-link episodes (>= 10 missed ACKs) and their length
  Trolley runs (PT1, MCTR 1)       per run from rest: speed at 1 m from the departure point,
                                   peak speed, time to 1 m, mean acceleration 0 -> 90 % peak,
                                   stop distance after the command returned to 0
  Hoist runs (PT2, MCTR 2)         per run: travel, duration, mean speed, time for 1.6 m
  Magnet (gen. req. 2 / 4, FR11)   engage command -> 'holding' status time, release
                                   command -> current below 0.5 A time
  Stops (FR5 / gen. req. 5, FR14)  E-stop (health b1), soft stop (b0) and lost link:
                                   time from the event to both speeds = 0 in telemetry
  Faults                           every fault bit raised / cleared, from the telemetry

Telemetry is sampled at 20 Hz, so every time here has +/- 50 ms resolution; use the
oscilloscope procedures in the test documents where a requirement needs better.
Needs matplotlib for the PNGs (optional; the numbers are written without it).
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import statistics as st
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULTS = HERE.parent / "results" / "dashboard"

FAULTS = {0: "VFD overcurrent", 1: "Overload", 2: "Brake fault", 3: "Rail limit", 4: "Magnet fault",
          5: "Encoder fault", 6: "VFD fault", 7: "Wireless timeout"}
HEALTH = {0: "Link OK", 1: "E-stop", 2: "Auto", 3: "Brake clamped", 4: "VFD enabled"}
NUM = ("trolley_pos_mm", "hoist_pos_mm", "trolley_vel_mm_s", "hoist_vel_mm_s", "load_kg",
       "vfd_current_a", "magnet_current_a")
INT = ("magnet_status", "error_code", "fault_flags", "system_health", "tlm_seq_ack")


def load(folder: Path) -> list[dict]:
    rows = []
    with (folder / "telemetry.csv").open(newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            try:
                t = dt.datetime.fromisoformat(r["time"])
            except (KeyError, ValueError):
                continue
            d = {"t": t, "ack": r.get("ack") == "1", "rtt_us": _f(r.get("rtt_us")), "arc": _i(r.get("arc")),
                 "mode_flags": _i(r.get("mode_flags")) or 0, "trolley_cmd": _i(r.get("trolley_cmd")) or 0,
                 "hoist_cmd": _i(r.get("hoist_cmd")) or 0, "magnet_state": _i(r.get("magnet_state")) or 0}
            for k in NUM:
                d[k] = _f(r.get(k))
            for k in INT:
                d[k] = _i(r.get(k))
            rows.append(d)
    if not rows:
        raise SystemExit(f"no rows in {folder / 'telemetry.csv'}")
    t0 = rows[0]["t"]
    for d in rows:
        d["s"] = (d["t"] - t0).total_seconds()
    return rows


def _f(v):
    try:
        return float(v) if v not in (None, "") else None
    except ValueError:
        return None


def _i(v):
    try:
        return int(float(v)) if v not in (None, "") else None
    except ValueError:
        return None


def pct(vals, p):
    v = sorted(vals)
    if not v:
        return None
    k = (len(v) - 1) * p / 100
    lo, hi = int(k), min(int(k) + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def r2(x, n=2):
    return None if x is None else round(x, n)


# ----------------------------------------------------------------------------- link
def link_stats(rows):
    n = len(rows)
    ok = [d for d in rows if d["ack"]]
    rtt = [d["rtt_us"] / 1000 for d in ok if d["rtt_us"] is not None]
    arc = [d["arc"] for d in ok if d["arc"] is not None]
    episodes, run = [], []
    for d in rows:
        if not d["ack"]:
            run.append(d)
        else:
            if len(run) >= 10:
                episodes.append({"start_s": r2(run[0]["s"]), "missed": len(run),
                                 "length_s": r2(run[-1]["s"] - run[0]["s"] + 0.05)})
            run = []
    if len(run) >= 10:
        episodes.append({"start_s": r2(run[0]["s"]), "missed": len(run),
                         "length_s": r2(run[-1]["s"] - run[0]["s"] + 0.05), "open_at_end": True})
    dur = rows[-1]["s"] - rows[0]["s"]
    return {
        "duration_s": r2(dur, 1), "commands": n, "acks": len(ok),
        "per_pct": r2(100 * (n - len(ok)) / n, 3),
        "per_pct_excluding_lost_link_episodes": r2(
            100 * ((n - len(ok)) - sum(e["missed"] for e in episodes)) / max(1, n - sum(e["missed"] for e in episodes)), 3),
        "rate_hz": r2(n / dur if dur else 0, 2),
        "rtt_ms": {"min": r2(min(rtt), 3) if rtt else None, "mean": r2(st.mean(rtt), 3) if rtt else None,
                   "p95": r2(pct(rtt, 95), 3), "max": r2(max(rtt), 3) if rtt else None},
        "rtt_limit_ms": 4.15, "per_limit_pct": 5.0,
        "rtt_pass": bool(rtt) and max(rtt) < 4.15,
        "arc_histogram": {str(k): arc.count(k) for k in sorted(set(arc))},
        "lost_link_episodes": episodes,
    }


# ----------------------------------------------------------------------------- runs
def segments(rows, key):
    """Contiguous stretches with key != 0 (command held non-zero)."""
    out, cur = [], None
    for i, d in enumerate(rows):
        on = d[key] != 0
        if on and cur is None:
            cur = [i, i]
        elif on:
            cur[1] = i
        elif cur is not None:
            out.append(tuple(cur))
            cur = None
    if cur is not None:
        out.append(tuple(cur))
    return out


def valid(rows, i0, i1, k):
    return [d for d in rows[i0:i1 + 1] if d["ack"] and d[k] is not None]


def trolley_runs(rows):
    runs = []
    for n, (a, b) in enumerate(segments(rows, "trolley_cmd"), 1):
        v = valid(rows, a, min(len(rows) - 1, b + 60), "trolley_pos_mm")   # + 3 s to see the stop
        if len(v) < 5:
            continue
        p0 = v[0]["trolley_pos_mm"]
        t0 = rows[a]["s"]
        peak = max(abs(d["trolley_vel_mm_s"] or 0) for d in v)
        at1 = next((d for d in v if abs(d["trolley_pos_mm"] - p0) >= 1000), None)
        t90 = next((d for d in v if abs(d["trolley_vel_mm_s"] or 0) >= 0.9 * peak), None) if peak else None
        end_cmd = rows[b]["s"]
        after = [d for d in v if d["s"] >= end_cmd]
        stop = next((d for d in after if abs(d["trolley_vel_mm_s"] or 0) < 5), None)
        pos_at_end = next((d["trolley_pos_mm"] for d in after), None)
        runs.append({
            "run": n, "start_s": r2(t0), "cmd_pct_max": max(abs(d["trolley_cmd"]) for d in rows[a:b + 1]),
            "start_pos_mm": p0, "travel_mm": r2(v[-1]["trolley_pos_mm"] - p0, 0),
            "peak_speed_mm_s": peak,
            "speed_at_1m_mm_s": at1 and abs(at1["trolley_vel_mm_s"] or 0),
            "time_to_1m_s": at1 and r2(at1["s"] - t0),
            "mean_accel_0_to_90pct_mm_s2": (r2(0.9 * peak / (t90["s"] - t0), 0)
                                             if t90 and t90["s"] > t0 else None),
            "stop_time_after_cmd0_s": stop and r2(stop["s"] - end_cmd),
            "stop_distance_after_cmd0_mm": (stop and pos_at_end is not None
                                             and r2(abs(stop["trolley_pos_mm"] - pos_at_end), 0)),
            "pt1_pass_1m_s": bool(at1 and abs(at1["trolley_vel_mm_s"] or 0) >= 1000),
            "_idx": (a, b),
        })
    return runs


def hoist_runs(rows):
    runs = []
    for n, (a, b) in enumerate(segments(rows, "hoist_cmd"), 1):
        v = valid(rows, a, b, "hoist_pos_mm")
        if len(v) < 5:
            continue
        p0, t0 = v[0]["hoist_pos_mm"], rows[a]["s"]
        travel = v[-1]["hoist_pos_mm"] - p0
        dur = v[-1]["s"] - t0
        at16 = next((d for d in v if abs(d["hoist_pos_mm"] - p0) >= 1600), None)
        loads = [d["load_kg"] for d in v if d["load_kg"] is not None]
        runs.append({"run": n, "start_s": r2(t0), "dir": "UP" if rows[a]["hoist_cmd"] > 0 else "DOWN",
                     "cmd_pct_max": max(abs(d["hoist_cmd"]) for d in rows[a:b + 1]),
                     "travel_mm": r2(travel, 0), "duration_s": r2(dur),
                     "mean_speed_mm_s": r2(abs(travel) / dur, 1) if dur > 0 else None,
                     "peak_speed_mm_s": max(abs(d["hoist_vel_mm_s"] or 0) for d in v),
                     "time_for_1600mm_s": at16 and r2(at16["s"] - t0),
                     "pt2_pass_1600mm_in_20s": bool(at16 and at16["s"] - t0 <= 20.0),
                     "load_kg_mean": r2(st.mean(loads)) if loads else None})
    return runs


# ----------------------------------------------------------------------------- magnet
def magnet_events(rows):
    out = []
    prev = rows[0]["magnet_state"]
    for i, d in enumerate(rows):
        if d["magnet_state"] != prev:
            kind = "engage" if d["magnet_state"] else "release"
            later = [x for x in rows[i:i + 200] if x["ack"]]
            if kind == "engage":
                hit = next((x for x in later if x["magnet_status"] == 1), None)
            else:
                before = [x["magnet_current_a"] or 0 for x in rows[max(0, i - 20):i] if x["ack"]]
                if not before or max(before) < 0.5:   # nothing to release: no current was flowing
                    out.append({"t_s": r2(d["s"]), "kind": kind, "response_s": None, "limit_s": 3.0,
                                "pass": None, "current_a_max_2s": None,
                                "note": "no coil current before the release - magnet supply off?"})
                    prev = d["magnet_state"]
                    continue
                hit = next((x for x in later if (x["magnet_current_a"] or 0) < 0.5 and x["magnet_status"] != 1), None)
            cur = [x["magnet_current_a"] for x in later[:40] if x["magnet_current_a"] is not None]
            out.append({"t_s": r2(d["s"]), "kind": kind, "response_s": hit and r2(hit["s"] - d["s"]),
                        "limit_s": 2.0 if kind == "engage" else 3.0,
                        "pass": bool(hit and hit["s"] - d["s"] <= (2.0 if kind == "engage" else 3.0)),
                        "current_a_max_2s": max(cur) if cur else None})
            prev = d["magnet_state"]
    return out


# ----------------------------------------------------------------------------- stops
def stop_events(rows):
    """E-stop (health b1 rising), soft stop (mode b0 rising), link regained after a loss."""
    out = []

    def time_to_rest(i):
        for x in rows[i:i + 100]:
            if x["ack"] and abs(x["trolley_vel_mm_s"] or 0) < 5 and abs(x["hoist_vel_mm_s"] or 0) < 2:
                return x["s"] - rows[i]["s"]
        return None

    def moving(i):
        prev = [x for x in rows[max(0, i - 10):i] if x["ack"]]
        return any(abs(x["trolley_vel_mm_s"] or 0) >= 5 or abs(x["hoist_vel_mm_s"] or 0) >= 2 for x in prev)

    ph = rows[0]["system_health"] or 0
    pm = rows[0]["mode_flags"]
    for i, d in enumerate(rows):
        h = d["system_health"] if d["ack"] and d["system_health"] is not None else ph
        if (h >> 1 & 1) and not (ph >> 1 & 1):
            t = time_to_rest(i)
            out.append({"t_s": r2(d["s"]), "kind": "E-stop (health b1)", "was_moving": moving(i),
                        "time_to_rest_s": r2(t), "limit_s": 1.5, "pass": t is not None and t <= 1.5,
                        "note": "telemetry sees the latch, not the press: add the debounce (20 ms)"})
        ph = h
        m = d["mode_flags"]
        if (m & 1) and not (pm & 1):
            t = time_to_rest(i)
            out.append({"t_s": r2(d["s"]), "kind": "Soft stop (b0)", "was_moving": moving(i),
                        "time_to_rest_s": r2(t), "limit_s": 1.5, "pass": t is not None and t <= 1.5})
        pm = m
    # lost link: speed before the gap vs position change across it
    run = []
    for i, d in enumerate(rows):
        if not d["ack"]:
            run.append(i)
            continue
        if len(run) >= 10:
            before = next((rows[j] for j in range(run[0] - 1, -1, -1) if rows[j]["ack"]), None)
            if before and before["trolley_pos_mm"] is not None and d["trolley_pos_mm"] is not None:
                out.append({"t_s": r2(rows[run[0]]["s"]), "kind": "Lost link",
                            "gap_s": r2(d["s"] - rows[run[0]]["s"]),
                            "trolley_speed_before_mm_s": before["trolley_vel_mm_s"],
                            "trolley_moved_during_gap_mm": r2(abs(d["trolley_pos_mm"] - before["trolley_pos_mm"]), 0),
                            "hoist_moved_during_gap_mm": r2(abs((d["hoist_pos_mm"] or 0) - (before["hoist_pos_mm"] or 0)), 0),
                            "speeds_zero_on_return": abs(d["trolley_vel_mm_s"] or 0) < 5 and abs(d["hoist_vel_mm_s"] or 0) < 2,
                            "wireless_fault_latched": bool((d["fault_flags"] or 0) >> 7 & 1)})
        run = []
    return out


def fault_timeline(rows):
    out, prev = [], 0
    for d in rows:
        if not d["ack"] or d["fault_flags"] is None:
            continue
        f = d["fault_flags"]
        for b, name in FAULTS.items():
            if (f >> b & 1) != (prev >> b & 1):
                out.append({"t_s": r2(d["s"]), "fault": name, "state": "raised" if f >> b & 1 else "cleared"})
        prev = f
    return out


def load_stats(rows):
    v = [d["load_kg"] for d in rows if d["ack"] and d["load_kg"] is not None]
    if not v:
        return None
    return {"min": min(v), "max": max(v), "mean": r2(st.mean(v), 3), "stdev": r2(st.pstdev(v), 3)}


# ----------------------------------------------------------------------------- output
def plots(folder, rows, link, truns):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed - PNGs skipped (pip install matplotlib)")
        return []
    files = []
    ok = [d for d in rows if d["ack"]]
    rtt = [d["rtt_us"] / 1000 for d in ok if d["rtt_us"] is not None]

    fig, ax = plt.subplots(1, 2, figsize=(11, 3.8))
    ax[0].hist(rtt, bins=40, color="#3b6ea8")
    ax[0].axvline(4.15, color="red", ls="--", label="ICD limit 4.15 ms")
    ax[0].set(xlabel="round-trip time (ms)", ylabel="commands", title=f"RTT, {len(rtt)} ACKs")
    ax[0].legend()
    w = 100
    s = [d["s"] for d in rows]
    miss = [0 if d["ack"] else 1 for d in rows]
    roll = [100 * sum(miss[max(0, i - w + 1):i + 1]) / min(w, i + 1) for i in range(len(miss))]
    ax[1].plot(s, roll, color="#a83b3b")
    ax[1].axhline(5, color="red", ls="--", label="ICD limit 5 %")
    ax[1].set(xlabel="time (s)", ylabel="loss over last 100 commands (%)", title=f"PER {link['per_pct']} %")
    ax[1].legend()
    fig.tight_layout()
    p = folder / "link.png"
    fig.savefig(p, dpi=130)
    plt.close(fig)
    files.append(p)

    fig, ax = plt.subplots(5, 1, figsize=(11, 11), sharex=True)
    ts = [d["s"] for d in ok]

    def series(k):
        return [d[k] if d[k] is not None else float("nan") for d in ok]

    ax[0].plot(ts, series("trolley_pos_mm"), label="trolley pos (mm)")
    ax0b = ax[0].twinx()
    ax0b.plot(ts, series("trolley_vel_mm_s"), color="orange", lw=0.8, label="trolley speed (mm/s)")
    ax[0].set_ylabel("trolley pos (mm)")
    ax0b.set_ylabel("speed (mm/s)")
    ax[1].plot(ts, series("hoist_pos_mm"), label="hook height (mm)")
    ax1b = ax[1].twinx()
    ax1b.plot(ts, series("hoist_vel_mm_s"), color="orange", lw=0.8)
    ax[1].set_ylabel("hook (mm)")
    ax1b.set_ylabel("hoist mm/s")
    ax[2].plot(ts, series("load_kg"), color="green")
    ax[2].set_ylabel("load (kg)")
    ax[3].plot(ts, series("vfd_current_a"), label="drive current (A)")
    ax[3].plot(ts, series("magnet_current_a"), label="magnet current (A)")
    ax[3].set_ylabel("current (A)")
    ax[3].legend(loc="upper right", fontsize=8)
    allt = [d["s"] for d in rows]
    ax[4].plot(allt, [d["trolley_cmd"] for d in rows], label="trolley cmd %")
    ax[4].plot(allt, [d["hoist_cmd"] for d in rows], label="hoist cmd %")
    ax[4].plot(ts, [100 if (d["fault_flags"] or 0) else 0 for d in ok], label="any fault", lw=0.8)
    ax[4].plot(allt, [50 * d["magnet_state"] for d in rows], label="magnet cmd", lw=0.8)
    ax[4].set(xlabel="time (s)", ylabel="command")
    ax[4].legend(loc="upper right", fontsize=8, ncol=4)
    fig.tight_layout()
    p = folder / "motion.png"
    fig.savefig(p, dpi=110)
    plt.close(fig)
    files.append(p)

    for r in truns:
        if r["time_to_1m_s"] is None:
            continue
        a, b = r["_idx"]
        v = valid(rows, a, min(len(rows) - 1, b + 60), "trolley_pos_mm")
        t0 = rows[a]["s"]
        fig, ax = plt.subplots(figsize=(8, 3.6))
        ax.plot([d["s"] - t0 for d in v], [abs(d["trolley_vel_mm_s"] or 0) for d in v], label="speed (mm/s)")
        ax.axhline(1000, color="red", ls="--", label="PT1 1 m/s")
        ax.axvline(r["time_to_1m_s"], color="grey", ls=":", label="1 m from departure")
        ax.set(xlabel="time from command (s)", ylabel="mm/s",
               title=f"Trolley run {r['run']}: {r['speed_at_1m_mm_s']} mm/s at 1 m, peak {r['peak_speed_mm_s']} mm/s")
        ax.legend()
        fig.tight_layout()
        p = folder / f"run_{r['run']}_trolley.png"
        fig.savefig(p, dpi=130)
        plt.close(fig)
        files.append(p)
    return files


def md_table(rows, cols):
    if not rows:
        return "_none_\n"
    out = "| " + " | ".join(cols) + " |\n|" + "---|" * len(cols) + "\n"
    for r in rows:
        out += "| " + " | ".join("" if r.get(c) is None else str(r.get(c)) for c in cols) + " |\n"
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", nargs="?", type=Path, help="dashboard session folder")
    ap.add_argument("--latest", action="store_true", help="use the newest folder in results/dashboard")
    a = ap.parse_args()
    folder = a.folder
    if a.latest or folder is None:
        cands = sorted(p for p in RESULTS.glob("2*") if (p / "telemetry.csv").exists())
        if not cands:
            ap.error(f"no session folders in {RESULTS}")
        folder = cands[-1]

    rows = load(folder)
    link = link_stats(rows)
    truns = trolley_runs(rows)
    hruns = hoist_runs(rows)
    summary = {
        "session": folder.name, "generated": dt.datetime.now().isoformat(timespec="seconds"),
        "start": rows[0]["t"].isoformat(), "link": link,
        "trolley_runs": [{k: v for k, v in r.items() if not k.startswith("_")} for r in truns],
        "hoist_runs": hruns, "magnet_events": magnet_events(rows), "stops": stop_events(rows),
        "faults": fault_timeline(rows), "load_kg": load_stats(rows),
    }
    (folder / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    files = plots(folder, rows, link, truns)

    L = link
    md = [f"# Dashboard session {folder.name}\n",
          f"Start {summary['start']}, {L['duration_s']} s, {L['commands']} commands at {L['rate_hz']} Hz.\n",
          "## Link (ICD Table 32)\n",
          "| Quantity | Value | Limit | Pass |\n|---|---|---|---|\n",
          f"| PER (all commands) | {L['per_pct']} % | < 5 % | {'yes' if L['per_pct'] < 5 else 'NO'} |\n",
          f"| PER without deliberate lost-link episodes | {L['per_pct_excluding_lost_link_episodes']} % | < 5 % | |\n",
          f"| RTT min / mean / p95 / max | {L['rtt_ms']['min']} / {L['rtt_ms']['mean']} / {L['rtt_ms']['p95']} / {L['rtt_ms']['max']} ms | < 4.15 ms | {'yes' if L['rtt_pass'] else 'NO'} |\n",
          f"| Retries (ARC) histogram | {L['arc_histogram']} | | |\n",
          f"| Lost-link episodes (>= 10 missed) | {len(L['lost_link_episodes'])} | | |\n",
          "\n## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)\n",
          md_table(summary["trolley_runs"], ["run", "start_s", "cmd_pct_max", "travel_mm", "speed_at_1m_mm_s",
                                              "time_to_1m_s", "peak_speed_mm_s", "mean_accel_0_to_90pct_mm_s2",
                                              "stop_time_after_cmd0_s", "stop_distance_after_cmd0_mm", "pt1_pass_1m_s"]),
          "\n## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)\n",
          md_table(hruns, ["run", "start_s", "dir", "cmd_pct_max", "travel_mm", "duration_s", "mean_speed_mm_s",
                           "peak_speed_mm_s", "time_for_1600mm_s", "load_kg_mean", "pt2_pass_1600mm_in_20s"]),
          "\n## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)\n",
          md_table(summary["magnet_events"], ["t_s", "kind", "response_s", "limit_s", "pass", "current_a_max_2s", "note"]),
          "\n## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)\n",
          md_table(summary["stops"], ["t_s", "kind", "was_moving", "time_to_rest_s", "limit_s", "pass", "gap_s",
                                      "trolley_speed_before_mm_s", "trolley_moved_during_gap_mm",
                                      "speeds_zero_on_return", "wireless_fault_latched"]),
          "\n## Faults seen in telemetry\n",
          md_table(summary["faults"], ["t_s", "fault", "state"]),
          f"\n## Load\n{summary['load_kg']}\n",
          "\nTimes have +/- 50 ms resolution (20 Hz telemetry).\n",
          "\nFiles: " + ", ".join(p.name for p in files) + "\n"]
    (folder / "SUMMARY.md").write_text("".join(md), encoding="utf-8")
    print("".join(md))
    print(f"wrote {folder / 'summary.json'}, {folder / 'SUMMARY.md'}" + "".join(f", {p.name}" for p in files))
    return 0


if __name__ == "__main__":
    sys.exit(main())
