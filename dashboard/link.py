"""Ground-station link: USB serial (IF-E1.0) -> nRF24 (IF10.0) -> crane, and back.

One worker thread owns the ground-station port and runs the ICD operating sequence:

  1. USB check mode   ECHO round trip over the serial cable
  2. set up           APP (Normal Crane Control Mode), PROFILE ICD, PA <level>, CH <channel>
  3. radio check      INFO -> GS,LINK must show that channel / 2 Mbps / radio OK
  4. control loop     every 1/rate s: build a Table 33 frame from the operator's
                      state (through the S-curve ramp), send it with CMD <hex>,
                      read ACK,<ok>,payload=<Table 34 hex>,us=..,arc=..,seq=..

Timing (v5.4.0, FW-R8): the schedule is kept (next_t += period) and only re-anchored when the
loop is more than one whole period behind, so a slow serial transaction no longer drops a slot
(the 20-22 Nov sessions ran at 16-19 Hz). The measured command rate is shown and logged.

Anti-sway (crane firmware v5.4.0): the crane limits every trolley command to 0.70 m/s2 and
shapes it (ZVD), so the dashboard S-curve only smooths the slider (default 70 %/s). Table 34
bytes 19..24 carry the shaper state, the pendulum length / period and an estimated sway angle.
With --rig-port the rope length can be set from the page (SWAY L / SWAY T on the crane).

Safety behaviour (dashboard side only - the PHY2 hardware E-stop is separate):
  * deadman: if the web page stops sending its heartbeat for DEADMAN_S, the
    targets drop to 0 and the ramp brings the crane to rest
  * soft stop: latched until released; sets Table 33 b0 and zeroes speeds at once
  * the dashboard keeps transmitting while it runs; if it stops, the crane's own
    lost-link timer (rig_config.h RIG_LINK_TIMEOUT_MS) puts it in safe hold

Radio settings (power, channel) are changed on BOTH ends between two commands:
  * power: ground station over its serial port, crane over its USB console (--rig-port)
  * channel: only with --rig-port, because the crane can't yet be told over the air. The
    crane switches first, then the ground station; if no ACK comes back within
    CH_VERIFY_FAILS commands, both go back to the previous channel.
  * the dashboard is the reference: when the crane console is opened, or the crane
    reboots, the crane is set to the dashboard's channel and power.
"""

from __future__ import annotations

import csv
import datetime as dt
import pathlib
import queue
import re
import threading
import time
from collections import deque

import serial

import icd
import radio
from ramp import SCurveRamp

DEADMAN_S = 1.0
ACK_TIMEOUT_S = 0.15
LOST_AFTER_FAILS = 20          # consecutive missed ACKs -> link LOST (~1 s at 20 Hz; 30 Nov: was 10 = 0.5 s,
                               #   matches the crane's RIG_LINK_TIMEOUT_MS = 1000)
HOIST_ACCEL = 200.0            # 30 Nov: hoist slider ramp %/s (was the trolley's 70 %/s anti-sway limit);
HOIST_JERK = 2000.0            #   the crane's own 50 Hz/s ramp now sets the hoist start
WINDOW = 100                   # rolling window for PER / RTT
CH_VERIFY_FAILS = 6            # missed ACKs right after a channel change -> switch back (0.3 s at 20 Hz)
ACK_RX = re.compile(r"^ACK,(\d),payload=([0-9A-Fa-f]*)(?:,us=(\d+))?(?:,arc=(\d+))?(?:,seq=(\d+))?")


class SerialLines:
    """Background reader: every received line goes into a queue (and an optional log)."""

    def __init__(self, port: str, name: str, on_line=None):
        self.name = name
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.05
        self.ser.dtr = False   # no auto-reset / no download mode when the port opens
        self.ser.rts = False
        self.ser.open()
        self.q: queue.Queue[str] = queue.Queue(maxsize=2000)
        self.on_line = on_line
        self.alive = True
        self._buf = b""
        threading.Thread(target=self._run, daemon=True, name=f"{name}-reader").start()

    def _run(self) -> None:
        while self.alive:
            try:
                chunk = self.ser.read(512)
            except (serial.SerialException, OSError):
                self.alive = False
                break
            if not chunk:
                continue
            self._buf += chunk
            while b"\n" in self._buf:
                raw, self._buf = self._buf.split(b"\n", 1)
                line = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", raw.decode("utf-8", "replace")).strip()
                if not line:
                    continue
                if self.q.full():          # nobody is waiting on this port: keep only recent lines
                    try:
                        self.q.get_nowait()
                    except queue.Empty:
                        pass
                self.q.put_nowait(line)
                if self.on_line:
                    self.on_line(line)

    def send(self, text: str) -> None:
        self.ser.write((text + "\n").encode())

    def wait(self, pattern: str, timeout: float, others: list | None = None) -> str | None:
        rx = re.compile(pattern)
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            try:
                line = self.q.get(timeout=left)
            except queue.Empty:
                return None
            if rx.search(line):
                return line
            if others is not None:
                others.append(line)

    def drain(self) -> list[str]:
        out = []
        while True:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                return out

    def close(self) -> None:
        self.alive = False
        try:
            self.ser.close()
        except Exception:
            pass


class CraneLink(threading.Thread):
    def __init__(self, gs_port: str, rig_port: str | None, rate_hz: float, pa: str,
                 accel: float, jerk: float, log_dir: pathlib.Path, magnet_fault_off: bool = False):
        super().__init__(daemon=True, name="crane-link")
        self.gs_port, self.rig_port = gs_port, rig_port
        self.period = 1.0 / rate_hz
        self.rate_hz = rate_hz
        self.pa = pa
        self.lock = threading.RLock()
        self.events: deque[dict] = deque(maxlen=300)
        self.event_id = 0

        # operator state (written by the web server)
        self.target_trolley = 0.0
        self.target_hoist = 0.0
        self.magnet_on = False
        self.hold_brake = False
        self.magnet_fault_off = magnet_fault_off   # v5.5.7: Table 33 b5
        self.auto = False
        self.soft_stop = False
        self.pulse_reset = 0          # frames left to send the reset flag
        self.pulse_zero = 0
        self.ping_requested = False
        self.pending_pa: str | None = None
        self.pending_ch: int | None = None
        self.channel = radio.DEFAULT_CHANNEL
        self._ch_verify: dict | None = None        # {"old": ch, "fails": n} while a new channel is unproven
        self._revert_to: int | None = None
        self._rig_resync = False                   # set the crane to our channel / power at the next gap
        self.last_heartbeat = 0.0
        self.deadman_tripped = False

        self.ramp_trolley = SCurveRamp(accel, jerk)
        self.ramp_hoist = SCurveRamp(HOIST_ACCEL, HOIST_JERK)   # 30 Nov: faster than the trolley

        # link state (read by the web server)
        self.state = "starting"       # starting | connecting | check_failed | running | lost | port_error
        self.state_detail = ""
        self.gs_link: dict = {}
        self.seq = 0
        self.sent = 0
        self.acked = 0
        self.consecutive_fail = 0
        self.window: deque[tuple[int, int | None, int]] = deque(maxlen=WINDOW)   # (ok, rtt_us, arc)
        self.last_down: bytes = b""
        self.last_up: bytes = b""
        self.last_cmd: dict = {}
        self.telemetry: dict | None = None
        self.telemetry_age_s: float | None = None
        self._tlm_time = 0.0
        self.rig_status: dict = {}
        self.rig_connected = False
        self._rig: SerialLines | None = None
        self.history: deque[dict] = deque(maxlen=600)   # 30 s at 20 Hz
        self._send_times: deque[float] = deque(maxlen=101)   # v5.4.0: measured command rate (last 100)
        self.late_slots = 0                                   # schedule re-anchored (> 1 period behind)

        log_dir.mkdir(parents=True, exist_ok=True)
        self.log_dir = log_dir
        self._csv_fh = (log_dir / "telemetry.csv").open("w", newline="", encoding="utf-8")
        self._csv = csv.writer(self._csv_fh)
        self._csv.writerow([
            "time", "seq", "ack", "rtt_us", "arc", "msg_type", "mode_flags", "trolley_cmd", "hoist_cmd",
            "magnet_state", "segment_idx", "tlm_seq_ack", "trolley_pos_mm", "hoist_pos_mm", "trolley_vel_mm_s",
            "hoist_vel_mm_s", "load_kg", "vfd_current_a", "magnet_current_a", "magnet_status", "error_code",
            "fault_flags", "system_health", "downlink_hex", "uplink_hex",
            "sway_flags", "sway_len_mm", "sway_period_s", "sway_angle_deg_est"])   # v5.4.0 (appended)
        self._event_fh = (log_dir / "events.log").open("w", encoding="utf-8")
        self._last_faults = 0
        self._last_health = 0         # E-stop (Table 34 health b1) edge detection
        self._stop = threading.Event()

    # ------------------------------------------------------------------ events
    def event(self, level: str, text: str) -> None:
        with self.lock:
            self.event_id += 1
            ev = {"id": self.event_id, "t": dt.datetime.now().strftime("%H:%M:%S.%f")[:-3], "level": level,
                  "text": text}
            self.events.append(ev)
        self._event_fh.write(f"{ev['t']} [{level}] {text}\n")
        self._event_fh.flush()
        print(f"  [{level}] {text}")

    # ------------------------------------------------------------------ operator API (web thread)
    def set_controls(self, d: dict) -> None:
        with self.lock:
            self.last_heartbeat = time.monotonic()
            # While a soft stop is latched, speed requests are ignored, so releasing the
            # stop can never restart motion from a stale slider position.
            # Auto mode (crane firmware v5.3.0): the crane runs the pick-and-place cycle itself, so
            # the sliders are held at 0 and the magnet switch follows the crane (see _check_auto).
            if "auto" in d and bool(d["auto"]) != self.auto:
                self.auto = bool(d["auto"])
                self.target_trolley = self.target_hoist = 0.0
                self.ramp_trolley.reset()
                self.ramp_hoist.reset()
                self.event("info", "Auto mode ON - the crane runs the pick-and-place cycle (needs: Zero Position at the "
                                   "pick-up point, hook on the ground)" if self.auto else "Auto mode OFF")
            if "trolley" in d:
                self.target_trolley = 0.0 if (self.soft_stop or self.auto) else max(-100.0, min(100.0, float(d["trolley"])))
            if "hoist" in d:
                self.target_hoist = 0.0 if (self.soft_stop or self.auto) else max(-100.0, min(100.0, float(d["hoist"])))
            for key in ("magnet_on", "hold_brake"):
                if key in d and not (key == "magnet_on" and self.auto):
                    setattr(self, key, bool(d[key]))
            if "magnet_fault_off" in d and bool(d["magnet_fault_off"]) != self.magnet_fault_off:
                self.magnet_fault_off = bool(d["magnet_fault_off"])
                self.event("warn" if self.magnet_fault_off else "info",
                           "Magnet fault check OFF - the crane reports the magnet from the command only (no fault b4)"
                           if self.magnet_fault_off else "Magnet fault check back ON")
            if self.deadman_tripped:
                self.deadman_tripped = False
                self.event("info", "Dashboard page is back - controls re-enabled")

    def _latch_link_stop(self, why: str) -> None:
        """Lost link (26 Nov fix): same as a soft stop - targets and ramps to 0, soft stop latched.

        Before this, a ground-station replug resumed the ramp from its old speed (hoist 39 %) the
        moment the link came back. Now the first frames after reconnecting carry soft stop + 0 %,
        and the operator must press Release soft stop to drive again (no automatic restart).
        """
        with self.lock:
            already = self.soft_stop
            self.soft_stop = True
            self.target_trolley = self.target_hoist = 0.0
            self.ramp_trolley.reset()
            self.ramp_hoist.reset()
        if not already:
            self.event("fault", f"{why} - soft stop latched. When the link is back, check the crane, "
                                "then press Release soft stop to drive again")

    def _warn(self, msg: str) -> str:
        self.event("warn", msg)
        return msg

    def heartbeat(self) -> None:
        with self.lock:
            self.last_heartbeat = time.monotonic()

    def action(self, name: str, value=None) -> str:
        with self.lock:
            if name == "soft_stop":
                self.soft_stop = True
                self.target_trolley = self.target_hoist = 0.0
                self.ramp_trolley.reset()
                self.ramp_hoist.reset()
                msg = "Soft stop sent - speeds zeroed (the red E-stop button is the real safety stop)"
            elif name == "release_stop":
                self.soft_stop = False
                # restart from rest: the operator has to move a slider / key again
                self.target_trolley = self.target_hoist = 0.0
                self.ramp_trolley.reset()
                self.ramp_hoist.reset()
                msg = "Soft stop released"
            elif name == "reset":
                self.pulse_reset = 5
                msg = "Fault reset sent"
            elif name == "zero":
                self.pulse_zero = 5
                msg = "Zero position sent"
            elif name == "ping":
                self.ping_requested = True
                msg = "Ping queued"
            elif name in ("vfd_zero", "vfd_cal", "mag_zero", "mag_cal"):
                if not self._rig:
                    return self._warn("Current-sensor calibration needs the crane console: start the dashboard with --rig-port COM12")
                status = "DRIVE" if name.startswith("vfd") else "MAGNET"
                if name == "vfd_zero":
                    cmd, msg = "DRIVE IZERO", "VFD current zero sent - no current may flow (drive off)"
                elif name == "mag_zero":
                    cmd, msg = "MAGNET ZERO", "Magnet current zero sent - magnet must be released"
                else:
                    try:
                        amps = float(value)
                    except (TypeError, ValueError):
                        return self._warn("Enter the known current in A first")
                    lo = 0.2 if name == "vfd_cal" else 0.1
                    if not lo <= amps <= 20.0:
                        return self._warn(f"Known current must be between {lo} and 20 A")
                    cmd = f"DRIVE ICAL {amps:.3f}" if name == "vfd_cal" else f"MAGNET CAL {amps:.3f}"
                    msg = (f"VFD current calibration with {amps:.3f} A RMS sent - uses the last 2 s of RMS readings"
                           if name == "vfd_cal" else
                           f"Magnet current calibration with {amps:.3f} A sent - keep that current flowing")
                try:
                    self._rig.send(cmd)
                    self._rig.send(status)        # fresh status line with the new zero / slope
                except (serial.SerialException, OSError) as exc:
                    return self._warn(f"Could not write to the crane console: {exc}")
            elif name in ("load_tare", "load_cal"):
                if not self._rig:
                    return self._warn("Tare / calibrate need the crane console: start the dashboard with --rig-port COM12")
                if name == "load_tare":
                    cmd, msg = "LOAD TARE", "Load cell tare sent to the crane - keep the hook unloaded for about 2 s"
                else:
                    try:
                        kg = float(value)
                    except (TypeError, ValueError):
                        return self._warn("Enter the known mass in kg first")
                    if not 0.05 <= kg <= 50.0:
                        return self._warn("Known mass must be between 0.05 and 50 kg")
                    cmd = f"LOAD CAL {kg:.3f}"
                    msg = f"Load cell calibration with {kg:.3f} kg sent - keep it hanging still for about 2 s"
                try:
                    self._rig.send(cmd)
                except (serial.SerialException, OSError) as exc:
                    return self._warn(f"Could not write to the crane console: {exc}")
            elif name in ("sway_len", "sway_period", "sway_shaper"):
                # v5.4.0: anti-sway settings on the crane (kept in its NVS), over the crane console
                if not self._rig:
                    return self._warn("Anti-sway settings need the crane console: start the dashboard with --rig-port COM12")
                try:
                    if name == "sway_len":
                        mm = float(value)
                        if not 50 <= mm <= 5000:
                            return self._warn("Rope length (trolley pivot to load centre, hook at the top) must be 50-5000 mm")
                        cmd, msg = f"SWAY L {mm:.0f}", f"Rope length {mm:.0f} mm (hook at the top) sent to the crane"
                    elif name == "sway_period":
                        per = float(value)
                        if not 0.3 <= per <= 5.0:
                            return self._warn("Sway period must be 0.3-5 s (time 10 swings, divide by 10)")
                        cmd, msg = f"SWAY T {per:.3f}", f"Measured sway period {per:.3f} s sent to the crane"
                    else:
                        k = str(value).upper()
                        if k not in ("OFF", "ZV", "ZVD"):
                            return self._warn("Shaper must be OFF, ZV or ZVD")
                        cmd, msg = f"SWAY SHAPER {k}", f"Anti-sway shaper {k} sent to the crane"
                except (TypeError, ValueError):
                    return self._warn("Enter a number first")
                try:
                    self._rig.send(cmd)
                    self._rig.send("SWAY")
                except (serial.SerialException, OSError) as exc:
                    return self._warn(f"Could not write to the crane console: {exc}")
            elif name == "pa" and str(value).upper() in radio.PA_DBM:
                self.pending_pa = str(value).upper()
                msg = f"Radio power change to {self.pending_pa} queued"
            elif name == "channel":
                try:
                    ch = int(value)
                except (TypeError, ValueError):
                    return self._warn("Pick a channel from the list")
                if ch not in radio.CLEAN_SET:
                    return self._warn(f"Channel {ch} is not one of the clean channels from the Increment 2 survey")
                if ch == self.channel:
                    return f"Already on channel {ch}"
                if not self._rig:
                    return self._warn("Changing channel needs the crane console: start the dashboard with "
                                      "--rig-port COM12 (the crane can't be told over the air yet)")
                if self.state != "running":
                    return self._warn("Changing channel needs a working link first")
                moving = (self.target_trolley or self.target_hoist or abs(self.ramp_trolley.v) > 0.5
                          or abs(self.ramp_hoist.v) > 0.5)
                if moving:
                    return self._warn("Bring the trolley and hoist to rest before changing channel")
                self.pending_ch = ch
                msg = f"Channel change {self.channel} -> {ch} ({2400 + ch} MHz) queued"
            else:
                return f"unknown action {name}"
        self.event("info", msg)
        return msg

    def _check_auto(self, tlm) -> None:
        """While Auto is on the crane switches the magnet itself; the dashboard's magnet switch
        follows it (Table 34 byte 15: 1 holding / 2 on but low current = on). So when Auto ends or
        is aborted with a load on the hook, the dashboard keeps sending magnet ON."""
        if not self.auto:
            return
        crane_on = tlm.magnet_status in (1, 2)
        if crane_on != self.magnet_on:
            with self.lock:
                self.magnet_on = crane_on

    def _check_estop(self, tlm) -> None:
        """Physical E-stop on the crane (Table 34 system_health b1, latched on the crane until Reset).

        Pressing it does on the dashboard what the soft stop does: speeds to 0 and the soft
        stop latched, so the crane can never restart from a stale slider position after the
        Reset. It is logged as a fault event.
        """
        estop = bool(tlm.system_health & 0x02)
        was = bool(self._last_health & 0x02)
        self._last_health = tlm.system_health
        if estop and not was:
            with self.lock:
                self.soft_stop = True
                self.target_trolley = self.target_hoist = 0.0
                self.ramp_trolley.reset()
                self.ramp_hoist.reset()
            self.event("fault", "E-STOP pressed on the crane - drive and trolley stopped, soft stop latched here. "
                                "Twist the E-stop out, press Reset faults, then Release soft stop.")
        elif was and not estop:
            self.event("info", "E-stop cleared on the crane (Reset accepted) - press Release soft stop to drive again")

    # ------------------------------------------------------------------ snapshot for the UI
    def snapshot(self) -> dict:
        with self.lock:
            win = list(self.window)
            oks = [w[0] for w in win]
            rtts = [w[1] / 1000 for w in win if w[0] and w[1] is not None]
            arcs = [w[2] for w in win if w[0]]
            tlm_age = time.monotonic() - self._tlm_time if self._tlm_time else None
            return {
                "state": self.state, "detail": self.state_detail, "gs_port": self.gs_port,
                "rig_port": self.rig_port, "rate_hz": self.rate_hz, "gs_link": self.gs_link,
                "stats": {
                    "sent": self.sent, "acked": self.acked,
                    "per_pct": round(100 * (1 - sum(oks) / len(oks)), 1) if oks else None,
                    "rtt_avg_ms": round(sum(rtts) / len(rtts), 2) if rtts else None,
                    "rtt_max_ms": round(max(rtts), 2) if rtts else None,
                    "retries_avg": round(sum(arcs) / len(arcs), 2) if arcs else None,
                    "consecutive_fail": self.consecutive_fail, "window": len(oks),
                    "rate_hz_meas": (round((len(self._send_times) - 1) / (self._send_times[-1] - self._send_times[0]), 1)
                                     if len(self._send_times) > 10 and self._send_times[-1] > self._send_times[0] else None),
                    "late_slots": self.late_slots,
                },
                "operator": {
                    "target_trolley": self.target_trolley, "target_hoist": self.target_hoist,
                    "cmd_trolley": round(self.ramp_trolley.v, 1), "cmd_hoist": round(self.ramp_hoist.v, 1),
                    "magnet_on": self.magnet_on, "hold_brake": self.hold_brake, "auto": self.auto,
                    "magnet_fault_off": self.magnet_fault_off,
                    "soft_stop": self.soft_stop, "deadman_tripped": self.deadman_tripped,
                },
                "last_cmd": self.last_cmd, "telemetry": self.telemetry,
                "telemetry_age_s": round(tlm_age, 2) if tlm_age is not None else None,
                "downlink_hex": self.last_down.hex().upper(), "uplink_hex": self.last_up.hex().upper(),
                "rig": {"connected": self.rig_connected, **self.rig_status},
                "radio": {"channel": self.channel, "pa": self.pa, "verifying": self._ch_verify is not None,
                          "pending": self.pending_ch is not None or self.pending_pa is not None,
                          "can_change_channel": self._rig is not None},
                "log_dir": str(self.log_dir.relative_to(self.log_dir.parents[2])) if len(self.log_dir.parents) > 2 else str(self.log_dir),
            }

    def history_since(self, n: int = 600) -> list[dict]:
        with self.lock:
            return list(self.history)[-n:]

    def events_after(self, last_id: int) -> list[dict]:
        with self.lock:
            return [e for e in self.events if e["id"] > last_id]

    def stop(self) -> None:
        self._stop.set()
        # Leave the crane on the ICD channel, so the next session / smoke test finds it there.
        if self._rig and self.channel != radio.DEFAULT_CHANNEL:
            try:
                self._rig.send(f"CH {radio.DEFAULT_CHANNEL}")
                self._rig.wait(r"^OK,CH|^ERR", 1.0)
                print(f"crane set back to the ICD channel {radio.DEFAULT_CHANNEL}")
            except (serial.SerialException, OSError):
                pass

    # ------------------------------------------------------------------ crane console (optional)
    def _on_rig_line(self, line: str) -> None:
        if line.startswith(("RIG,HB,", "RIG,TLM,", "RIG,LOAD,")):
            kv = dict(p.split("=", 1) for p in line.split(",")[2:] if "=" in p)
            prefix = {"RIG,TLM": "tlm_", "RIG,LOA": "lc_"}.get(line[:7], "")
            with self.lock:
                self.rig_status.update({prefix + k: v for k, v in kv.items()})
                if prefix == "lc_":
                    self.rig_status["lc_time"] = time.time()
        elif line.startswith("RIG,SWAY,enabled="):
            kv = dict(p.split("=", 1) for p in line.split(",")[2:] if "=" in p)
            with self.lock:
                self.rig_status.update({"sway_" + k: v for k, v in kv.items()})
        elif line.startswith(("OK,SWAY,L", "OK,SWAY,T", "OK,SWAY,SHAPER", "OK,SWAY,ACCEL", "OK,SWAY,CLEAR")):
            self.event("info", "Crane anti-sway: " + line.split(",", 2)[2])
        elif line.startswith(("ERR,SWAY", "ERR,usage: SWAY")):
            self.event("warn", "Crane anti-sway: " + line.split(",", 1)[1])
        elif line.startswith("RIG,AUTO,enabled="):
            kv = dict(p.split("=", 1) for p in line.split(",")[2:] if "=" in p)
            with self.lock:
                self.rig_status.update({"auto_" + k: v for k, v in kv.items()})
        elif line.startswith(("RIG,AUTO,STEP", "RIG,AUTO,ABORT", "RIG,AUTO,LIFT", "RIG,AUTO,LOWER", "RIG,AUTO,TRAVEL",
                              "RIG,AUTO,MAGNET")):
            parts = line.split(",", 3)
            kind = parts[2]
            text = parts[3] if len(parts) > 3 else ""
            with self.lock:
                if kind == "STEP":
                    self.rig_status["auto_state"] = text.split(",", 1)[0]
                elif kind == "ABORT":
                    self.rig_status["auto_state"] = "ABORTED"
                    self.rig_status["auto_reason"] = text
            self.event("warn" if kind == "ABORT" else "info",
                       f"Auto {kind.lower()}: " + (text.replace(",", ": ", 1) if kind == "STEP" else text))
        elif line.startswith(("RIG,DRIVE,state=", "RIG,MAGNET,state=")):
            # Current-sensor voltage + calibration for the Zero / Calibrate tools (drv_ / mag_ keys).
            kv = dict(p.split("=", 1) for p in line.split(",")[2:] if "=" in p)
            prefix = "drv_" if line.startswith("RIG,DRIVE") else "mag_"
            with self.lock:
                self.rig_status.update({prefix + k: v for k, v in kv.items()})
        elif line.startswith(("OK,DRIVE,IZERO", "OK,DRIVE,ICAL", "OK,DRIVE,ICLEAR", "OK,MAGNET,ZERO", "OK,MAGNET,CAL")):
            self.event("info", "Crane current sensor: " + line.split(",", 1)[1].replace(",", " ", 2))
        elif line.startswith(("ERR,DRIVE,I", "ERR,MAGNET,ZERO", "ERR,MAGNET,CAL", "ERR,usage: DRIVE ICAL", "ERR,usage: MAGNET CAL")):
            self.event("warn", "Crane current sensor: " + line.split(",", 1)[1])
        elif line.startswith(("RIG,DRIVE,SENSOR", "RIG,MAGNET,SENSOR")):
            bad = any(k in line for k in ("outside", "ADC limit", "UNDIVIDED"))   # v5.4.1 clip / divider warnings
            self.event("warn" if bad else "info", "Crane: " + line.split(",", 3)[3])
        elif line.startswith(("RIG,LOAD_TARE", "RIG,LOAD_CAL")):
            self.event("info", "Crane load cell: " + line[4:].replace("_", " ").replace(",done", " done").lower())
        elif line.startswith("RIG,BOOT,"):
            with self.lock:
                self._rig_resync = True
            self.event("warn", f"Crane rebooted - setting it to channel {self.channel}, power {self.pa}")
        elif line.startswith(("RIG,WARN", "RIG,ERR")):
            self.event("warn", "Crane: " + line.split(",", 2)[2])
        elif line.startswith("RIG,CMD,"):
            self.event("crane", "Crane applied " + line[len("RIG,CMD,"):])

    def _rig_load_stream(self) -> None:
        """Keeps the crane printing its own load reading at 5 Hz (LOAD WATCH), so the
        USB cross-check under Load updates live instead of every 5 s heartbeat."""
        while not self._stop.is_set() and self._rig:
            try:
                self._rig.send("LOAD WATCH 30")
                self._rig.send("SWAY")        # v5.4.0: anti-sway settings / rope source for the page
            except (serial.SerialException, OSError):
                return
            self._stop.wait(25.0)

    # ------------------------------------------------------------------ main loop
    def run(self) -> None:
        rig = None
        if self.rig_port:
            try:
                rig = SerialLines(self.rig_port, "rig", self._on_rig_line)
                self._rig = rig
                self.rig_connected = True
                self._rig_resync = True
                self.event("info", f"Listening to the crane console on {self.rig_port}")
                threading.Thread(target=self._rig_load_stream, daemon=True, name="rig-load").start()
            except serial.SerialException as exc:
                self.event("warn", f"Crane console {self.rig_port} not available ({exc}) - continuing without it")
        while not self._stop.is_set():
            try:
                gs = SerialLines(self.gs_port, "gs")
            except serial.SerialException as exc:
                self._set_state("port_error", f"cannot open {self.gs_port}: {exc}")
                time.sleep(2.0)
                continue
            try:
                if self._connect(gs):
                    self._control_loop(gs)
            except (serial.SerialException, OSError) as exc:
                self._set_state("port_error", f"{self.gs_port} disconnected: {exc}")
                self._latch_link_stop(f"Ground station {self.gs_port} disconnected")
            finally:
                gs.close()
            time.sleep(2.0)
        if rig:
            self._rig = None
            rig.close()
        self._csv_fh.close()
        self._event_fh.close()

    def _set_state(self, state: str, detail: str = "") -> None:
        changed = state != self.state
        with self.lock:
            self.state, self.state_detail = state, detail
        if changed:
            level = "info" if state in ("running", "connecting") else "warn"
            self.event(level, f"Link {state}" + (f": {detail}" if detail else ""))

    def _connect(self, gs: SerialLines) -> bool:
        self._set_state("connecting", f"checking ground station on {self.gs_port}")
        time.sleep(0.3)
        gs.drain()
        # 1. USB check mode
        token = f"dash{int(time.time()) % 100000}"
        gs.send(f"ECHO {token}")
        if not gs.wait(rf"^ECHO,{token}$", 3.0):
            gs.send("")   # a bare Enter makes the GS re-print its banner if it just booted
            if not gs.wait(r"^READY|^ECHO", 3.0):
                self._set_state("check_failed", "no ECHO reply - is the Increment 4 ground-station firmware flashed?")
                return False
        # 2. set up Normal Crane Control Mode, ICD profile, power, channel
        for cmd, pat in (("APP", r"^OK,app_ch="), ("PROFILE ICD", r"^OK,PROFILE"), (f"PA {self.pa}", r"^OK,PA"),
                         (f"CH {self.channel}", r"^OK,CH")):
            gs.send(cmd)
            reply = gs.wait(pat + r"|^ERR", 3.0)
            if not reply or reply.startswith("ERR"):
                self._set_state("check_failed", f"'{cmd}' -> {reply or 'no reply'}")
                return False
        # 3. radio check
        gs.send("INFO")
        link_line = gs.wait(r"^GS,LINK,", 3.0)
        gs.wait(r"^OK,INFO", 1.0)
        if not link_line:
            self._set_state("check_failed", "no GS,LINK line from INFO")
            return False
        d = dict(p.split("=", 1) for p in link_line.split(",")[2:] if "=" in p)
        with self.lock:
            self.gs_link = d
        if d.get("radio") != "OK" or d.get("ch") != str(self.channel) or d.get("rate") != "2M" or d.get("profile") != "ICD":
            self._set_state("check_failed", f"ground station not in ICD mode: {link_line}")
            return False
        self.event("info", f"Ground station ready: ch {d.get('ch')}, {d.get('rate')}bps, PA {d.get('pa')}, "
                           f"profile {d.get('profile')}")
        self._set_state("running")
        return True

    # ------------------------------------------------------------------ radio settings
    def _rig_cmd(self, cmd: str, ok_pattern: str) -> str | None:
        """Sends a console command to the crane over USB; returns its reply line (or None)."""
        rig = self._rig
        if not rig:
            return None
        try:
            rig.drain()
            rig.send(cmd)
        except (serial.SerialException, OSError) as exc:
            return f"ERR,{exc}"
        return rig.wait(ok_pattern + r"|^ERR", 1.0)

    @staticmethod
    def _rig_ok(reply: str | None) -> bool:
        return bool(reply) and reply.startswith("OK") and "cfg_errors=0" in reply

    def _note_crane(self, **kv) -> None:
        with self.lock:
            self.rig_status.update({k: str(v) for k, v in kv.items()})

    def _resync_crane(self) -> None:
        """Puts the crane on the dashboard's channel and power (after it boots or the console opens)."""
        if not self._rig:
            return
        r_ch = self._rig_cmd(f"CH {self.channel}", r"^OK,CH,")
        r_pa = self._rig_cmd(f"PA {self.pa}", r"^OK,PA,")
        if self._rig_ok(r_ch) and self._rig_ok(r_pa):
            self._note_crane(ch=self.channel, pa=self.pa)
            self.event("info", f"Crane set over USB to channel {self.channel}, power {self.pa}")
        else:
            self.event("warn", f"Could not set the crane over USB: CH -> {r_ch or 'no reply'}, PA -> {r_pa or 'no reply'}")

    def _set_power(self, gs: SerialLines, pa: str) -> None:
        r_crane = self._rig_cmd(f"PA {pa}", r"^OK,PA,") if self._rig else None
        gs.send(f"PA {pa}")
        r_gs = gs.wait(r"^OK,PA|^ERR", 2.0)
        gs_ok = bool(r_gs) and r_gs.startswith("OK")
        if gs_ok:
            self.pa = pa
            with self.lock:
                self.gs_link["pa"] = pa
        if not self._rig:
            crane = "unchanged (no --rig-port, so its replies stay at the old power)"
        elif self._rig_ok(r_crane):
            crane = "set over USB"
            self._note_crane(pa=pa)
        else:
            crane = f"NOT set ({r_crane or 'no reply'})"
        level = "info" if gs_ok and (not self._rig or self._rig_ok(r_crane)) else "warn"
        self.event(level, f"Radio power {pa} ({radio.PA_DBM[pa]} dBm): ground station "
                          f"{'set' if gs_ok else 'NOT set (' + (r_gs or 'no reply') + ')'}, crane {crane}")

    def _set_channel(self, gs: SerialLines, ch: int, revert: bool = False) -> None:
        old = self.channel
        r_crane = self._rig_cmd(f"CH {ch}", r"^OK,CH,")
        if not self._rig_ok(r_crane):
            if r_crane and r_crane.startswith("OK"):          # switched but registers didn't read back
                self._rig_cmd(f"CH {old}", r"^OK,CH,")
            self.event("warn", f"Channel {ch} not applied - the crane replied {r_crane or 'nothing'}; staying on {old}")
            return
        gs.send(f"CH {ch}")
        r_gs = gs.wait(r"^OK,CH|^ERR", 2.0)
        if not r_gs or not r_gs.startswith("OK"):
            self._rig_cmd(f"CH {old}", r"^OK,CH,")
            self.event("warn", f"Channel {ch} not applied - the ground station replied {r_gs or 'nothing'}; "
                               f"crane put back on {old}")
            return
        self.channel = ch
        with self.lock:
            self.gs_link["ch"] = str(ch)
        self._note_crane(ch=ch)
        if revert:
            self.event("warn", f"Back on channel {ch} ({2400 + ch} MHz). If the crane shows a wireless-timeout "
                               "fault, press Reset faults")
        else:
            self._ch_verify = {"old": old, "fails": 0}
            self.event("info", f"Channel {old} -> {ch} ({2400 + ch} MHz): crane switched over USB, ground station "
                               "switched - checking the link")

    def _check_new_channel(self, ok: int) -> None:
        v = self._ch_verify
        if ok:
            self._ch_verify = None
            self.event("info", f"Channel {self.channel} confirmed: the crane is answering")
            return
        v["fails"] += 1
        if v["fails"] >= CH_VERIFY_FAILS:
            self._ch_verify = None
            self.event("warn", f"No ACK on channel {self.channel} after {CH_VERIFY_FAILS} commands - "
                               f"switching both ends back to {v['old']}")
            with self.lock:
                self.pending_ch = None
            # applied between the next two commands, without another verification round
            self._revert_to = v["old"]

    def _control_loop(self, gs: SerialLines) -> None:
        next_t = time.monotonic()
        last_t = next_t
        while not self._stop.is_set():
            if not gs.alive:
                raise serial.SerialException("reader stopped")
            now = time.monotonic()
            dt_s = now - last_t
            last_t = now

            with self.lock:
                pa, self.pending_pa = self.pending_pa, None
                ch, self.pending_ch = self.pending_ch, None
                resync, self._rig_resync = self._rig_resync, False
                # deadman
                if self.last_heartbeat and now - self.last_heartbeat > DEADMAN_S and not self.deadman_tripped:
                    self.deadman_tripped = True
                    self.target_trolley = self.target_hoist = 0.0
                    trip = True
                else:
                    trip = False
                cmd = icd.Command(
                    msg_type=icd.MSG_PING if self.ping_requested else icd.MSG_MOVE,
                    sequence=self.seq, soft_stop=self.soft_stop, reset=self.pulse_reset > 0,
                    auto=self.auto, zero_pos=self.pulse_zero > 0, hold_brake=self.hold_brake,
                    magnet_fault_off=self.magnet_fault_off,
                    magnet_on=self.magnet_on)
                self.ping_requested = False
                self.pulse_reset = max(0, self.pulse_reset - 1)
                self.pulse_zero = max(0, self.pulse_zero - 1)
                tgt_t = 0.0 if self.soft_stop else self.target_trolley
                tgt_h = 0.0 if self.soft_stop else self.target_hoist
                vt = self.ramp_trolley.step(tgt_t, dt_s)
                vh = self.ramp_hoist.step(tgt_h, dt_s)
                cmd.trolley_cmd = round(vt)
                cmd.hoist_cmd = round(vh)
                ramping = not (self.ramp_trolley.settled and self.ramp_hoist.settled)
                cmd.segment_idx = (self.ramp_trolley.steps + self.ramp_hoist.steps) & 0xFF if ramping else 0
            if trip:
                self.event("warn", f"Deadman: no heartbeat from the dashboard page for {DEADMAN_S:.0f} s - "
                                   "speeds ramped to 0")
            if resync:
                self._resync_crane()
            if pa:
                self._set_power(gs, pa)
            if ch is not None:
                self._set_channel(gs, ch)
            if self._revert_to is not None:
                back, self._revert_to = self._revert_to, None
                self._set_channel(gs, back, revert=True)

            frame = icd.pack_downlink(cmd)
            with self.lock:
                self._send_times.append(time.monotonic())
            gs.send("CMD " + frame.hex().upper())
            others: list[str] = []
            reply = gs.wait(r"^ACK,|^ERR", ACK_TIMEOUT_S, others)
            for o in others:
                if o.startswith("ERR"):
                    self.event("warn", f"Ground station: {o}")
            self._handle_reply(cmd, frame, reply)

            self.seq = (self.seq + 1) & 0xFF
            # v5.4.0 FW-R8: keep the 20 Hz grid. A late cycle is made up on the next one (next_t is
            # NOT reset), so the average rate stays at --rate; only if the loop is more than one whole
            # period behind (serial stalled) is the grid re-anchored, without a burst of catch-up frames.
            next_t += self.period
            now2 = time.monotonic()
            if now2 - next_t > self.period:
                next_t = now2
                self.late_slots += 1
            sleep = next_t - now2
            if sleep > 0.002:
                time.sleep(sleep - 0.0015)          # coarse sleep, then a short spin for the last ~1.5 ms
            while time.monotonic() < next_t:
                pass

    def _handle_reply(self, cmd: icd.Command, frame: bytes, reply: str | None) -> None:
        ok, rtt, arc, payload = 0, None, 0, b""
        m = ACK_RX.match(reply) if reply else None
        if m:
            ok = int(m.group(1))
            payload = bytes.fromhex(m.group(2)) if m.group(2) else b""
            rtt = int(m.group(3)) if m.group(3) else None
            arc = int(m.group(4)) if m.group(4) else 0
        tlm = None
        if ok and len(payload) == icd.FRAME_BYTES:
            try:
                tlm = icd.unpack_uplink(payload)
            except ValueError as exc:
                self.event("warn", f"Bad telemetry frame: {exc}")
        now = time.monotonic()
        with self.lock:
            self.sent += 1
            self.acked += ok
            self.window.append((ok, rtt, arc))
            self.last_down = frame
            self.last_cmd = icd.unpack_downlink(frame)
            if ok:
                self.consecutive_fail = 0
            else:
                self.consecutive_fail += 1
            if tlm:
                self.last_up = payload
                self.telemetry = tlm.to_dict()
                self._tlm_time = now
                self.history.append({"t": round(time.time(), 2), "trolley_pos": tlm.trolley_pos_mm,
                                     "hoist_pos": tlm.hoist_pos_mm, "load": tlm.load_kg,
                                     "cmd_trolley": cmd.trolley_cmd, "cmd_hoist": cmd.hoist_cmd})
            state = self.state
        if self._ch_verify is not None:
            self._check_new_channel(ok)
        # link state from consecutive failures
        if self.consecutive_fail >= LOST_AFTER_FAILS and state == "running":
            self._set_state("lost", f"{self.consecutive_fail} commands in a row without an ACK - check the crane")
            self._latch_link_stop("Radio link lost")
        elif ok and state == "lost":
            self._set_state("running", "ACKs are coming back")
        if tlm and tlm.fault_flags != self._last_faults:
            new = tlm.fault_flags & ~self._last_faults
            cleared = self._last_faults & ~tlm.fault_flags
            for bit, name in icd.FAULT_FLAGS.items():
                if new >> bit & 1:
                    self.event("fault", f"Fault raised: {name} (error code {tlm.error_code})")
                if cleared >> bit & 1:
                    self.event("info", f"Fault cleared: {name}")
            self._last_faults = tlm.fault_flags
        if tlm:
            self._check_estop(tlm)
            self._check_auto(tlm)
        t = tlm
        self._csv.writerow([
            dt.datetime.now().isoformat(timespec="milliseconds"), cmd.sequence, ok, rtt if rtt is not None else "",
            arc, cmd.msg_type, cmd.mode_flags, cmd.trolley_cmd, cmd.hoist_cmd, int(cmd.magnet_on), cmd.segment_idx,
            t.seq_ack if t else "", t.trolley_pos_mm if t else "", t.hoist_pos_mm if t else "",
            t.trolley_vel_mm_s if t else "", t.hoist_vel_mm_s if t else "", t.load_kg if t else "",
            t.vfd_current_a if t else "", t.magnet_current_a if t else "", t.magnet_status if t else "",
            t.error_code if t else "", t.fault_flags if t else "", t.system_health if t else "",
            frame.hex().upper(), payload.hex().upper(),
            t.sway_flags if t else "", t.sway_len_mm if t else "", t.sway_period_s if t else "",
            t.sway_angle_deg if t else ""])
        if cmd.sequence % 20 == 0:
            self._csv_fh.flush()
