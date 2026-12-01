// REII crane console - performance targets per work package (27 Nov).
// Records runs from the live telemetry the page already receives and compares them with the
// targets in SysRS v1.0 4.3.4 (PT1-PT3), the general requirements (2-5) and ICD Table 32.
// Run detection follows tools/session_report.py, so the numbers here and in SUMMARY.md agree;
// that script works on the 20 Hz telemetry.csv and stays the reference for the report.
"use strict";

(function () {
  const $ = (id) => document.getElementById(id);
  const KEY = "reii_perf_v1";
  const MAX_RUNS = 12;

  // ---------------------------------------------------------------- recorded data
  const blank = () => ({
    since: new Date().toISOString(),
    trolley: [],   // {t, peak, at1, t1, travel, load, sway}
    hoist: [],     // {t, dir, travel, dur, mean, peak, t1600, load}
    engage: [],    // {t, s}   s = null: no 'holding' within 5 s
    release: [],   // {t, s}
    holds: [],     // {t, kg, dur}
    stops: [],     // {t, kind, s}
    vfdPeak: null, vfdFaults: 0, ocFaults: 0, brakeDriftMax: null,
    rttMax: null, rttSum: 0, rttN: 0, rateMin: null, perWorst: null,
  });
  let rec = blank();
  try {
    const saved = JSON.parse(localStorage.getItem(KEY) || "null");
    if (saved && saved.trolley) rec = Object.assign(blank(), saved);
  } catch { /* storage blocked: records live for this page only */ }
  let dirty = false;
  setInterval(() => {
    if (!dirty) return;
    dirty = false;
    try { localStorage.setItem(KEY, JSON.stringify(rec)); } catch { /* ignore */ }
  }, 2000);
  const push = (arr, item) => { arr.push(item); while (arr.length > MAX_RUNS) arr.shift(); dirty = true; };

  // ---------------------------------------------------------------- live detectors
  const now = () => Date.now() / 1000;
  let lastSeq = null, prevHealth = 0, prevSoft = false, prevMag = false, prevFault = 0;
  let tRest = null, tRun = null, hRest = null, hRun = null;
  let engageT0 = null, releaseT0 = null, hold = null, brakeHold = null, stop = null;
  let magCurrentRecent = 0, runningSince = null;
  const recent = [];   // last ~1 s of speeds, for "was it moving?"

  function sample(s) {
    const t = s.telemetry;
    if (s.state === "running") { if (runningSince === null) runningSince = now(); } else runningSince = null;
    sampleLink(s);
    if (!t || s.telemetry_age_s === null || s.telemetry_age_s > 0.5) return;
    if (t.seq_ack === lastSeq) return;   // same telemetry frame as last time
    lastSeq = t.seq_ack;
    const T = now();
    const tv = Math.abs(t.trolley_vel_mm_s || 0), hv = Math.abs(t.hoist_vel_mm_s || 0);
    const load = t.load_kg >= 6553.5 ? null : t.load_kg;
    recent.push({ T, tv, hv });
    while (recent.length && recent[0].T < T - 1) recent.shift();

    // MCTR I - trolley runs from rest (PT1: speed at 1 m from the departure point)
    if (!tRun) {
      if (tv < 5) tRest = t.trolley_pos_mm;
      if (tv >= 15 && tRest !== null) tRun = { t: T, p0: tRest, peak: 0, at1: null, t1: null, loads: [], sway: 0, slow: null };
    }
    if (tRun) {
      tRun.peak = Math.max(tRun.peak, tv);
      tRun.sway = Math.max(tRun.sway, Math.abs(Number(t.sway_angle_deg || 0)));
      if (load !== null) tRun.loads.push(load);
      const d = Math.abs(t.trolley_pos_mm - tRun.p0);
      if (tRun.at1 === null && d >= 1000) { tRun.at1 = tv; tRun.t1 = T - tRun.t; }
      tRun.slow = tv < 5 ? (tRun.slow ?? T) : null;
      if (tRun.slow !== null && T - tRun.slow >= 0.5) {
        if (d >= 50) push(rec.trolley, { t: tRun.t, peak: tRun.peak, at1: tRun.at1, t1: tRun.t1, travel: d,
                                         load: avg(tRun.loads), sway: tRun.sway });
        tRun = null; tRest = t.trolley_pos_mm;
      }
    }

    // MCTR II - hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
    if (!hRun) {
      if (hv < 2) hRest = t.hoist_pos_mm;
      if (hv >= 5 && hRest !== null) hRun = { t: T, p0: hRest, peak: 0, t1600: null, loads: [], slow: null };
    }
    if (hRun) {
      hRun.peak = Math.max(hRun.peak, hv);
      if (load !== null) hRun.loads.push(load);
      const d = t.hoist_pos_mm - hRun.p0;
      if (hRun.t1600 === null && Math.abs(d) >= 1600) hRun.t1600 = T - hRun.t;
      hRun.slow = hv < 2 ? (hRun.slow ?? T) : null;
      if (hRun.slow !== null && T - hRun.slow >= 0.5) {
        const dur = hRun.slow - hRun.t;
        if (Math.abs(d) >= 20 && dur > 0)
          push(rec.hoist, { t: hRun.t, dir: d > 0 ? "UP" : "DOWN", travel: Math.abs(d), dur, mean: Math.abs(d) / dur,
                            peak: hRun.peak, t1600: hRun.t1600, load: avg(hRun.loads) });
        hRun = null; hRest = t.hoist_pos_mm;
      }
    }

    // MCTR II FR6 - drift while the brake is clamped and the hoist is not commanded
    const clamped = (t.system_health & 0x08) && Math.abs(s.operator.cmd_hoist || 0) < 0.5;
    if (clamped) {
      if (!brakeHold) brakeHold = { p0: t.hoist_pos_mm, t: T };
      if (T - brakeHold.t >= 2) {
        const drift = Math.abs(t.hoist_pos_mm - brakeHold.p0);
        if (rec.brakeDriftMax === null || drift > rec.brakeDriftMax) { rec.brakeDriftMax = drift; dirty = true; }
      }
    } else brakeHold = null;

    // EEII II - magnet engage / release times (general requirements 2 and 4) and load held (PT3)
    const magCmd = !!s.operator.magnet_on;
    if (magCmd && !prevMag) { engageT0 = T; releaseT0 = null; }
    if (!magCmd && prevMag) { releaseT0 = magCurrentRecent >= 0.5 ? T : null; engageT0 = null; }
    prevMag = magCmd;
    if (engageT0 !== null) {
      if (t.magnet_status === 1) { push(rec.engage, { t: engageT0, s: T - engageT0 }); engageT0 = null; }
      else if (T - engageT0 > 5) { push(rec.engage, { t: engageT0, s: null }); engageT0 = null; }
    }
    if (releaseT0 !== null) {
      if ((t.magnet_current_a || 0) < 0.5 && t.magnet_status !== 1) { push(rec.release, { t: releaseT0, s: T - releaseT0 }); releaseT0 = null; }
      else if (T - releaseT0 > 6) { push(rec.release, { t: releaseT0, s: null }); releaseT0 = null; }
    }
    magCurrentRecent = t.magnet_current_a || 0;
    if (t.magnet_status === 1) {
      if (!hold) hold = { t: T, kg: 0 };
      if (load !== null) hold.kg = Math.max(hold.kg, load);
    } else if (hold) {
      if (T - hold.t >= 2 && hold.kg > 0.2) push(rec.holds, { t: hold.t, kg: hold.kg, dur: T - hold.t });
      hold = null;
    }

    // EEII I / system - E-stop and soft stop: time to rest (general requirement 5)
    const estop = !!(t.system_health & 0x02), soft = !!s.operator.soft_stop;
    const moving = recent.some((r) => r.tv >= 5 || r.hv >= 2);
    if (!stop && ((estop && !(prevHealth & 0x02)) || (soft && !prevSoft)) && moving)
      stop = { t: T, kind: estop && !(prevHealth & 0x02) ? "E-stop" : "Soft stop" };
    prevHealth = t.system_health; prevSoft = soft;
    if (stop) {
      if (tv < 5 && hv < 2) { push(rec.stops, { t: stop.t, kind: stop.kind, s: T - stop.t }); stop = null; }
      else if (T - stop.t > 5) { push(rec.stops, { t: stop.t, kind: stop.kind, s: null }); stop = null; }
    }

    // EEII I - drive current and protection trips (FR8)
    if (t.vfd_current_a !== undefined && (rec.vfdPeak === null || t.vfd_current_a > rec.vfdPeak)) { rec.vfdPeak = t.vfd_current_a; dirty = true; }
    const rise = t.fault_flags & ~prevFault;
    if (rise & 0x01) { rec.ocFaults++; dirty = true; }
    if (rise & 0x40) { rec.vfdFaults++; dirty = true; }
    prevFault = t.fault_flags;
  }

  function sampleLink(s) {
    const st = s.stats || {};
    if (s.state !== "running" || runningSince === null || now() - runningSince < 10) return;   // settle first
    if (st.rtt_max_ms !== null && st.rtt_max_ms !== undefined && (rec.rttMax === null || st.rtt_max_ms > rec.rttMax)) { rec.rttMax = st.rtt_max_ms; dirty = true; }
    if (st.rtt_avg_ms !== null && st.rtt_avg_ms !== undefined) { rec.rttSum += st.rtt_avg_ms; rec.rttN++; }
    if (st.rate_hz_meas !== null && st.rate_hz_meas !== undefined && (rec.rateMin === null || st.rate_hz_meas < rec.rateMin)) { rec.rateMin = st.rate_hz_meas; dirty = true; }
    // the rolling-window loss is only meaningful while the link is up (a deliberate lost-link test is not "loss")
    if (st.per_pct !== null && st.per_pct !== undefined && !st.consecutive_fail && (rec.perWorst === null || st.per_pct > rec.perWorst)) { rec.perWorst = st.per_pct; dirty = true; }
  }

  const avg = (a) => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : null);
  const best = (arr, f, lowest = false) => {
    let b = null;
    for (const r of arr) { const v = f(r); if (v === null || v === undefined) continue; if (b === null || (lowest ? v < f(b) : v > f(b))) b = r; }
    return b;
  };
  const last = (arr) => (arr.length ? arr[arr.length - 1] : null);
  const f = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v) ? "–" : Number(v).toFixed(d));

  // ---------------------------------------------------------------- targets
  // kind: "min" (higher is better, value >= target), "max" (lower is better, value <= target),
  //       "range" [lo, hi], "info" (no numeric target in the specification; shown, not graded)
  const PACKAGES = [
    {
      code: "MCTR I", name: "Lateral movement", metrics: [
        { id: "pt1", src: "PT1", label: "Trolley speed at 1 m from departure, unloaded", kind: "min", target: 1000, scale: 1250,
          unit: "m/s", div: 1000, d: 2,
          get: () => { const b = best(rec.trolley, (r) => r.at1); const p = best(rec.trolley, (r) => r.peak);
            return b ? { v: b.at1, sub: `best run reached 1 m in ${f(b.t1, 1)} s · peak ${f(p.peak / 1000)} m/s${b.load > 1 ? ` · ${f(b.load, 1)} kg on the hook` : ""}` }
                     : p ? { v: null, text: "no 1 m run yet", sub: `peak ${f(p.peak / 1000)} m/s over ${f(p.travel / 1000)} m` } : null; },
          runs: () => rec.trolley.map((r) => ({ v: r.at1 ?? r.peak, partial: r.at1 === null })) },
        { id: "sway", src: "Gen. req. 3", label: "Peak sway during a trolley run (estimated)", kind: "max", target: 5, scale: 10, unit: "°", div: 1, d: 1,
          get: () => { const l = last(rec.trolley); const w = best(rec.trolley, (r) => r.sway);
            return w ? { v: w.sway, sub: `worst of ${rec.trolley.length} run${rec.trolley.length === 1 ? "" : "s"} · last run ${f(l.sway, 1)}° · pendulum model, no angle sensor` } : null; },
          runs: () => rec.trolley.map((r) => ({ v: r.sway })) },
      ],
    },
    {
      code: "MCTR II", name: "Spooling", metrics: [
        { id: "pt2", src: "PT2", label: "Hoist rate: 1.6 m stroke in ≤ 20 s (≈ 80 mm/s) with 20 kg", kind: "min", target: 80, scale: 100,
          unit: "mm/s", div: 1, d: 0,
          get: () => { const up = rec.hoist.filter((r) => r.dir === "UP" && r.travel >= 100); const b = best(up, (r) => r.mean);
            return b ? { v: b.mean, sub: `best lift: ${f(b.travel / 1000)} m in ${f(b.dur, 1)} s, peak ${f(b.peak, 0)} mm/s` +
                         `${b.t1600 !== null ? ` · 1.6 m in ${f(b.t1600, 1)} s` : ""} · ${f(b.load, 1)} kg` } : null; },
          runs: () => rec.hoist.filter((r) => r.dir === "UP").map((r) => ({ v: r.mean, partial: r.travel < 100 })) },
        { id: "pt2load", src: "PT2 / FR4", label: "Payload on the hook during the best lift", kind: "min", target: 20, scale: 25, unit: "kg", div: 1, d: 1,
          get: () => { const up = rec.hoist.filter((r) => r.dir === "UP" && r.travel >= 100); const b = best(up, (r) => r.mean);
            const h = best(up, (r) => r.load);
            return b ? { v: b.load, sub: h && h !== b ? `heaviest lift so far ${f(h.load, 1)} kg at ${f(h.mean, 0)} mm/s` : "load cell, mean over the run" } : null; } },
        { id: "drift", src: "FR6", label: "Hook drift with the brake clamped (≥ 2 s holds)", kind: "info", unit: "mm", div: 1, d: 0,
          get: () => (rec.brakeDriftMax === null ? null : { v: rec.brakeDriftMax, sub: "requirement: hold the payload without drift" }) },
      ],
    },
    {
      code: "EEII I", name: "Drive electronics", metrics: [
        { id: "stop", src: "Gen. req. 5", label: "E-stop / soft stop while moving: time to stationary", kind: "max", target: 1.5, scale: 3, unit: "s", div: 1, d: 2,
          get: () => { if (!rec.stops.length) return null; const fail = rec.stops.some((r) => r.s === null);
            const w = best(rec.stops.filter((r) => r.s !== null), (r) => r.s); const l = last(rec.stops);
            return { v: fail ? null : w && w.s, sub: fail ? "a stop did not come to rest within 5 s" :
              `worst of ${rec.stops.length} stop${rec.stops.length === 1 ? "" : "s"} · last: ${l.kind} ${f(l.s, 2)} s · ±0.1 s resolution` }; },
          runs: () => rec.stops.map((r) => ({ v: r.s ?? 3, partial: r.s === null })) },
        { id: "vfdI", src: "FR9", label: "Peak hoist drive current", kind: "info", unit: "A", div: 1, d: 1,
          get: () => (rec.vfdPeak === null ? null : { v: rec.vfdPeak, sub: "true RMS from the current-sense signal (no numeric target)" }) },
        { id: "trips", src: "FR8", label: "Protection trips seen (overcurrent / VFD fault)", kind: "info", unit: "", div: 1, d: 0,
          get: () => (rec.vfdPeak === null ? null : { v: rec.ocFaults + rec.vfdFaults, text: `${rec.ocFaults} / ${rec.vfdFaults}`,
            sub: "a trip is the protection working; check the cause in the event log" }) },
      ],
    },
    {
      code: "EEII II", name: "Magnetic attachment", metrics: [
        { id: "pt3", src: "PT3 / FR10", label: "Heaviest load held by the magnet (≥ 2 s)", kind: "min", target: 20, scale: 25, unit: "kg", div: 1, d: 1,
          get: () => { const b = best(rec.holds, (r) => r.kg);
            return b ? { v: b.kg, sub: `held for ${f(b.dur, 0)} s · disturbance-force target is [TBD] in SysRS` } : null; },
          runs: () => rec.holds.map((r) => ({ v: r.kg })) },
        { id: "engage", src: "Gen. req. 2", label: "Engage: command → holding", kind: "max", target: 2, scale: 4, unit: "s", div: 1, d: 2,
          get: () => { if (!rec.engage.length) return null; const fail = rec.engage.some((r) => r.s === null);
            const w = best(rec.engage.filter((r) => r.s !== null), (r) => r.s);
            return { v: fail ? null : w && w.s, sub: fail ? "an engage never reported 'holding' within 5 s" : `worst of ${rec.engage.length} · ±0.1 s resolution` }; },
          runs: () => rec.engage.map((r) => ({ v: r.s ?? 4, partial: r.s === null })) },
        { id: "release", src: "Gen. req. 4", label: "Release: command → coil below 0.5 A", kind: "max", target: 3, scale: 6, unit: "s", div: 1, d: 2,
          get: () => { if (!rec.release.length) return null; const fail = rec.release.some((r) => r.s === null);
            const w = best(rec.release.filter((r) => r.s !== null), (r) => r.s);
            return { v: fail ? null : w && w.s, sub: fail ? "a release did not drop below 0.5 A within 6 s" : `worst of ${rec.release.length}` }; },
          runs: () => rec.release.map((r) => ({ v: r.s ?? 6, partial: r.s === null })) },
      ],
    },
    {
      code: "REII", name: "Remote control dashboard", metrics: [
        { id: "rate", src: "ICD R2.1", label: "Command rate (lowest measured)", kind: "range", target: [20, 50], scale: 60, unit: "Hz", div: 1, d: 1,
          get: (s) => (rec.rateMin === null ? null : { v: rec.rateMin, sub: `now ${f(s && s.stats.rate_hz_meas, 1)} Hz · 0.5 Hz margin allowed for timer jitter` }) },
        { id: "per", src: "ICD Table 32", label: "Packet loss, worst 1 s window while linked", kind: "max", target: 5, scale: 10, unit: "%", div: 1, d: 1,
          get: (s) => (rec.perWorst === null ? null : { v: rec.perWorst, sub: s && s.stats.sent ? `session ${f(100 * (1 - s.stats.acked / s.stats.sent), 2)} % incl. lost-link tests` : "" }) },
        { id: "rtt", src: "ICD Table 32", label: "Round-trip time (max)", kind: "max", target: 4.15, scale: 6, unit: "ms", div: 1, d: 2,
          get: () => (rec.rttMax === null ? null : { v: rec.rttMax, sub: `mean ${f(rec.rttN ? rec.rttSum / rec.rttN : null, 2)} ms` }) },
      ],
    },
  ];
  // range target: allow 0.5 Hz under 20 Hz (the header 'Rate' turns red below 19.5 Hz)
  const RATE_TOL = 0.5;

  function attain(m, v) {
    if (v === null || v === undefined || m.kind === "info") return null;
    if (m.kind === "min") return Math.min(1, Math.max(0, v / m.target));
    if (m.kind === "max") return v <= m.target ? 1 : Math.max(0, m.target / v);
    const [lo, hi] = m.target;
    if (v >= lo - RATE_TOL && v <= hi) return 1;
    return v < lo ? Math.max(0, v / lo) : hi / v;
  }
  const level = (a) => (a === null ? "none" : a >= 0.999 ? "ok" : a >= 0.6 ? "warn" : "bad");
  const targetText = (m) => m.kind === "info" ? "no numeric target" :
    m.kind === "range" ? `${m.target[0]}–${m.target[1]} ${m.unit}` :
    `${m.kind === "min" ? "≥" : "≤"} ${f(m.target / m.div, m.d)} ${m.unit}`;

  // ---------------------------------------------------------------- rendering
  let built = false;
  function build() {
    const rings = $("perfRings"), cards = $("perfCards");
    if (!rings || !cards) return false;
    for (const p of PACKAGES) {
      const r = document.createElement("div");
      r.className = "pring";
      r.id = `ring-${p.code.replace(/\s/g, "")}`;
      r.innerHTML = `<div class="pring-dial"><span>–</span></div><b>${p.code}</b><small>${p.name}</small>`;
      rings.appendChild(r);
      const c = document.createElement("article");
      c.className = "pcard";
      c.innerHTML = `<header><span class="pcode">${p.code}</span><span>${p.name}</span></header>` +
        p.metrics.map((m) => `
        <div class="pm" id="pm-${m.id}">
          <div class="pm-head"><span class="pm-label">${m.label}</span><span class="pm-src">${m.src}</span></div>
          <div class="pm-vals"><b class="pm-val">–</b><span class="pm-target">${m.kind === "info" ? "" : "target "}${targetText(m)}</span></div>
          ${m.kind === "info" ? "" : `<div class="bullet"><i class="bullet-fill"></i>${bulletTarget(m)}</div>`}
          ${m.runs ? `<svg class="pm-runs" viewBox="0 0 240 34" preserveAspectRatio="none" aria-hidden="true"></svg>` : ""}
          <small class="pm-sub"></small>
        </div>`).join("");
      cards.appendChild(c);
    }
    $("perfReset").addEventListener("click", () => {
      rec = blank(); dirty = true; tRun = hRun = hold = stop = null; engageT0 = releaseT0 = null; draw(lastS);
    });
    return true;
  }
  function bulletTarget(m) {
    if (m.kind === "range") {
      const a = (m.target[0] / m.scale) * 100, b = (Math.min(m.scale, m.target[1]) / m.scale) * 100;
      return `<em class="bullet-band" style="left:${a}%;width:${b - a}%"></em>`;
    }
    const x = Math.min(100, (m.target / m.scale) * 100);
    return `${m.kind === "max" ? `<em class="bullet-band" style="left:0;width:${x}%"></em>` : ""}<em class="bullet-mark" style="left:${x}%"></em>`;
  }

  function drawRuns(svg, m, runs) {
    const W = 240, H = 34;
    const n = Math.max(runs.length, 1), bw = Math.min(18, (W - 4) / MAX_RUNS - 3);
    const y = (v) => H - 2 - Math.max(0, Math.min(1, v / m.scale)) * (H - 4);
    let out = "";
    if (m.kind !== "info") {
      const tv = m.kind === "range" ? m.target[0] : m.target;
      out += `<line class="runs-target" x1="0" x2="${W}" y1="${y(tv)}" y2="${y(tv)}"/>`;
    }
    runs.forEach((r, i) => {
      const a = attain(m, r.v);
      const x = W - (n - i) * (bw + 3);
      out += `<rect class="run run-${r.partial ? "part" : level(a)}" x="${x}" y="${y(r.v)}" width="${bw}" height="${Math.max(1, H - 2 - y(r.v))}" rx="1.5">` +
             `<title>${f(r.v / m.div, m.d)} ${m.unit}${r.partial ? " (incomplete)" : ""}</title></rect>`;
    });
    if (!runs.length) out += `<text class="runs-empty" x="${W / 2}" y="${H / 2 + 4}" text-anchor="middle">no runs yet</text>`;
    svg.innerHTML = out;
  }

  let lastS = null;
  function draw(s) {
    for (const p of PACKAGES) {
      const scores = [];
      for (const m of p.metrics) {
        const el = $(`pm-${m.id}`);
        const r = m.get(s);
        const v = r ? r.v : null;
        const a = attain(m, v);
        if (a !== null) scores.push(a);
        el.dataset.level = r ? (m.kind === "info" ? "info" : level(a)) : "none";
        el.querySelector(".pm-val").textContent = r ? (r.text ?? (v === null ? "not met" : `${f(v / m.div, m.d)} ${m.unit}`)) : "not recorded";
        el.querySelector(".pm-sub").textContent = r ? r.sub || "" : "";
        const fill = el.querySelector(".bullet-fill");
        if (fill) fill.style.width = `${v === null ? 0 : Math.min(100, (v / m.scale) * 100)}%`;
        const svg = el.querySelector(".pm-runs");
        if (svg) drawRuns(svg, m, m.runs());
      }
      const ring = $(`ring-${p.code.replace(/\s/g, "")}`);
      const score = scores.length ? scores.reduce((x, y) => x + y, 0) / scores.length : null;
      const dial = ring.querySelector(".pring-dial");
      dial.style.setProperty("--p", score === null ? 0 : score * 100);
      ring.dataset.level = level(score);
      dial.firstChild.textContent = score === null ? "–" : `${Math.round(score * 100)} %`;
      ring.title = score === null ? "Nothing recorded yet" :
        `${scores.length} of ${p.metrics.filter((m) => m.kind !== "info").length} graded targets recorded; ` +
        "mean of (achieved / target), capped at 100 % - SysRS marks scale proportionally";
    }
    const since = new Date(rec.since);
    $("perfSince").textContent = `since ${since.toLocaleDateString()} ${since.toLocaleTimeString([], { hour: "2-digit", minute: "2-digit" })}`;
  }

  let lastDraw = 0;
  window.Perf = {
    update(s) {
      lastS = s;
      if (!built) built = build();
      if (!built) return;
      sample(s);
      const T = performance.now();
      if (T - lastDraw > 400) { lastDraw = T; draw(s); }   // records change slowly: redraw ~2.5x/s
    },
  };
})();
