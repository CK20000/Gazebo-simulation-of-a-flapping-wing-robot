"""The review page: one self-contained HTML file (no server, no internet) that shows what the importer found
and lets the user correct it.

    top / side / front views of the model in the flight frame, every link coloured by its role
    a table: link, joint, proposed role, side, partner, driven / controlled, confidence and the reasons
    the flight frame (forward / up axis of the model) and the drive settings (stroke, frequency, type)
    "Download corrected mapping.json": feed it back with  --mapping <file>
"""
from __future__ import annotations

import html
import json

COLORS = {"wing": "#2f6fd0", "tail": "#2e9e5b", "fin": "#d07a2f", "canard": "#8e44ad", "control": "#c0392b",
          "mechanism": "#7f8c8d", "ignore": "#cccccc", "body": "#444444"}

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>Ornithopter import review: __NAME__</title>
<style>
body { font-family: system-ui, sans-serif; margin: 18px; color: #222; }
h1 { font-size: 20px; } h2 { font-size: 16px; margin-top: 22px; }
table { border-collapse: collapse; font-size: 13px; }
td, th { border: 1px solid #ccc; padding: 4px 6px; vertical-align: top; }
th { background: #f2f2f2; }
.views { display: flex; gap: 14px; flex-wrap: wrap; }
.view { border: 1px solid #ddd; }
.reason { color: #555; font-size: 12px; }
.low { background: #fff3cd; }
.legend span { display: inline-block; padding: 2px 8px; margin-right: 6px; color: #fff; border-radius: 3px; font-size: 12px; }
button { font-size: 14px; padding: 6px 14px; }
.warn { color: #a05a00; }
</style></head><body>
<h1>Ornithopter import review: __NAME__</h1>
<p>Source: <code>__SOURCE__</code>.  Check the role of every moving part, the left/right sides and partners, the flight
frame and the drive settings.  Rows with a low confidence are highlighted.  When everything is right, download the
corrected mapping and run the importer again with <code>--mapping mapping.json</code>.</p>
<div class="legend" id="legend"></div>
<div class="views">
 <div><b>top (forward to the right, left up)</b><br><svg id="top" class="view" width="460" height="300"></svg></div>
 <div><b>side (forward to the right, up)</b><br><svg id="side" class="view" width="460" height="300"></svg></div>
 <div><b>front (left to the left... seen from ahead: left on the right)</b><br><svg id="front" class="view" width="300" height="300"></svg></div>
</div>
<h2>Flight frame</h2>
<p>Forward axis of the model <select id="forward"></select> &nbsp; up axis <select id="up"></select>
 &nbsp; <span class="reason" id="frame_reasons"></span></p>
<h2>Moving parts</h2>
<table id="items"><tr><th>link</th><th>joint</th><th>role</th><th>side</th><th>partner</th><th>driven by the flapping mechanism</th>
<th>attitude control surface</th><th>confidence</th><th>why</th></tr></table>
<h2>Drive</h2>
<p>type <select id="drive_type"><option value="prescribed">prescribed (ideal crank speed)</option><option value="motor">motor + gearbox</option></select>
 &nbsp; stroke amplitude [deg] <input id="amp" size="5"> &nbsp; middle of the stroke [deg] <input id="mid" size="5">
 &nbsp; highest flapping frequency [Hz] <input id="fmax" size="5"> &nbsp; gear ratio (motor; empty = from the frequency) <input id="gear" size="5"></p>
<h2>Notes</h2><ul id="notes"></ul>
<p><button onclick="download()">Download corrected mapping.json</button></p>
<script>
const MAPPING = __MAPPING__;
const OUTLINES = __OUTLINES__;
const COLORS = __COLORS__;
const ROLES = ["wing", "tail", "fin", "canard", "control", "mechanism", "ignore"];
const AXES = {"+x": [1,0,0], "-x": [-1,0,0], "+y": [0,1,0], "-y": [0,-1,0], "+z": [0,0,1], "-z": [0,0,-1]};
function axisName(v) { let best = "+x", bd = -9; for (const k in AXES) { const d = AXES[k][0]*v[0]+AXES[k][1]*v[1]+AXES[k][2]*v[2]; if (d > bd) { bd = d; best = k; } } return best; }
function roleOf(link) { if (link === MAPPING.body) return "body"; const it = MAPPING.items.find(i => i.link === link); return it ? it.role : "ignore"; }
function draw() {
  const views = {top: [0, 1, 460, 300], side: [0, 2, 460, 300], front: [1, 2, 300, 300]};
  for (const v in views) {
    const [a, b, w, h] = views[v];
    const svg = document.getElementById(v); svg.innerHTML = "";
    let xs = [], ys = [];
    for (const l in OUTLINES) for (const p of OUTLINES[l][v]) { xs.push(p[0]); ys.push(p[1]); }
    if (!xs.length) continue;
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    const s = 0.9 * Math.min(w / (x1 - x0 || 1), h / (y1 - y0 || 1));
    const flip = v === "front" ? -1 : 1;
    for (const l in OUTLINES) {
      const pts = OUTLINES[l][v].map(p => [w / 2 + flip * s * (p[0] - (x0 + x1) / 2), h / 2 - s * (p[1] - (y0 + y1) / 2)]);
      const poly = document.createElementNS("http://www.w3.org/2000/svg", "polygon");
      poly.setAttribute("points", pts.map(p => p.join(",")).join(" "));
      const role = roleOf(l);
      poly.setAttribute("fill", COLORS[role] || "#999"); poly.setAttribute("fill-opacity", role === "body" ? 0.25 : 0.55);
      poly.setAttribute("stroke", "#222"); poly.setAttribute("stroke-width", 0.5);
      const title = document.createElementNS("http://www.w3.org/2000/svg", "title"); title.textContent = l + " (" + role + ")";
      poly.appendChild(title); svg.appendChild(poly);
    }
  }
}
function select(options, value, onchange) {
  const s = document.createElement("select");
  for (const o of options) { const e = document.createElement("option"); e.value = o; e.textContent = o || "(none)"; if (o === value) e.selected = true; s.appendChild(e); }
  s.onchange = () => { onchange(s.value); draw(); };
  return s;
}
function build() {
  const legend = document.getElementById("legend");
  for (const r in COLORS) { const e = document.createElement("span"); e.style.background = COLORS[r]; e.textContent = r; legend.appendChild(e); }
  const table = document.getElementById("items");
  const links = MAPPING.items.map(i => i.link);
  for (const it of MAPPING.items) {
    const tr = document.createElement("tr"); if (it.confidence < 0.45) tr.className = "low";
    const cells = [it.link, it.joint || "-"];
    for (const c of cells) { const td = document.createElement("td"); td.textContent = c; tr.appendChild(td); }
    let td = document.createElement("td"); td.appendChild(select(ROLES, it.role, v => { it.role = v; })); tr.appendChild(td);
    td = document.createElement("td"); td.appendChild(select(["left", "right", "center"], it.side, v => { it.side = v; })); tr.appendChild(td);
    td = document.createElement("td"); td.appendChild(select([""].concat(links.filter(l => l !== it.link)), it.partner, v => { it.partner = v; })); tr.appendChild(td);
    for (const key of ["drive", "control"]) {
      td = document.createElement("td"); const cb = document.createElement("input"); cb.type = "checkbox"; cb.checked = !!it[key];
      cb.onchange = () => { it[key] = cb.checked; }; td.appendChild(cb); tr.appendChild(td);
    }
    td = document.createElement("td"); td.textContent = it.confidence; tr.appendChild(td);
    td = document.createElement("td"); td.className = "reason"; td.innerHTML = it.reasons.map(r => r.replace(/</g, "&lt;")).join("<br>"); tr.appendChild(td);
    table.appendChild(tr);
  }
  const fwd = document.getElementById("forward"), up = document.getElementById("up");
  for (const k in AXES) { for (const s of [fwd, up]) { const e = document.createElement("option"); e.value = k; e.textContent = k; s.appendChild(e); } }
  fwd.value = axisName(MAPPING.frame.forward); up.value = axisName(MAPPING.frame.up);
  document.getElementById("frame_reasons").textContent = "confidence " + MAPPING.frame.confidence + ": " + MAPPING.frame.reasons.join("; ");
  document.getElementById("drive_type").value = MAPPING.drive.type;
  document.getElementById("amp").value = MAPPING.drive.stroke_amplitude_deg;
  document.getElementById("mid").value = MAPPING.drive.mid_stroke_deg;
  document.getElementById("fmax").value = MAPPING.drive.max_frequency_hz;
  document.getElementById("gear").value = MAPPING.drive.gear_ratio || "";
  const notes = document.getElementById("notes");
  for (const n of (MAPPING.warnings || [])) { const li = document.createElement("li"); li.className = "warn"; li.textContent = n; notes.appendChild(li); }
  draw();
}
function cross(a, b) { return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]; }
function download() {
  const out = JSON.parse(JSON.stringify(MAPPING));
  const f = AXES[document.getElementById("forward").value], u = AXES[document.getElementById("up").value];
  if (Math.abs(f[0]*u[0]+f[1]*u[1]+f[2]*u[2]) > 0.5) { alert("forward and up must be different axes"); return; }
  out.frame.forward = f; out.frame.up = u; out.frame.left = cross(u, f); out.frame.reasons.push("set on the review page");
  out.drive.type = document.getElementById("drive_type").value;
  out.drive.stroke_amplitude_deg = parseFloat(document.getElementById("amp").value);
  out.drive.mid_stroke_deg = parseFloat(document.getElementById("mid").value);
  out.drive.max_frequency_hz = parseFloat(document.getElementById("fmax").value);
  const gear = parseFloat(document.getElementById("gear").value); out.drive.gear_ratio = isNaN(gear) ? null : gear;
  out.reviewed = true;
  const blob = new Blob([JSON.stringify(out, null, 1)], {type: "application/json"});
  const a = document.createElement("a"); a.href = URL.createObjectURL(blob); a.download = "mapping.json"; a.click();
}
build();
</script></body></html>
"""


def write_review(path, mapping: dict, outlines: dict) -> None:
    text = PAGE.replace("__NAME__", html.escape(mapping.get("name", "")))
    text = text.replace("__SOURCE__", html.escape(mapping.get("source", "")))
    text = text.replace("__MAPPING__", json.dumps(mapping))
    text = text.replace("__OUTLINES__", json.dumps(outlines))
    text = text.replace("__COLORS__", json.dumps(COLORS))
    path.write_text(text, encoding="utf-8")
