"""Embedded HTTP server and live HTML5 canvas dashboard for WarningSignNode."""

import json
import logging
import threading
from collections.abc import Callable
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

logger = logging.getLogger(__name__)


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class WarningSignWebServer:
    """Lightweight HTTP server exposing /api/state JSON and a polling canvas UI."""

    def __init__(
        self,
        host: str,
        port: int,
        state_provider: Callable[[], dict[str, Any]],
    ) -> None:
        if port < 0 or port > 65535:
            raise ValueError("port must be between 0 and 65535")

        self.host = host
        self.port = port
        self._state_provider = state_provider
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()

    def start(self) -> int:
        """Starts the background HTTP server and returns the bound port."""
        with self._lock:
            if self._server is not None:
                return self._server.server_port

            state_provider = self._state_provider

            class _RequestHandler(BaseHTTPRequestHandler):
                def log_message(self, format: str, *args: Any) -> None:
                    logger.debug("HTTP %s - " + format, self.address_string(), *args)

                def _send_bytes(
                    self, status: HTTPStatus, content_type: str, body: bytes
                ) -> None:
                    self.send_response(status)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)

                def do_GET(self) -> None:
                    path = self.path.split("?", 1)[0]
                    if path in ("/", "/index.html"):
                        self._send_bytes(
                            HTTPStatus.OK,
                            "text/html; charset=utf-8",
                            _DASHBOARD_HTML.encode("utf-8"),
                        )
                        return
                    if path == "/api/state":
                        payload = json.dumps(state_provider()).encode("utf-8")
                        self._send_bytes(
                            HTTPStatus.OK,
                            "application/json; charset=utf-8",
                            payload,
                        )
                        return
                    self._send_bytes(
                        HTTPStatus.NOT_FOUND,
                        "text/plain; charset=utf-8",
                        b"Not Found",
                    )

            server = _ReusableThreadingHTTPServer(
                (self.host, self.port), _RequestHandler
            )
            bound_port = server.server_port
            thread = threading.Thread(
                target=server.serve_forever,
                kwargs={"poll_interval": 0.2},
                name=f"warning-sign-http-{bound_port}",
                daemon=True,
            )
            self._server = server
            self._thread = thread
            self.port = bound_port
            thread.start()
            return bound_port

    def stop(self) -> None:
        """Shuts down the HTTP server and waits briefly for its thread to exit."""
        with self._lock:
            server = self._server
            thread = self._thread
            self._server = None
            self._thread = None

        if server is not None:
            server.shutdown()
            server.server_close()
        if thread is not None:
            thread.join(timeout=2.0)


_DASHBOARD_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Warning Sign Live Map</title>
  <style>
    :root {
      --bg: #0b1120;
      --panel: #111827;
      --border: #1f2937;
      --text: #e5e7eb;
      --muted: #94a3b8;
      --green: #22c55e;
      --cyan: #38bdf8;
      --amber: #f59e0b;
      --red: #ef4444;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: ui-sans-serif, system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      background: var(--bg);
      color: var(--text);
      padding: 16px;
    }
    .container {
      max-width: 1200px;
      margin: 0 auto;
      display: flex;
      flex-direction: column;
      gap: 12px;
    }
    .header {
      display: flex;
      flex-wrap: wrap;
      justify-content: space-between;
      align-items: center;
      gap: 12px;
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 12px 16px;
    }
    .title { font-size: 1.15rem; font-weight: 700; }
    .meta { color: var(--muted); font-size: 0.85rem; margin-top: 2px; }
    .pill {
      padding: 4px 10px;
      border-radius: 999px;
      font-size: 0.78rem;
      font-weight: 700;
      letter-spacing: 0.04em;
      background: rgba(34, 197, 94, 0.15);
      color: var(--green);
      border: 1px solid rgba(34, 197, 94, 0.4);
    }
    .pill.offline {
      background: rgba(239, 68, 68, 0.15);
      color: var(--red);
      border-color: rgba(239, 68, 68, 0.4);
    }
    .banner {
      border-radius: 10px;
      padding: 12px 16px;
      font-weight: 700;
      display: flex;
      flex-wrap: wrap;
      justify-content: space-between;
      align-items: center;
      gap: 8px;
      border: 1px solid var(--border);
      background: rgba(34, 197, 94, 0.08);
      color: #86efac;
    }
    .banner.alert {
      background: rgba(239, 68, 68, 0.22);
      border-color: var(--red);
      color: #fecaca;
      animation: pulse-banner 1.1s infinite ease-in-out;
    }
    @keyframes pulse-banner {
      0%, 100% { box-shadow: 0 0 0 0 rgba(239, 68, 68, 0.35); }
      50% { box-shadow: 0 0 22px 2px rgba(239, 68, 68, 0.55); }
    }
    .grid {
      display: grid;
      grid-template-columns: minmax(320px, 1.4fr) minmax(280px, 1fr);
      gap: 12px;
      align-items: start;
    }
    @media (max-width: 900px) {
      .grid { grid-template-columns: 1fr; }
    }
    .card {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 12px;
    }
    .card h2 {
      margin: 0 0 10px 0;
      font-size: 0.9rem;
      text-transform: uppercase;
      letter-spacing: 0.06em;
      color: var(--muted);
    }
    .map-wrap {
      position: relative;
      width: 100%;
      aspect-ratio: 1 / 1;
      max-height: 640px;
    }
    canvas {
      width: 100%;
      height: 100%;
      display: block;
      border-radius: 8px;
      background: radial-gradient(circle at center, #0f172a 0%, #060b16 100%);
    }
    .legend {
      display: flex;
      flex-wrap: wrap;
      gap: 10px 14px;
      margin-top: 10px;
      font-size: 0.78rem;
      color: var(--muted);
    }
    .legend-item { display: inline-flex; align-items: center; gap: 6px; }
    .dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
    .side { display: flex; flex-direction: column; gap: 12px; }
    .list { display: flex; flex-direction: column; gap: 8px; }
    .sensors-scroll { max-height: 360px; overflow-y: auto; padding-right: 4px; }
    .row {
      border: 1px solid var(--border);
      border-radius: 8px;
      padding: 8px 10px;
      background: rgba(15, 23, 42, 0.7);
      font-size: 0.84rem;
    }
    .row-head {
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-weight: 600;
      margin-bottom: 4px;
    }
    .row-sub { color: var(--muted); font-size: 0.78rem; }
    .badge {
      font-size: 0.72rem;
      padding: 2px 7px;
      border-radius: 999px;
      font-weight: 700;
    }
    .badge.ok { background: rgba(34, 197, 94, 0.16); color: #86efac; }
    .badge.off { background: rgba(148, 163, 184, 0.18); color: #cbd5e1; }
    .badge.alert { background: rgba(239, 68, 68, 0.25); color: #fca5a5; }
    .badge.pass { background: rgba(56, 189, 248, 0.18); color: #7dd3fc; }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">
      <div>
        <div class="title" id="sign-title">Warning Sign Live Map</div>
        <div class="meta" id="sign-meta">Connecting to node...</div>
      </div>
      <div class="pill" id="conn-pill">CONNECTING</div>
    </div>

    <div class="banner" id="warning-banner">
      <span id="warning-text">STATUS: CLEAR — Monitoring local sensors</span>
      <span id="warning-detail" style="font-weight:500;font-size:0.85rem;"></span>
    </div>

    <div class="grid">
      <div class="card">
        <h2>Local Sensor Radar &amp; Trajectory Projection</h2>
        <div class="map-wrap">
          <canvas id="radar"></canvas>
        </div>
        <div class="legend">
          <span class="legend-item"><span class="dot" style="background:#facc15;"></span>Sign Center</span>
          <span class="legend-item"><span class="dot" style="background:#ef4444;"></span>Target Zone / Alert Track</span>
          <span class="legend-item"><span class="dot" style="background:#22c55e;"></span>Online Sensor</span>
          <span class="legend-item"><span class="dot" style="background:#64748b;"></span>Offline Sensor</span>
          <span class="legend-item"><span class="dot" style="border:2px solid #f59e0b;background:transparent;"></span>Unconfirmed Hit</span>
          <span class="legend-item"><span class="dot" style="background:#38bdf8;"></span>Passing Track / CPA</span>
        </div>
      </div>

      <div class="side">
        <div class="card">
          <h2>Active Moving Objects &amp; Predictions</h2>
          <div class="list" id="tracks-list">
            <div class="row-sub">No confirmed multi-sensor movement yet.</div>
          </div>
        </div>
        <div class="card">
          <h2 id="sensors-heading">Local Sensors in Radius</h2>
          <div class="list sensors-scroll" id="sensors-list">
            <div class="row-sub">Waiting for sensor heartbeats or motion...</div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <script>
    const canvas = document.getElementById("radar");
    const ctx = canvas.getContext("2d");
    let latestState = null;
    let inFlight = false;
    let mousePos = null;

    canvas.addEventListener("mousemove", (evt) => {
      const rect = canvas.getBoundingClientRect();
      mousePos = { x: evt.clientX - rect.left, y: evt.clientY - rect.top };
    });
    canvas.addEventListener("mouseleave", () => {
      mousePos = null;
      canvas.style.cursor = "default";
    });

    function fmtNum(v, digits = 1) {
      return typeof v === "number" && Number.isFinite(v) ? v.toFixed(digits) : "-";
    }

    function mergedTracks(state) {
      const tracks = Array.isArray(state.active_projections) ? [...state.active_projections] : [];
      const wProj = state.warning && state.warning.active ? state.warning.projection : null;
      if (wProj && wProj.source_events && wProj.source_events.length > 0) {
        const wLastId = wProj.source_events[wProj.source_events.length - 1].event_id;
        const alreadyPresent = tracks.some(t =>
          t.source_events && t.source_events.length > 0 &&
          t.source_events[t.source_events.length - 1].event_id === wLastId
        );
        if (!alreadyPresent) tracks.unshift(wProj);
      }
      return tracks;
    }

    function updateDom(state) {
      const s = state.sign;
      document.getElementById("sign-title").textContent = `Warning Sign: ${s.sign_id}`;
      document.getElementById("sign-meta").textContent =
        `GPS (${s.location.latitude.toFixed(5)}, ${s.location.longitude.toFixed(5)})` +
        ` · Observed ${s.warning_radius_meters}m` +
        ` · Target ${s.target_radius_meters}m` +
        ` · Horizon ${s.prediction_horizon_sec}s` +
        ` · Min hits ${s.min_hits}`;

      const banner = document.getElementById("warning-banner");
      const wText = document.getElementById("warning-text");
      const wDetail = document.getElementById("warning-detail");
      if (state.warning && state.warning.active) {
        banner.classList.add("alert");
        wText.textContent = state.warning.message || "ALERT MOVEMENT CLOSE TO SIGN DETECTED";
        const wp = state.warning.projection;
        wDetail.textContent = wp
          ? `Closest ${fmtNum(wp.distance_to_target_m)}m in ${fmtNum(wp.eta_sec)}s · ${fmtNum(wp.speed_mps)} m/s @ ${fmtNum(wp.bearing_deg, 0)}°`
          : "";
      } else {
        banner.classList.remove("alert");
        wText.textContent = "STATUS: CLEAR — Monitoring local sensors";
        const unconfirmed = (state.recent_events || []).length;
        wDetail.textContent = unconfirmed > 0 ? `${unconfirmed} recent hit(s) in window` : "";
      }

      const tracks = mergedTracks(state);
      const tracksEl = document.getElementById("tracks-list");
      if (tracks.length === 0) {
        tracksEl.innerHTML = `<div class="row-sub">No confirmed multi-sensor movement (${(state.recent_events || []).length} unconfirmed hit(s)).</div>`;
      } else {
        tracksEl.innerHTML = tracks.map((tr, idx) => {
          const badge = tr.will_reach_target
            ? `<span class="badge alert">ALERT</span>`
            : `<span class="badge pass">PASSING</span>`;
          const pathIds = (tr.source_events || []).map(e => e.sensor_id).join(" → ");
          return `
            <div class="row">
              <div class="row-head">
                <span>Track #${idx + 1} (${(tr.source_events || []).length} hits)</span>
                ${badge}
              </div>
              <div class="row-sub">Path: ${pathIds}</div>
              <div class="row-sub">
                Speed ${fmtNum(tr.speed_mps)} m/s · Heading ${fmtNum(tr.bearing_deg, 0)}° ·
                Closest ${fmtNum(tr.distance_to_target_m)}m in ${fmtNum(tr.eta_sec)}s
              </div>
            </div>`;
        }).join("");
      }

      const sensors = [...(state.sensors || [])].sort(
        (a, b) => (b.last_motion_ts || 0) - (a.last_motion_ts || 0) || a.distance_m - b.distance_m
      );
      const onlineCount = sensors.filter(sen => sen.is_online).length;
      document.getElementById("sensors-heading").textContent =
        `Local Sensors in Radius (${onlineCount} online / ${sensors.length} total)`;
      const sensorsEl = document.getElementById("sensors-list");
      if (sensors.length === 0) {
        sensorsEl.innerHTML = `<div class="row-sub">No sensors discovered within ${s.warning_radius_meters}m yet.</div>`;
      } else {
        sensorsEl.innerHTML = sensors.map(sen => {
          const badge = sen.is_online
            ? `<span class="badge ok">ONLINE</span>`
            : `<span class="badge off">OFFLINE</span>`;
          const bat = sen.battery_pct !== null && sen.battery_pct !== undefined ? ` · Bat ${fmtNum(sen.battery_pct, 0)}%` : "";
          const ago = sen.last_motion_ts ? ` · Last motion ${fmtNum(Math.max(0, state.timestamp - sen.last_motion_ts), 1)}s ago` : "";
          return `
            <div class="row">
              <div class="row-head">
                <span>${sen.sensor_id}</span>
                ${badge}
              </div>
              <div class="row-sub">Dist ${fmtNum(sen.distance_m)}m${bat}${ago}</div>
            </div>`;
        }).join("");
      }
    }

    function drawArrow(x1, y1, x2, y2, color) {
      const angle = Math.atan2(y2 - y1, x2 - x1);
      const len = 10;
      ctx.save();
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.moveTo(x2, y2);
      ctx.lineTo(x2 - len * Math.cos(angle - Math.PI / 6), y2 - len * Math.sin(angle - Math.PI / 6));
      ctx.lineTo(x2 - len * Math.cos(angle + Math.PI / 6), y2 - len * Math.sin(angle + Math.PI / 6));
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }

    function renderCanvas() {
      const rect = canvas.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      const w = Math.max(100, Math.floor(rect.width * dpr));
      const h = Math.max(100, Math.floor(rect.height * dpr));
      if (canvas.width !== w || canvas.height !== h) {
        canvas.width = w;
        canvas.height = h;
      }

      ctx.save();
      ctx.scale(dpr, dpr);
      const cw = rect.width;
      const ch = rect.height;
      ctx.clearRect(0, 0, cw, ch);

      if (!latestState) {
        ctx.fillStyle = "#94a3b8";
        ctx.font = "14px sans-serif";
        ctx.textAlign = "center";
        ctx.fillText("Waiting for /api/state...", cw / 2, ch / 2);
        ctx.restore();
        return;
      }

      const s = latestState.sign;
      const radiusM = Math.max(10, s.warning_radius_meters || 200);
      const cx = cw / 2;
      const cy = ch / 2;
      const scale = (Math.min(cw, ch) * 0.43) / radiusM;
      const toPx = (xm, ym) => [cx + xm * scale, cy - ym * scale];
      const nowSec = Date.now() / 1000;

      // Crosshairs
      ctx.strokeStyle = "rgba(148, 163, 184, 0.12)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cx, 12);
      ctx.lineTo(cx, ch - 12);
      ctx.moveTo(12, cy);
      ctx.lineTo(cw - 12, cy);
      ctx.stroke();

      // Concentric range rings
      ctx.font = "11px monospace";
      ctx.fillStyle = "rgba(148, 163, 184, 0.7)";
      ctx.textAlign = "left";
      for (const frac of [0.25, 0.5, 0.75, 1.0]) {
        const rm = radiusM * frac;
        const rp = rm * scale;
        ctx.strokeStyle = frac === 1.0 ? "rgba(56, 189, 248, 0.45)" : "rgba(148, 163, 184, 0.16)";
        ctx.lineWidth = frac === 1.0 ? 1.5 : 1;
        ctx.beginPath();
        ctx.arc(cx, cy, rp, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillText(`${Math.round(rm)}m`, cx + 4, cy - rp + 12);
      }

      // Compass labels
      ctx.fillStyle = "#94a3b8";
      ctx.font = "bold 12px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("N", cx, 16);
      ctx.fillText("S", cx, ch - 6);
      ctx.fillText("W", 12, cy + 4);
      ctx.fillText("E", cw - 12, cy + 4);

      // Target proximity zone
      const [tx, ty] = toPx(s.target_x_m || 0, s.target_y_m || 0);
      const targetRp = Math.max(4, (s.target_radius_meters || 30) * scale);
      const isAlert = Boolean(latestState.warning && latestState.warning.active);
      const pulse = 0.5 + 0.5 * Math.sin(nowSec * 6);
      ctx.save();
      ctx.fillStyle = isAlert ? `rgba(239, 68, 68, ${0.16 + 0.18 * pulse})` : "rgba(245, 158, 11, 0.08)";
      ctx.strokeStyle = isAlert ? "rgba(239, 68, 68, 0.9)" : "rgba(245, 158, 11, 0.55)";
      ctx.lineWidth = isAlert ? 2.2 : 1.2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.arc(tx, ty, targetRp, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      // Tracked sensors (labels shown only on hover)
      const sensorsList = latestState.sensors || [];
      const sensorDotR = sensorsList.length > 35 ? 3.2 : 5;
      let hoveredSensor = null;
      let hoveredDistPx = 14;
      for (const sen of sensorsList) {
        const [sx, sy] = toPx(sen.x_m, sen.y_m);
        if (sen.last_motion_ts && (latestState.timestamp - sen.last_motion_ts) < 4.0) {
          const age = Math.max(0, latestState.timestamp - sen.last_motion_ts);
          const rippleR = 8 + age * 8;
          ctx.strokeStyle = `rgba(245, 158, 11, ${Math.max(0, 1 - age / 4.0)})`;
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.arc(sx, sy, rippleR, 0, Math.PI * 2);
          ctx.stroke();
        }
        ctx.fillStyle = sen.is_online ? "#22c55e" : "#64748b";
        ctx.beginPath();
        ctx.arc(sx, sy, sensorDotR, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = "#0b1120";
        ctx.lineWidth = 1.2;
        ctx.stroke();

        if (mousePos) {
          const distPx = Math.hypot(mousePos.x - sx, mousePos.y - sy);
          if (distPx <= hoveredDistPx) {
            hoveredDistPx = distPx;
            hoveredSensor = { sen, sx, sy };
          }
        }
      }
      canvas.style.cursor = hoveredSensor ? "pointer" : "default";

      // Identify event IDs belonging to confirmed tracks
      const tracks = mergedTracks(latestState);
      const trackEventIds = new Set();
      for (const tr of tracks) {
        for (const ev of (tr.source_events || [])) {
          trackEventIds.add(ev.event_id);
        }
      }

      // Unconfirmed / isolated hits (potential false positives)
      for (const ev of (latestState.recent_events || [])) {
        if (trackEventIds.has(ev.event_id)) continue;
        const [ex, ey] = toPx(ev.x_m, ev.y_m);
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(ex, ey, 8, 0, Math.PI * 2);
        ctx.stroke();
      }

      // Confirmed object movement paths + predicted positions
      for (const tr of tracks) {
        const color = tr.will_reach_target ? "#ef4444" : "#38bdf8";
        const events = tr.source_events || [];
        if (events.length === 0) continue;

        // Solid observed object path
        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = 3;
        ctx.beginPath();
        events.forEach((ev, i) => {
          const [px, py] = toPx(ev.x_m, ev.y_m);
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.stroke();

        // Hit nodes along observed path
        events.forEach((ev, i) => {
          const [px, py] = toPx(ev.x_m, ev.y_m);
          const isHead = i === events.length - 1;
          ctx.fillStyle = isHead ? "#ffffff" : color;
          ctx.beginPath();
          ctx.arc(px, py, isHead ? 6.5 : 4.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = color;
          ctx.lineWidth = 2;
          ctx.stroke();

          ctx.fillStyle = "#f8fafc";
          ctx.font = "bold 10px monospace";
          ctx.textAlign = "center";
          ctx.fillText(String(i + 1), px, py - 9);
        });

        const headEv = events[events.length - 1];
        const [hx, hy] = toPx(headEv.x_m, headEv.y_m);

        // Dashed projected movement vector to horizon
        if (tr.horizon_point) {
          const [hzx, hzy] = toPx(tr.horizon_point.x_m, tr.horizon_point.y_m);
          ctx.setLineDash([7, 5]);
          ctx.strokeStyle = color;
          ctx.lineWidth = 2.2;
          ctx.beginPath();
          ctx.moveTo(hx, hy);
          ctx.lineTo(hzx, hzy);
          ctx.stroke();
          ctx.setLineDash([]);
          if (Math.hypot(hzx - hx, hzy - hy) > 12) {
            drawArrow(hx, hy, hzx, hzy, color);
          }
        }

        // Predicted Closest Point of Approach (CPA) location marker
        if (tr.projected_point && tr.eta_sec > 0) {
          const [cpx, cpy] = toPx(tr.projected_point.x_m, tr.projected_point.y_m);
          ctx.strokeStyle = color;
          ctx.lineWidth = 2;
          ctx.beginPath();
          ctx.arc(cpx, cpy, 7, 0, Math.PI * 2);
          ctx.moveTo(cpx - 10, cpy);
          ctx.lineTo(cpx + 10, cpy);
          ctx.moveTo(cpx, cpy - 10);
          ctx.lineTo(cpx, cpy + 10);
          ctx.stroke();

          ctx.fillStyle = color;
          ctx.font = "bold 11px sans-serif";
          ctx.textAlign = "left";
          ctx.fillText(
            `Pred ${fmtNum(tr.distance_to_target_m)}m (${fmtNum(tr.eta_sec)}s)`,
            cpx + 10,
            cpy - 8
          );
        }
        ctx.restore();
      }

      // Warning sign marker at center (0, 0)
      ctx.save();
      ctx.fillStyle = "#facc15";
      ctx.strokeStyle = "#0b1120";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(cx, cy - 10);
      ctx.lineTo(cx + 9, cy + 7);
      ctx.lineTo(cx - 9, cy + 7);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      // Hover tooltip for sensor label
      if (hoveredSensor) {
        const { sen, sx, sy } = hoveredSensor;
        ctx.save();
        ctx.strokeStyle = "#f8fafc";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(sx, sy, sensorDotR + 3.5, 0, Math.PI * 2);
        ctx.stroke();

        const bat =
          sen.battery_pct !== null && sen.battery_pct !== undefined
            ? ` · ${fmtNum(sen.battery_pct, 0)}%`
            : "";
        const label = `${sen.sensor_id} · ${fmtNum(sen.distance_m)}m${bat}`;
        ctx.font = "600 12px sans-serif";
        const padX = 8;
        const boxW = ctx.measureText(label).width + padX * 2;
        const boxH = 24;
        const boxX = Math.min(Math.max(8, sx + 10), cw - boxW - 8);
        const boxY = Math.min(Math.max(8, sy - boxH - 8), ch - boxH - 8);

        ctx.fillStyle = "rgba(15, 23, 42, 0.94)";
        ctx.strokeStyle = "rgba(148, 163, 184, 0.5)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(boxX, boxY, boxW, boxH, 6);
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = "#f8fafc";
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(label, boxX + padX, boxY + boxH / 2);
        ctx.restore();
      }

      ctx.restore();
    }

    async function pollState() {
      if (inFlight) return;
      inFlight = true;
      const pill = document.getElementById("conn-pill");
      try {
        const res = await fetch("/api/state", { cache: "no-store" });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        latestState = await res.json();
        updateDom(latestState);
        pill.textContent = "LIVE";
        pill.classList.remove("offline");
      } catch (_err) {
        pill.textContent = "OFFLINE";
        pill.classList.add("offline");
      } finally {
        inFlight = false;
      }
    }

    function animate() {
      renderCanvas();
      requestAnimationFrame(animate);
    }

    pollState();
    setInterval(pollState, 400);
    requestAnimationFrame(animate);
  </script>
</body>
</html>
"""
