/**
 * @file WebDebugService.cpp
 * @brief Web Debug — WiFi AP + HTML5 Joystick + WebSocket.
 *
 * Tối ưu v2:
 * - WebSocket ping/pong heartbeat (chống disconnect)
 * - Gửi lệnh dựa trên thay đổi (delta-based, không spam)
 * - Joystick nhạy hơn, nút lớn hơn cho mobile
 * - Auto-reconnect với backoff
 */

#include "WebDebugService.h"
#include <WiFi.h>
#include <ArduinoJson.h>

// ═══════════════════════════════════════════════════════════════
//  HTML5 JOYSTICK — PROGMEM
// ═══════════════════════════════════════════════════════════════

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>RETOCAR Debug</title>
<style>
*{margin:0;padding:0;box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{font-family:'Segoe UI',sans-serif;background:#1a1a2e;color:#e0e0e0;overflow-y:auto;-webkit-overflow-scrolling:touch;min-height:100vh;padding-bottom:30px}
.header{background:linear-gradient(135deg,#16213e,#0f3460);padding:12px 16px;display:flex;justify-content:space-between;align-items:center;position:sticky;top:0;z-index:100}
.header h1{font-size:16px;color:#00d2ff}
.status{font-size:12px;padding:4px 10px;border-radius:12px;background:#e94560;color:#fff;transition:background 0.3s}
.status.ok{background:#00b894}
.status.retry{background:#fdcb6e}
.main{display:grid;grid-template-columns:1fr 1fr;gap:12px;padding:12px;max-width:900px;margin:0 auto}
.panel{background:rgba(255,255,255,0.05);border-radius:12px;padding:14px;border:1px solid rgba(255,255,255,0.08)}
.panel h3{font-size:13px;color:#00d2ff;margin-bottom:8px;text-transform:uppercase;letter-spacing:1px}
.joystick-area{position:relative;width:100%;aspect-ratio:1;background:radial-gradient(circle,rgba(0,210,255,0.08),transparent 70%);border-radius:50%;border:2px solid rgba(0,210,255,0.2);touch-action:none;max-width:280px;margin:0 auto;-webkit-user-select:none;user-select:none}
.joystick-crosshair{position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);width:80%;height:80%;pointer-events:none}
.joystick-crosshair::before,.joystick-crosshair::after{content:'';position:absolute;background:rgba(0,210,255,0.1)}
.joystick-crosshair::before{width:1px;height:100%;left:50%;top:0}
.joystick-crosshair::after{width:100%;height:1px;top:50%;left:0}
.joystick-knob{position:absolute;width:70px;height:70px;background:radial-gradient(circle,#00d2ff,#0f3460);border-radius:50%;transform:translate(-50%,-50%);left:50%;top:50%;box-shadow:0 0 20px rgba(0,210,255,0.4);transition:box-shadow 0.15s;z-index:2}
.joystick-knob.active{box-shadow:0 0 35px rgba(0,210,255,0.9);width:76px;height:76px}
.joy-label{text-align:center;margin-top:6px;font-size:12px;color:#888;font-family:'Consolas',monospace}
.telem{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.telem-item{background:rgba(0,210,255,0.06);padding:8px;border-radius:8px;text-align:center}
.telem-item .label{font-size:10px;color:#888;text-transform:uppercase}
.telem-item .value{font-size:18px;font-weight:700;color:#00d2ff;font-family:'Consolas',monospace}
.controls{display:flex;gap:8px;flex-wrap:wrap;justify-content:center;margin-top:8px}
.btn{padding:8px 16px;border:none;border-radius:8px;font-size:12px;font-weight:600;cursor:pointer;transition:all 0.15s;-webkit-user-select:none;user-select:none}
.btn-stop{background:#e94560;color:#fff;font-size:16px;padding:12px 24px}
.btn-stop:active{background:#ff2e4d;transform:scale(0.95)}
.btn-mode{background:rgba(0,210,255,0.15);color:#00d2ff;border:1px solid rgba(0,210,255,0.3)}
.btn-mode.active{background:#00d2ff;color:#1a1a2e}
.omega-slider{width:100%;margin:8px 0;accent-color:#00d2ff}
@media(max-width:600px){
  .main{grid-template-columns:1fr}
  .joystick-area{max-width:220px}
  .joystick-knob{width:60px;height:60px}
  .joystick-knob.active{width:64px;height:64px}
}
.autopose-panel { display: none; background: rgba(0,210,255,0.1); padding: 12px; border-radius: 8px; margin-top: 10px; text-align: center; }
.autopose-panel input { width: 60px; padding: 6px; margin: 0 5px; border-radius: 4px; border: 1px solid #00d2ff; background: #1a1a2e; color: #fff; text-align: center; font-weight: bold; }
</style>
</head>
<body>
<div class="header">
  <h1>🤖 RETOCAR Junior</h1>
  <div class="status" id="wsStatus">Connecting...</div>
</div>
<div class="main">
  <div class="panel">
    <h3>🕹️ Joystick (Vx / Vy)</h3>
    <div class="joystick-area" id="joystickArea">
      <div class="joystick-crosshair"></div>
      <div class="joystick-knob" id="joystickKnob"></div>
    </div>
    <div class="joy-label" id="joyLabel">Vx: 0.000 | Vy: 0.000</div>
    <div style="margin-top:8px;text-align:center">
      <label style="font-size:11px;color:#888">Omega (ω): <span id="omegaVal">0.0</span> rad/s</label>
      <input type="range" class="omega-slider" id="omegaSlider" min="-2" max="2" step="0.1" value="0">
    </div>
    <div class="controls">
      <button class="btn btn-stop" id="btnStop">⛔ STOP</button>
      <button class="btn btn-mode active" id="btnManual" data-mode="0">Manual</button>
      <button class="btn btn-mode" id="btnAutoLine" data-mode="2">AutoLine</button>
      <button class="btn btn-mode" id="btnAutoPose" data-mode="1">AutoPose</button>
    </div>
    <div class="autopose-panel" id="autoPosePanel">
      <label style="font-size:12px;color:#888;font-weight:bold;">Target X(m): <input type="number" id="inpTargetX" step="0.1" value="0.5"></label>
      <label style="font-size:12px;color:#888;font-weight:bold;margin-left:5px;">Target Y(m): <input type="number" id="inpTargetY" step="0.1" value="0.0"></label>
      <button class="btn" style="background:#00d2ff;color:#1a1a2e;margin-top:10px;width:100%;font-size:14px;" id="btnGoTarget">🚀 Lệnh di chuyển (GO!)</button>
    </div>
  </div>
  <div class="panel">
    <h3>📊 Telemetry</h3>
    <div class="telem">
      <div class="telem-item"><div class="label">X (m)</div><div class="value" id="tPosX">0.000</div></div>
      <div class="telem-item"><div class="label">Y (m)</div><div class="value" id="tPosY">0.000</div></div>
      <div class="telem-item"><div class="label">Yaw (°)</div><div class="value" id="tYaw">0.0</div></div>
      <div class="telem-item"><div class="label">Battery (V)</div><div class="value" id="tBat">0.00</div></div>
      <div class="telem-item"><div class="label">Distance (cm)</div><div class="value" id="tDist">0.0</div></div>
      <div class="telem-item"><div class="label">Line</div><div class="value" id="tLine">00000</div></div>
      <div class="telem-item"><div class="label">Mode</div><div class="value" id="tMode">Manual</div></div>
      <div class="telem-item"><div class="label">Speed (m/s)</div><div class="value" id="tSpeed">0.00</div></div>
      <div class="telem-item" style="color:#00d2ff"><div class="label">Nav State</div><div class="value" id="tNavState">IDLE</div></div>
      <div class="telem-item" style="color:#00d2ff"><div class="label">Nav Dist (m)</div><div class="value" id="tNavDist">0.000</div></div>
      <div class="telem-item" style="color:#00d2ff"><div class="label">Nav H-Err (°)</div><div class="value" id="tNavHErr">0.0</div></div>
    </div>
  </div>
</div>

<script>
const WS_URL = 'ws://' + location.hostname + '/ws';
const MAX_SPEED = 0.45;
const SEND_INTERVAL = 100;
const RECONNECT_BASE = 500;

let ws = null;
let sendTimer = null;
let joyVx = 0, joyVy = 0, omega = 0, mode = 0;
let prevVx = -1, prevVy = -1, prevOm = -1;
let reconnectDelay = RECONNECT_BASE;
let dragging = false;
let navActive = false;   // Cờ: chỉ true khi user bấm GO!
let goTargetX = 0, goTargetY = 0;  // Tọa độ snapshot lúc bấm GO!

const statusEl = document.getElementById('wsStatus');

function connect() {
  if (ws && (ws.readyState === 0 || ws.readyState === 1)) return;
  
  statusEl.textContent = 'Connecting...';
  statusEl.className = 'status retry';
  
  ws = new WebSocket(WS_URL);
  
  ws.onopen = () => {
    statusEl.textContent = 'Connected ✓';
    statusEl.className = 'status ok';
    reconnectDelay = RECONNECT_BASE;
    clearInterval(sendTimer);
    sendTimer = setInterval(sendCmd, SEND_INTERVAL);
  };
  
  ws.onclose = () => {
    statusEl.textContent = 'Disconnected';
    statusEl.className = 'status';
    clearInterval(sendTimer);
    sendTimer = null;
    setTimeout(connect, reconnectDelay);
    reconnectDelay = Math.min(reconnectDelay * 2, 5000);
  };
  
  ws.onerror = () => { ws.close(); };
  
  ws.onmessage = (e) => {
    try {
      const d = JSON.parse(e.data);
      document.getElementById('tPosX').textContent = (d.posX ?? 0).toFixed(3);
      document.getElementById('tPosY').textContent = (d.posY ?? 0).toFixed(3);
      document.getElementById('tYaw').textContent = (d.yaw ?? 0).toFixed(1);
      document.getElementById('tBat').textContent = ((d.bat ?? 0) / 1000).toFixed(2);
      document.getElementById('tDist').textContent = (d.dist ?? 0).toFixed(1);
      document.getElementById('tLine').textContent = (d.line ?? 0).toString(2).padStart(5, '0');
      const modes = ['Manual','AutoPose','AutoLine','EMERGENCY'];
      document.getElementById('tMode').textContent = modes[d.mode] ?? 'Unknown';
      
      const navStates = ['IDLE', 'ROTATE', 'DRIVE', 'ARRIVED'];
      document.getElementById('tNavState').textContent = navStates[d.navSt] ?? '???';
      document.getElementById('tNavDist').textContent = (d.navDst ?? 0).toFixed(3);
      document.getElementById('tNavHErr').textContent = (d.navHErr ?? 0).toFixed(1);

      // Tự động hạ cờ navActive khi xe tới đích (ARRIVED)
      if (d.navSt === 3 && navActive) {
        navActive = false;
        // KHÔNG chuyển mode = 0 ở đây. Giữ mode = 1 để giữ nguyên gốc tọa độ Odometry.
      }

      if (d.speed) {
        const avg = d.speed.reduce((a,b) => a + Math.abs(b), 0) / 4;
        document.getElementById('tSpeed').textContent = avg.toFixed(3);
      }
    } catch(ex) {}
  };
}

function sendCmd(forceSend = false) {
  if (!ws || ws.readyState !== 1) return;
  const vxR = Math.round(joyVx * 1000) / 1000;
  const vyR = Math.round(joyVy * 1000) / 1000;
  const omR = Math.round(omega * 10) / 10;

  const changed = (vxR !== prevVx || vyR !== prevVy || omR !== prevOm);
  const isMoving = (vxR !== 0 || vyR !== 0 || omR !== 0);
  
  // Chỉ gửi mode=1 khi navActive=true (user đã bấm GO!)
  // Dùng tọa độ snapshot (goTargetX/Y) thay vì đọc ô input trực tiếp
  if (changed || isMoving || forceSend || navActive) {
    ws.send(JSON.stringify({
      vx: vxR, vy: vyR, omega: omR, 
      mode: mode,
      targetX: goTargetX, targetY: goTargetY, navMode: 1
    }));
    prevVx = vxR; prevVy = vyR; prevOm = omR;
  }
}

function sendStopNow() {
  joyVx = 0; joyVy = 0;
  if (ws && ws.readyState === 1) {
    ws.send(JSON.stringify({vx: 0, vy: 0, omega: omega, mode: mode}));
    prevVx = 0; prevVy = 0;
  }
}

const area = document.getElementById('joystickArea');
const knob = document.getElementById('joystickKnob');
const joyLabel = document.getElementById('joyLabel');

function handleJoy(clientX, clientY) {
  const rect = area.getBoundingClientRect();
  const cx = rect.left + rect.width / 2;
  const cy = rect.top + rect.height / 2;
  const r = rect.width / 2 - 35;
  let dx = clientX - cx;
  let dy = clientY - cy;
  const dist = Math.sqrt(dx*dx + dy*dy);
  if (dist > r) { dx *= r/dist; dy *= r/dist; }
  knob.style.left = (50 + dx / (rect.width/2) * 50) + '%';
  knob.style.top  = (50 + dy / (rect.height/2) * 50) + '%';
  joyVx = -(dy / r) * MAX_SPEED;
  joyVy = -(dx / r) * MAX_SPEED;
  joyLabel.textContent = 'Vx: ' + joyVx.toFixed(3) + ' | Vy: ' + joyVy.toFixed(3);
}

function resetJoy() {
  knob.style.left = '50%'; knob.style.top = '50%';
  knob.classList.remove('active');
  joyVx = 0; joyVy = 0;
  joyLabel.textContent = 'Vx: 0.000 | Vy: 0.000';
  sendStopNow();
}

area.addEventListener('pointerdown', (e) => {
  e.preventDefault(); dragging = true;
  knob.classList.add('active');
  area.setPointerCapture(e.pointerId);
  handleJoy(e.clientX, e.clientY);
});
area.addEventListener('pointermove', (e) => {
  if (dragging) { e.preventDefault(); handleJoy(e.clientX, e.clientY); }
});
area.addEventListener('pointerup', (e) => { e.preventDefault(); dragging = false; resetJoy(); });
area.addEventListener('pointercancel', (e) => { e.preventDefault(); dragging = false; resetJoy(); });

const omSlider = document.getElementById('omegaSlider');
omSlider.addEventListener('input', (e) => {
  omega = parseFloat(e.target.value);
  document.getElementById('omegaVal').textContent = omega.toFixed(1);
});
omSlider.addEventListener('pointerup', () => {
  omSlider.value = 0; omega = 0;
  document.getElementById('omegaVal').textContent = '0.0';
});

document.getElementById('btnStop').addEventListener('click', () => {
  mode = 3; joyVx = 0; joyVy = 0; omega = 0;
  navActive = false;  // Hủy navigation
  omSlider.value = 0;
  document.getElementById('omegaVal').textContent = '0.0';
  joyLabel.textContent = 'Vx: 0.000 | Vy: 0.000';
  for (let i = 0; i < 3; i++) sendCmd(true);
});

document.querySelectorAll('.btn-mode').forEach(btn => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.btn-mode').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    const selectedMode = parseInt(btn.dataset.mode);
    
    const panel = document.getElementById('autoPosePanel');
    if (panel) {
      panel.style.display = (selectedMode === 1) ? 'block' : 'none';
    }
    
    if (selectedMode === 1) {
      // Khi chọn tab AutoPose: KHÔNG đổi mode xe sang 1 ngay!
      // Giữ mode = 0 (Manual dừng) để xe không tự động chạy khi chưa ấn GO
      mode = 0;
      navActive = false;
      sendStopNow();
    } else {
      mode = selectedMode;
      navActive = false;
      sendStopNow();
    }
  });
});

const btnGo = document.getElementById('btnGoTarget');
if (btnGo) {
  btnGo.addEventListener('click', () => {
    // Snapshot tọa độ từ ô input lúc bấm GO!
    goTargetX = parseFloat(document.getElementById('inpTargetX').value || 0);
    goTargetY = parseFloat(document.getElementById('inpTargetY').value || 0);
    mode = 1;          // Kích hoạt chế độ AutoPose
    navActive = true;  // Bật cờ → timer 100ms sẽ gửi mode=1
    // Gửi 3 lần liên tục đảm bảo ESP32 nhận được tọa độ mới
    for (let i = 0; i < 3; i++) sendCmd(true);
  });
}

connect();
</script>
</body>
</html>
)rawliteral";

// ═══════════════════════════════════════════════════════════════
//  begin() — Khởi tạo WiFi AP + Server
// ═══════════════════════════════════════════════════════════════

void WebDebugService::begin() {
    // Reset cấu hình cũ lưu trong NVS (tránh lỗi cache pass cũ)
    WiFi.disconnect(true, true);
    delay(100);

    // WiFi Access Point
    WiFi.mode(WIFI_AP);
    WiFi.softAP("RETOCAR_Junior", "1234567890");

    Serial.print("[WEB] AP IP: ");
    Serial.println(WiFi.softAPIP());

    // AsyncWebServer + WebSocket
    m_server = new AsyncWebServer(80);
    m_ws     = new AsyncWebSocket("/ws");

    // Bật WebSocket
    m_ws->enable(true);

    // WebSocket callback
    m_ws->onEvent([this](AsyncWebSocket *server, AsyncWebSocketClient *client,
                         AwsEventType type, void *arg, uint8_t *data, size_t len) {
        this->onWsEvent(server, client, type, arg, data, len);
    });

    m_server->addHandler(m_ws);

    // Trang chính
    m_server->on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send(200, "text/html", INDEX_HTML);
    });

    m_server->begin();
    Serial.println("[WEB] Server started on port 80.");
}

// ═══════════════════════════════════════════════════════════════
//  update() — Gọi mỗi 30ms từ Task_Radio
// ═══════════════════════════════════════════════════════════════

bool WebDebugService::update(const RobotState_t &state, RobotCommand_t &cmdOut) {
    // Cleanup disconnected clients (giải phóng bộ nhớ)
    m_ws->cleanupClients();

    // Gửi Telemetry mỗi 200ms (giảm tải so với 100ms trước)
    unsigned long now = millis();
    if (now - m_lastTelemetrySend >= 200) {
        m_lastTelemetrySend = now;
        sendTelemetry(state);
    }

    // Trả lệnh mới (nếu có)
    if (m_newCmd) {
        cmdOut = m_lastCmd;
        m_newCmd = false;
        return true;
    }
    return false;
}

// ═══════════════════════════════════════════════════════════════
//  hasClient()
// ═══════════════════════════════════════════════════════════════

bool WebDebugService::hasClient() const {
    return m_ws && m_ws->count() > 0;
}

// ═══════════════════════════════════════════════════════════════
//  WebSocket Event Handler
// ═══════════════════════════════════════════════════════════════

void WebDebugService::onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
                                 AwsEventType type, void *arg, uint8_t *data, size_t len) {
    switch (type) {
    case WS_EVT_CONNECT:
        Serial.printf("[WEB] Client #%u connected from %s\n", client->id(),
                      client->remoteIP().toString().c_str());
        break;

    case WS_EVT_DISCONNECT:
        Serial.printf("[WEB] Client #%u disconnected\n", client->id());
        break;

    case WS_EVT_DATA: {
        AwsFrameInfo *info = (AwsFrameInfo*)arg;
        if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            parseCommand(data, len);
        }
        break;
    }

    case WS_EVT_PONG:
        // Client responded to ping — connection alive
        break;

    default:
        break;
    }
}

// ═══════════════════════════════════════════════════════════════
//  parseCommand() — JSON → RobotCommand_t
// ═══════════════════════════════════════════════════════════════

bool WebDebugService::parseCommand(uint8_t *data, size_t len) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, data, len);
    if (err) return false;

    m_lastCmd.vx       = doc["vx"]      | 0.0f;
    m_lastCmd.vy       = doc["vy"]      | 0.0f;
    m_lastCmd.omega    = doc["omega"]   | 0.0f;
    m_lastCmd.mode     = (RobotMode_t)(doc["mode"].as<int>());
    m_lastCmd.targetX_m = doc["targetX"] | 0.0f;
    m_lastCmd.targetY_m = doc["targetY"] | 0.0f;
    m_lastCmd.navMode   = (NavMode_t)(doc["navMode"] | 1);

    m_newCmd = true;
    m_lastCmdTime = millis();
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  sendTelemetry() — Serialize RobotState → JSON → WebSocket
// ═══════════════════════════════════════════════════════════════

void WebDebugService::sendTelemetry(const RobotState_t &state) {
    if (m_ws->count() == 0) return;

    JsonDocument doc;
    doc["posX"]  = state.posX_m;
    doc["posY"]  = state.posY_m;
    doc["yaw"]   = state.yaw_deg;
    doc["bat"]   = state.battery_mv;
    doc["line"]  = state.lineData;
    doc["dist"]  = state.distance_cm;
    doc["mode"]  = 0; // Sẽ được cập nhật ở WebJS hoặc chưa cần thiết từ state

    // ─── Telemetry Sprint 5 (Navigator) ───
    doc["navSt"]   = state.debugNavState;
    doc["navDst"]  = state.debugNavDist_m;
    doc["navHErr"] = state.debugNavHeadingErr_deg;
    doc["navVx"]   = state.debugNavVx_mps;

    JsonArray spd = doc["speed"].to<JsonArray>();
    for (int i = 0; i < 4; i++) {
        spd.add(state.actualSpeed_mps[i]);
    }

    char buf[256];
    size_t jsonLen = serializeJson(doc, buf, sizeof(buf));
    m_ws->textAll(buf, jsonLen);
}

// ═══════════════════════════════════════════════════════════════
//  getIndexHtml()
// ═══════════════════════════════════════════════════════════════

const char* WebDebugService::getIndexHtml() {
    return INDEX_HTML;
}
