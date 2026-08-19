/*
 * ╔══════════════════════════════════════════════════════════╗
 * ║        ESP32-CAM ANIMAL DETECTION SYSTEM v1.0           ║
 * ║   Camera Stream + Ultrasonic + Buzzer + Web Dashboard   ║
 * ╚══════════════════════════════════════════════════════════╝
 *
 * HARDWARE CONNECTIONS:
 * ─────────────────────────────────────────────
 *  ESP32-CAM AI-Thinker pinout:
 *
 *  ULTRASONIC (HC-SR04):
 *    VCC  → 5V (or 3.3V with 1kΩ voltage divider on ECHO)
 *    GND  → GND
 *    TRIG → GPIO 14  (LD2 / IO14)
 *    ECHO → GPIO 15  (GPIO15) — use 1kΩ+2kΩ divider if 5V sensor
 *
 *  BUZZER (Active or Passive):
 *    +    → GPIO 13  (IO13)
 *    -    → GND
 *
 *  NOTE: GPIO 0 is used for flash/programming.
 *        GPIO 4 is the onboard flash LED.
 *        Do NOT use GPIO 1/3 (UART TX/RX) or cam data pins.
 *
 * LIBRARIES REQUIRED (install via Arduino Library Manager):
 *  - ESP32 Arduino Core (board manager: esp32 by Espressif)
 *  - Camera driver is built-in to ESP32 core
 *
 * BOARD SETTINGS:
 *  Board:         AI Thinker ESP32-CAM
 *  Partition:     Huge APP (3MB No OTA/1MB SPIFFS)
 *  Upload Speed:  115200
 *  Flash Freq:    80MHz
 */

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_timer.h"
#include "img_converters.h"
#include "fb_gfx.h"
#include "driver/ledc.h"
#include "sdkconfig.h"
#include "esp_http_server.h"

// ═══════════════════════════════════════
//         WiFi CREDENTIALS
// ═══════════════════════════════════════
const char* ssid     = "Animal";
const char* password = "12345678";

// ═══════════════════════════════════════
//         PIN DEFINITIONS
// ═══════════════════════════════════════
#define TRIG_PIN    14
#define ECHO_PIN    15
#define BUZZER_PIN  13
#define LED_PIN      4   // onboard flash LED (optional status indicator)

// ═══════════════════════════════════════
//         DETECTION SETTINGS
// ═══════════════════════════════════════
#define DETECTION_DISTANCE_CM   80    // trigger if object closer than this
#define BUZZ_DURATION_MS       300    // buzzer beep length
#define COOLDOWN_MS           3000    // min time between detections
#define ULTRASONIC_TIMEOUT_US 30000   // ~5m max range

// ═══════════════════════════════════════
//     AI-THINKER ESP32-CAM CAMERA PINS
// ═══════════════════════════════════════
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ═══════════════════════════════════════
//         GLOBAL STATE
// ═══════════════════════════════════════
struct DetectionEvent {
  unsigned long timestamp;
  float distance_cm;
};

#define MAX_EVENTS 20
DetectionEvent events[MAX_EVENTS];
int eventCount = 0;
int totalDetections = 0;

float lastDistance = 0.0f;
bool animalPresent = false;
unsigned long lastDetectionTime = 0;
unsigned long systemStartTime = 0;

httpd_handle_t stream_httpd = NULL;
httpd_handle_t camera_httpd = NULL;

// ═══════════════════════════════════════
//         ULTRASONIC MEASUREMENT
// ═══════════════════════════════════════
float measureDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);
  if (duration == 0) return -1.0f; // timeout / no echo

  float distance = (duration * 0.0343f) / 2.0f;
  return distance;
}

// ═══════════════════════════════════════
//         BUZZER ALERT
// ═══════════════════════════════════════
void triggerBuzzer() {
  // Three short beeps
  for (int i = 0; i < 3; i++) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(BUZZ_DURATION_MS / 3);
    digitalWrite(BUZZER_PIN, LOW);
    if (i < 2) delay(80);
  }
}

// ═══════════════════════════════════════
//         LOG DETECTION EVENT
// ═══════════════════════════════════════
void logDetection(float dist) {
  totalDetections++;
  // Shift events ring buffer
  if (eventCount >= MAX_EVENTS) {
    for (int i = 0; i < MAX_EVENTS - 1; i++) {
      events[i] = events[i + 1];
    }
    eventCount = MAX_EVENTS - 1;
  }
  events[eventCount].timestamp = millis();
  events[eventCount].distance_cm = dist;
  eventCount++;
}

// ═══════════════════════════════════════
//     MJPEG STREAM HANDLER
// ═══════════════════════════════════════
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

esp_err_t stream_handler(httpd_req_t* req) {
  camera_fb_t* fb = NULL;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t* _jpg_buf = NULL;
  char part_buf[64];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
      break;
    }

    if (fb->format != PIXFORMAT_JPEG) {
      bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
      esp_camera_fb_return(fb);
      fb = NULL;
      if (!jpeg_converted) {
        res = ESP_FAIL;
        break;
      }
    } else {
      _jpg_buf_len = fb->len;
      _jpg_buf = fb->buf;
    }

    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, 64, _STREAM_PART, _jpg_buf_len);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char*)_jpg_buf, _jpg_buf_len);
    }

    if (fb) {
      esp_camera_fb_return(fb);
      fb = NULL;
      _jpg_buf = NULL;
    } else if (_jpg_buf) {
      free(_jpg_buf);
      _jpg_buf = NULL;
    }

    if (res != ESP_OK) break;
  }
  return res;
}

// ═══════════════════════════════════════
//     STATS JSON API HANDLER
// ═══════════════════════════════════════
esp_err_t stats_handler(httpd_req_t* req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");

  unsigned long uptime = (millis() - systemStartTime) / 1000;

  // Build events array
  String eventsJson = "[";
  for (int i = 0; i < eventCount; i++) {
    if (i > 0) eventsJson += ",";
    unsigned long secsAgo = (millis() - events[i].timestamp) / 1000;
    eventsJson += "{\"ago\":" + String(secsAgo) +
                  ",\"dist\":" + String(events[i].distance_cm, 1) + "}";
  }
  eventsJson += "]";

  String json = "{";
  json += "\"distance\":" + String(lastDistance, 1) + ",";
  json += "\"animal_present\":" + String(animalPresent ? "true" : "false") + ",";
  json += "\"total_detections\":" + String(totalDetections) + ",";
  json += "\"uptime\":" + String(uptime) + ",";
  json += "\"threshold\":" + String(DETECTION_DISTANCE_CM) + ",";
  json += "\"events\":" + eventsJson;
  json += "}";

  httpd_resp_sendstr(req, json.c_str());
  return ESP_OK;
}

// ═══════════════════════════════════════
//     MAIN WEB DASHBOARD HANDLER
// ═══════════════════════════════════════
esp_err_t index_handler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  httpd_resp_set_hdr(req, "Content-Encoding", "identity");

  // Get the server IP for stream URL
  String streamUrl = "http://" + WiFi.localIP().toString() + ":81/stream";

  const char* html_start = R"rawhtml(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>SENTINEL — Animal Detection</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Syne+Mono&family=Space+Grotesk:wght@300;400;600;700&display=swap" rel="stylesheet">
<style>
  :root {
    --bg: #0a0d0f;
    --surface: #111518;
    --border: #1e2428;
    --accent: #00e5a0;
    --accent2: #ff4d4d;
    --warn: #ffb547;
    --text: #e8edf0;
    --muted: #5a6570;
    --mono: 'Syne Mono', monospace;
    --sans: 'Space Grotesk', sans-serif;
  }
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }

  body {
    background: var(--bg);
    color: var(--text);
    font-family: var(--sans);
    min-height: 100vh;
    overflow-x: hidden;
  }

  /* Scanline overlay */
  body::before {
    content: '';
    position: fixed; inset: 0; z-index: 9999; pointer-events: none;
    background: repeating-linear-gradient(0deg,
      transparent, transparent 2px,
      rgba(0,0,0,0.04) 2px, rgba(0,0,0,0.04) 4px);
  }

  header {
    display: flex; align-items: center; justify-content: space-between;
    padding: 1.2rem 2rem;
    border-bottom: 1px solid var(--border);
    background: rgba(10,13,15,0.95);
    backdrop-filter: blur(10px);
    position: sticky; top: 0; z-index: 100;
  }

  .logo {
    font-family: var(--mono);
    font-size: 1.1rem;
    letter-spacing: 0.15em;
    color: var(--accent);
  }
  .logo span { color: var(--muted); font-size: 0.75rem; display: block; letter-spacing: 0.2em; margin-top: 2px; }

  .status-badge {
    display: flex; align-items: center; gap: 0.5rem;
    font-family: var(--mono); font-size: 0.75rem; letter-spacing: 0.1em;
    padding: 0.4rem 0.9rem;
    border-radius: 2px;
    border: 1px solid var(--border);
    transition: all 0.3s;
  }
  .status-badge.clear { border-color: var(--accent); color: var(--accent); }
  .status-badge.alert { border-color: var(--accent2); color: var(--accent2); animation: pulse-border 1s infinite; }
  @keyframes pulse-border {
    0%, 100% { box-shadow: 0 0 0 0 rgba(255,77,77,0.4); }
    50% { box-shadow: 0 0 0 6px rgba(255,77,77,0); }
  }

  .dot {
    width: 7px; height: 7px; border-radius: 50%;
    background: currentColor;
    animation: blink 1.5s ease-in-out infinite;
  }
  @keyframes blink { 0%,100%{opacity:1} 50%{opacity:0.2} }

  main {
    display: grid;
    grid-template-columns: 1fr 340px;
    grid-template-rows: auto auto;
    gap: 1.5rem;
    padding: 1.5rem 2rem;
    max-width: 1400px; margin: 0 auto;
  }

  /* ── STREAM PANEL ── */
  .stream-panel {
    grid-row: 1 / 3;
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 4px;
    overflow: hidden;
    display: flex; flex-direction: column;
  }

  .panel-header {
    padding: 0.75rem 1.2rem;
    border-bottom: 1px solid var(--border);
    display: flex; align-items: center; justify-content: space-between;
    font-family: var(--mono); font-size: 0.72rem; letter-spacing: 0.12em;
    color: var(--muted);
  }
  .panel-header strong { color: var(--text); font-family: var(--mono); }

  .stream-wrapper {
    flex: 1;
    background: #000;
    position: relative;
    display: flex; align-items: center; justify-content: center;
    min-height: 380px;
  }

  #camStream {
    width: 100%; height: 100%;
    object-fit: contain;
    display: block;
  }

  .stream-overlay {
    position: absolute; inset: 0; pointer-events: none;
    border: 2px solid transparent;
    transition: border-color 0.3s;
  }
  .stream-overlay.detected { border-color: var(--accent2); }

  /* Corner brackets */
  .stream-overlay::before,
  .stream-overlay::after {
    content: '';
    position: absolute;
    width: 20px; height: 20px;
  }
  .stream-overlay::before {
    top: 8px; left: 8px;
    border-top: 2px solid var(--accent);
    border-left: 2px solid var(--accent);
  }
  .stream-overlay::after {
    bottom: 8px; right: 8px;
    border-bottom: 2px solid var(--accent);
    border-right: 2px solid var(--accent);
  }

  /* ── STAT CARDS ── */
  .stats-grid {
    display: grid; grid-template-columns: 1fr 1fr; gap: 1rem;
  }

  .stat-card {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 4px;
    padding: 1.2rem;
    transition: border-color 0.3s;
  }
  .stat-card:hover { border-color: var(--accent); }

  .stat-label {
    font-family: var(--mono);
    font-size: 0.65rem;
    letter-spacing: 0.15em;
    color: var(--muted);
    text-transform: uppercase;
    margin-bottom: 0.6rem;
  }

  .stat-value {
    font-family: var(--mono);
    font-size: 2rem;
    font-weight: 400;
    line-height: 1;
    color: var(--text);
    transition: color 0.3s;
  }
  .stat-value.alert-color { color: var(--accent2); }
  .stat-value.safe-color  { color: var(--accent); }

  .stat-unit {
    font-family: var(--mono);
    font-size: 0.75rem;
    color: var(--muted);
    margin-top: 0.3rem;
  }

  /* Distance bar */
  .dist-bar-wrap {
    margin-top: 0.8rem;
    height: 3px;
    background: var(--border);
    border-radius: 2px;
    overflow: hidden;
  }
  .dist-bar {
    height: 100%;
    background: var(--accent);
    transition: width 0.5s, background 0.3s;
    border-radius: 2px;
  }

  /* ── EVENTS LOG ── */
  .events-panel {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 4px;
    overflow: hidden;
    max-height: 320px;
    display: flex; flex-direction: column;
  }

  .events-list {
    flex: 1;
    overflow-y: auto;
    padding: 0.5rem 0;
  }
  .events-list::-webkit-scrollbar { width: 4px; }
  .events-list::-webkit-scrollbar-track { background: var(--bg); }
  .events-list::-webkit-scrollbar-thumb { background: var(--border); border-radius: 2px; }

  .event-row {
    display: flex; align-items: center; gap: 0.8rem;
    padding: 0.55rem 1.2rem;
    border-bottom: 1px solid rgba(30,36,40,0.6);
    font-family: var(--mono); font-size: 0.72rem;
    animation: slideIn 0.3s ease;
  }
  @keyframes slideIn { from { opacity: 0; transform: translateX(-8px); } to { opacity: 1; transform: none; } }

  .event-icon { color: var(--accent2); font-size: 1rem; }
  .event-time { color: var(--muted); flex: 1; }
  .event-dist { color: var(--warn); }

  .empty-state {
    padding: 2rem;
    text-align: center;
    color: var(--muted);
    font-family: var(--mono);
    font-size: 0.75rem;
    letter-spacing: 0.1em;
  }

  /* ── UPTIME ── */
  .uptime-row {
    padding: 0.6rem 1.2rem;
    border-top: 1px solid var(--border);
    font-family: var(--mono);
    font-size: 0.7rem;
    color: var(--muted);
    display: flex; justify-content: space-between;
  }
  #uptimeVal { color: var(--accent); }

  @media (max-width: 900px) {
    main { grid-template-columns: 1fr; }
    .stream-panel { grid-row: auto; }
  }
</style>
</head>
<body>

<header>
  <div class="logo">
    SENTINEL
    <span>ANIMAL DETECTION SYSTEM v1.0</span>
  </div>
  <div class="status-badge clear" id="statusBadge">
    <div class="dot"></div>
    <span id="statusText">MONITORING</span>
  </div>
</header>

<main>
  <!-- STREAM -->
  <div class="stream-panel">
    <div class="panel-header">
      <strong>LIVE FEED</strong>
      <span id="streamLabel">MJPEG · 30fps</span>
    </div>
    <div class="stream-wrapper">
)rawhtml";

  httpd_resp_sendstr_chunk(req, html_start);

  // Inject stream URL dynamically
  String streamPart = "<img id='camStream' src='" + streamUrl + "' alt='Camera Stream'>";
  httpd_resp_sendstr_chunk(req, streamPart.c_str());

  const char* html_end = R"rawhtml(
      <div class="stream-overlay" id="streamOverlay"></div>
    </div>
  </div>

  <!-- STATS -->
  <div class="stats-grid">

    <div class="stat-card">
      <div class="stat-label">▸ DISTANCE</div>
      <div class="stat-value" id="distVal">—</div>
      <div class="stat-unit">centimeters</div>
      <div class="dist-bar-wrap">
        <div class="dist-bar" id="distBar" style="width:0%"></div>
      </div>
    </div>

    <div class="stat-card">
      <div class="stat-label">▸ STATUS</div>
      <div class="stat-value safe-color" id="presenceVal">CLEAR</div>
      <div class="stat-unit">zone status</div>
    </div>

    <div class="stat-card">
      <div class="stat-label">▸ DETECTIONS</div>
      <div class="stat-value" id="totalVal">0</div>
      <div class="stat-unit">total events</div>
    </div>

    <div class="stat-card">
      <div class="stat-label">▸ THRESHOLD</div>
      <div class="stat-value" id="threshVal">—</div>
      <div class="stat-unit">trigger distance (cm)</div>
    </div>

  </div>

  <!-- EVENTS LOG -->
  <div class="events-panel">
    <div class="panel-header">
      <strong>EVENT LOG</strong>
      <span id="eventCount">0 EVENTS</span>
    </div>
    <div class="events-list" id="eventsList">
      <div class="empty-state">NO DETECTIONS YET</div>
    </div>
    <div class="uptime-row">
      <span>UPTIME</span>
      <span id="uptimeVal">0s</span>
    </div>
  </div>
</main>

<script>
  const STATS_URL = '/stats';
  let lastEventCount = 0;

  function formatUptime(s) {
    if (s < 60) return s + 's';
    if (s < 3600) return Math.floor(s/60) + 'm ' + (s%60) + 's';
    return Math.floor(s/3600) + 'h ' + Math.floor((s%3600)/60) + 'm';
  }

  function formatAgo(s) {
    if (s < 60) return s + 's ago';
    return Math.floor(s/60) + 'm ago';
  }

  async function fetchStats() {
    try {
      const res = await fetch(STATS_URL);
      if (!res.ok) return;
      const d = await res.json();

      // Distance
      const dist = d.distance;
      const distStr = dist < 0 ? '—' : dist.toFixed(1);
      document.getElementById('distVal').textContent = distStr;

      // Bar (max 200cm = 100%)
      const pct = dist < 0 ? 0 : Math.min(100, (dist / 200) * 100);
      const bar = document.getElementById('distBar');
      bar.style.width = pct + '%';
      bar.style.background = d.animal_present ? 'var(--accent2)' : 'var(--accent)';

      // Presence
      const presEl = document.getElementById('presenceVal');
      const badge  = document.getElementById('statusBadge');
      const overlay = document.getElementById('streamOverlay');
      const statusTxt = document.getElementById('statusText');

      if (d.animal_present) {
        presEl.textContent = 'DETECTED';
        presEl.className = 'stat-value alert-color';
        badge.className = 'status-badge alert';
        statusTxt.textContent = '⚠ ALERT';
        overlay.classList.add('detected');
      } else {
        presEl.textContent = 'CLEAR';
        presEl.className = 'stat-value safe-color';
        badge.className = 'status-badge clear';
        statusTxt.textContent = 'MONITORING';
        overlay.classList.remove('detected');
      }

      // Stats
      document.getElementById('totalVal').textContent = d.total_detections;
      document.getElementById('threshVal').textContent = d.threshold;
      document.getElementById('uptimeVal').textContent = formatUptime(d.uptime);
      document.getElementById('eventCount').textContent = d.total_detections + ' EVENTS';

      // Events list
      if (d.events && d.events.length !== lastEventCount) {
        lastEventCount = d.events.length;
        const list = document.getElementById('eventsList');
        if (d.events.length === 0) {
          list.innerHTML = '<div class="empty-state">NO DETECTIONS YET</div>';
        } else {
          // Show newest first
          const sorted = [...d.events].reverse();
          list.innerHTML = sorted.map((e, i) =>
            `<div class="event-row">
              <span class="event-icon">◉</span>
              <span class="event-time">${formatAgo(e.ago)}</span>
              <span class="event-dist">${e.dist.toFixed(1)} cm</span>
            </div>`
          ).join('');
        }
      }

    } catch(err) {
      console.warn('Stats fetch error:', err);
    }
  }

  fetchStats();
  setInterval(fetchStats, 1000);
</script>
</body>
</html>
)rawhtml";

  httpd_resp_sendstr_chunk(req, html_end);
  httpd_resp_sendstr_chunk(req, NULL); // end chunked response
  return ESP_OK;
}

// ═══════════════════════════════════════
//     START CAMERA WEB SERVER (port 80)
// ═══════════════════════════════════════
void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.max_uri_handlers = 8;
  config.stack_size = 8192;

  httpd_uri_t index_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_handler,
    .user_ctx = NULL
  };
  httpd_uri_t stats_uri = {
    .uri = "/stats",
    .method = HTTP_GET,
    .handler = stats_handler,
    .user_ctx = NULL
  };

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &stats_uri);
    Serial.println("Dashboard server started on port 80");
  }

  // Stream server on port 81
  config.server_port = 81;
  config.ctrl_port = 32769;

  httpd_uri_t stream_uri = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = stream_handler,
    .user_ctx = NULL
  };

  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println("Stream server started on port 81");
  }
}

// ═══════════════════════════════════════
//                 SETUP
// ═══════════════════════════════════════
void setup() {
  Serial.begin(115200);
  Serial.println("\n\n╔══ SENTINEL ANIMAL DETECTION ══╗");

  // Pin setup
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, LOW);

  // ── Camera Init ──
  camera_config_t cam_config;
  cam_config.ledc_channel = LEDC_CHANNEL_0;
  cam_config.ledc_timer   = LEDC_TIMER_0;
  cam_config.pin_d0       = Y2_GPIO_NUM;
  cam_config.pin_d1       = Y3_GPIO_NUM;
  cam_config.pin_d2       = Y4_GPIO_NUM;
  cam_config.pin_d3       = Y5_GPIO_NUM;
  cam_config.pin_d4       = Y6_GPIO_NUM;
  cam_config.pin_d5       = Y7_GPIO_NUM;
  cam_config.pin_d6       = Y8_GPIO_NUM;
  cam_config.pin_d7       = Y9_GPIO_NUM;
  cam_config.pin_xclk     = XCLK_GPIO_NUM;
  cam_config.pin_pclk     = PCLK_GPIO_NUM;
  cam_config.pin_vsync    = VSYNC_GPIO_NUM;
  cam_config.pin_href     = HREF_GPIO_NUM;
  cam_config.pin_sscb_sda = SIOD_GPIO_NUM;
  cam_config.pin_sscb_scl = SIOC_GPIO_NUM;
  cam_config.pin_pwdn     = PWDN_GPIO_NUM;
  cam_config.pin_reset    = RESET_GPIO_NUM;
  cam_config.xclk_freq_hz = 20000000;
  cam_config.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    cam_config.frame_size   = FRAMESIZE_SVGA;  // 800x600
    cam_config.jpeg_quality = 12;
    cam_config.fb_count     = 2;
    Serial.println("PSRAM found — using SVGA");
  } else {
    cam_config.frame_size   = FRAMESIZE_CIF;   // 400x296
    cam_config.jpeg_quality = 20;
    cam_config.fb_count     = 1;
    Serial.println("No PSRAM — using CIF");
  }

  esp_err_t err = esp_camera_init(&cam_config);
  if (err != ESP_OK) {
    Serial.printf("Camera init FAILED: 0x%x\n", err);
    // Flash LED rapidly as error indicator
    while (true) {
      digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      delay(100);
    }
  }

  // Optional: flip image if camera is mounted upside down
  sensor_t* s = esp_camera_sensor_get();
  s->set_vflip(s, 0);       // 1 = flip vertically
  s->set_hmirror(s, 0);     // 1 = mirror horizontally
  s->set_brightness(s, 1);
  s->set_saturation(s, 0);

  Serial.println("Camera initialized OK");

  // ── WiFi ──
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500); Serial.print("."); tries++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected!");
    Serial.print("Dashboard: http://"); Serial.println(WiFi.localIP());
    Serial.print("Stream:    http://"); Serial.print(WiFi.localIP()); Serial.println(":81/stream");
  } else {
    Serial.println("\nWiFi FAILED — check credentials");
  }

  systemStartTime = millis();
  startCameraServer();

  // Startup beep
  digitalWrite(BUZZER_PIN, HIGH); delay(100); digitalWrite(BUZZER_PIN, LOW);
  delay(80);
  digitalWrite(BUZZER_PIN, HIGH); delay(100); digitalWrite(BUZZER_PIN, LOW);

  Serial.println("╚══ SYSTEM READY ══╝");
}

// ═══════════════════════════════════════
//                 LOOP
// ═══════════════════════════════════════
void loop() {
  float dist = measureDistance();
  lastDistance = dist;

  unsigned long now = millis();
  bool withinRange = (dist > 0 && dist < DETECTION_DISTANCE_CM);
  bool cooldownOk  = (now - lastDetectionTime) > COOLDOWN_MS;

  if (withinRange) {
    animalPresent = true;
    if (cooldownOk) {
      Serial.printf("⚠ DETECTED at %.1f cm\n", dist);
      logDetection(dist);
      triggerBuzzer();
      lastDetectionTime = now;
    }
  } else {
    animalPresent = false;
  }

  delay(200); // ~5 Hz polling
}
