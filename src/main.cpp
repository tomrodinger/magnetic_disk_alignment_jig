#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>

#include <Communication.h>
#include <Servomotor.h>

#define WIFI_AP_SSID "Magnetic_Disk_Alignment_Jig"
#define WIFI_AP_PASS "Magnetic_Disk_Alignment_Jig"

namespace {

constexpr uint8_t k_motor_alias = 255;

constexpr int8_t k_rs485_txd = 4;
constexpr int8_t k_rs485_rxd = 5;

constexpr int k_fast_spin_button_pin = 36;
constexpr int k_slow_spin_button_pin = 37;
constexpr int k_reset_button_pin = 35;
constexpr uint32_t k_button_debounce_ms = 30;

constexpr uint16_t k_default_motor_current = 100;
constexpr float k_default_fast_duration_s = 10.0f;
constexpr float k_default_fast_speed_rps = 1.0f;
constexpr float k_default_slow_duration_s = 10.0f;
constexpr float k_default_slow_speed_rps = 0.1f;
constexpr uint32_t k_system_reset_settle_ms = 1000;
constexpr uint16_t k_prefs_schema_version = 2u;

WebServer g_server(80);
Preferences g_prefs;
bool g_prefs_ready = false;

Servomotor g_motor(k_motor_alias, Serial1, k_rs485_rxd, k_rs485_txd);

uint16_t g_motor_current = k_default_motor_current;
float g_fast_duration_s = k_default_fast_duration_s;
float g_fast_speed_rps = k_default_fast_speed_rps;
float g_slow_duration_s = k_default_slow_duration_s;
float g_slow_speed_rps = k_default_slow_speed_rps;

String g_last_action = "Booting";
bool g_spin_running = false;
bool g_spin_requested = false;
bool g_spin_request_is_slow = false;
bool g_reset_requested = false;
float g_spin_remaining_s = 0.0f;

struct ButtonState {
  bool raw_last;
  bool stable;
  uint32_t last_change_ms;
  bool armed;
};

ButtonState g_fast_spin_button_state{true, true, 0u, true};
ButtonState g_slow_spin_button_state{true, true, 0u, true};
ButtonState g_reset_button_state{true, true, 0u, true};

static String json_escape(const String &in) {
  String out;
  out.reserve(in.length() + 8);
  for (size_t i = 0; i < in.length(); ++i) {
    const char c = in[i];
    switch (c) {
      case '\\': out += "\\\\"; break;
      case '"': out += "\\\""; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out += c; break;
    }
  }
  return out;
}

static void set_last_action(const String &msg) {
  g_last_action = msg;
  Serial.println(msg);
}

// Alias 255 is broadcast: the motor executes commands but never responds,
// so a timeout is the expected result and not an error.
static bool motor_ok(const char *label) {
  const int err = g_motor.getError();
  if (err == 0 || err == COMMUNICATION_ERROR_TIMEOUT) return true;
  set_last_action(String(label) + " failed with errno=" + String(err));
  return false;
}

static void configure_motor_units() {
  g_motor.setPositionUnit(PositionUnit::SHAFT_ROTATIONS);
  g_motor.setVelocityUnit(VelocityUnit::ROTATIONS_PER_SECOND);
  g_motor.setTimeUnit(TimeUnit::SECONDS);
  g_motor.setVoltageUnit(VoltageUnit::VOLTS);
  g_motor.setTemperatureUnit(TemperatureUnit::CELSIUS);
}

static void handle_gpio_buttons();

static void wait_ms(uint32_t wait_ms) {
  const uint32_t start = millis();
  while ((uint32_t)(millis() - start) < wait_ms) {
    g_server.handleClient();
    handle_gpio_buttons();
    if (g_reset_requested) return;
    delay(10);
  }
}

static void load_persistent_state() {
  g_prefs_ready = g_prefs.begin("spincfg", false);
  if (g_prefs_ready) {
    const uint16_t stored_schema = g_prefs.getUShort("schema", 0u);
    if (stored_schema != k_prefs_schema_version) {
      g_prefs.clear();
      g_prefs.putUShort("schema", k_prefs_schema_version);
    }
  }
  if (g_prefs_ready) {
    g_motor_current = g_prefs.getUShort("current", k_default_motor_current);
    g_fast_duration_s = g_prefs.getFloat("f_dur", k_default_fast_duration_s);
    g_fast_speed_rps = g_prefs.getFloat("f_spd", k_default_fast_speed_rps);
    g_slow_duration_s = g_prefs.getFloat("s_dur", k_default_slow_duration_s);
    g_slow_speed_rps = g_prefs.getFloat("s_spd", k_default_slow_speed_rps);
  }
}

static void save_settings() {
  if (!g_prefs_ready) return;
  g_prefs.putUShort("current", g_motor_current);
  g_prefs.putFloat("f_dur", g_fast_duration_s);
  g_prefs.putFloat("f_spd", g_fast_speed_rps);
  g_prefs.putFloat("s_dur", g_slow_duration_s);
  g_prefs.putFloat("s_spd", g_slow_speed_rps);
}

static void perform_system_reset() {
  set_last_action("Sending system reset");
  g_motor.systemReset();
  (void)motor_ok("systemReset");
  wait_ms(k_system_reset_settle_ms);
  set_last_action("System reset complete");
}

static void run_spin_sequence(bool slow) {
  g_spin_running = true;
  g_reset_requested = false;
  const char *mode = slow ? "Slow" : "Fast";
  const float duration = slow ? g_slow_duration_s : g_fast_duration_s;
  const float speed = slow ? g_slow_speed_rps : g_fast_speed_rps;

  set_last_action(String(mode) + " spin sequence starting");

  // Step 1: System reset
  g_motor.systemReset();
  (void)motor_ok("systemReset");

  // Step 2: Delay 1 second
  wait_ms(k_system_reset_settle_ms);
  if (g_reset_requested) goto interrupted;

  // Reconfigure motor units (lost after reset)
  configure_motor_units();

  // Step 3: Set motor current, max deviation, enable MOSFETs, start rotation
  g_motor.setMaximumMotorCurrentRaw(g_motor_current, g_motor_current);
  g_motor.setMaxAllowablePositionDeviationRaw((int64_t)2000000000);
  g_motor.enableMosfets();

  {
    const float total_rotations = speed * duration;
    set_last_action(String(mode) + " spinning " + String(total_rotations, 2) +
                    " rotations over " + String(duration, 2) + "s");
    g_motor.trapezoidMove(total_rotations, duration);
  }

  // Wait for the move to complete, updating remaining time for the UI
  {
    const uint32_t wait_total_ms = (uint32_t)(duration * 1000.0f) + 2000u;
    const uint32_t start = millis();
    while ((uint32_t)(millis() - start) < wait_total_ms) {
      g_spin_remaining_s = (float)(wait_total_ms - (uint32_t)(millis() - start)) / 1000.0f;
      g_server.handleClient();
      handle_gpio_buttons();
      if (g_reset_requested) { g_spin_remaining_s = 0.0f; goto interrupted; }
      delay(10);
    }
    g_spin_remaining_s = 0.0f;
  }

  // Disable MOSFETs
  g_motor.disableMosfets();
  (void)motor_ok("disableMosfets");

  set_last_action(String(mode) + " spin sequence complete");
  g_spin_running = false;
  return;

interrupted:
  g_motor.systemReset();
  (void)motor_ok("systemReset");
  set_last_action("Spin interrupted by system reset");
  g_reset_requested = false;
  g_spin_running = false;
}

static void send_live_json() {
  String json = "{";
  json += "\"ap_ssid\":\"" + json_escape(String(WIFI_AP_SSID)) + "\"";
  json += ",\"ap_ip\":\"" + WiFi.softAPIP().toString() + "\"";
  json += ",\"last_action\":\"" + json_escape(g_last_action) + "\"";
  json += ",\"spin_running\":" + String(g_spin_running ? "true" : "false");
  json += ",\"spin_remaining_s\":" + String(g_spin_remaining_s, 1);
  json += ",\"motor_current\":" + String((unsigned)g_motor_current);
  json += ",\"fast_duration_s\":" + String(g_fast_duration_s, 4);
  json += ",\"fast_speed_rps\":" + String(g_fast_speed_rps, 4);
  json += ",\"slow_duration_s\":" + String(g_slow_duration_s, 4);
  json += ",\"slow_speed_rps\":" + String(g_slow_speed_rps, 4);
  json += "}";
  g_server.send(200, "application/json", json);
}

static void send_action_json(bool ok, const String &message, int http_code = 200) {
  String json = "{";
  json += "\"ok\":" + String(ok ? "true" : "false");
  json += ",\"message\":\"" + json_escape(message) + "\"";
  json += ",\"spin_running\":" + String(g_spin_running ? "true" : "false");
  json += "}";
  g_server.send(http_code, "application/json", json);
}

static void handle_root() {
  static const char k_index_html[] PROGMEM = R"HTML(
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Magnetic Disk Alignment Jig</title>
  <style>
    :root { color-scheme: light; }
    body { font-family: Arial, sans-serif; margin: 0; background: #f3f6fb; color: #17202a; }
    .wrap { max-width: 700px; margin: 0 auto; padding: 20px; }
    h1 { margin: 0 0 16px 0; }
    h2 { margin-top: 0; }
    .card { background: white; border-radius: 14px; padding: 18px; box-shadow: 0 8px 24px rgba(0,0,0,0.08); margin-bottom: 18px; }
    .status-grid { display: grid; grid-template-columns: repeat(auto-fit,minmax(200px,1fr)); gap: 12px; }
    .status-box { background: #f8fafc; border: 1px solid #d9e2ec; border-radius: 10px; padding: 12px; }
    label { font-weight: 600; display: block; margin-bottom: 6px; }
    input[type='number'] { width: 100%; box-sizing: border-box; padding: 10px; border-radius: 8px; border: 1px solid #b8c4d1; }
    button { border: 0; border-radius: 10px; padding: 10px 14px; font-size: 14px; font-weight: 700; cursor: pointer; background: #2563eb; color: white; }
    button.secondary { background: #475569; }
    button.warn { background: #dc2626; }
    button.safe { background: #059669; }
    button.slow { background: #d97706; color: white; }
    .muted { color: #52606d; font-size: 14px; }
    .mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
    .button-row { display: flex; flex-wrap: wrap; gap: 10px; }
    .settings-section { margin-bottom: 16px; }
    .settings-section h3 { margin: 0 0 8px 0; font-size: 15px; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>Magnetic Disk Alignment Jig</h1>

    <div id="countdownCard" class="card" style="display:none; text-align:center;">
      <div id="countdown" style="font-size:48px; font-weight:700; font-family:ui-monospace,SFMono-Regular,Menlo,monospace; color:#2563eb;"></div>
    </div>

    <div class="card">
      <h2>Control</h2>
      <div class="button-row" style="margin-bottom:14px; align-items:center;">
        <button class="safe" onclick="startSpin('fast')">Fast Spin</button>
        <button class="slow" onclick="startSpin('slow')">Slow Spin</button>
        <button class="secondary" onclick="resetSystem()">System Reset</button>
      </div>
    </div>

    <div class="card">
      <h2>Settings</h2>

      <div class="status-grid" style="margin-bottom:14px">
        <div>
          <label for="motorCurrent">Motor Current (0..390)</label>
          <input id="motorCurrent" type="number" min="0" max="390" step="1">
        </div>
      </div>

      <div class="settings-section">
        <h3>Fast Spin</h3>
        <div class="status-grid">
          <div>
            <label for="fastDuration">Duration (seconds)</label>
            <input id="fastDuration" type="number" min="0.1" step="0.1">
          </div>
          <div>
            <label for="fastSpeed">Speed (rotations/sec)</label>
            <input id="fastSpeed" type="number" min="0.01" step="0.01">
          </div>
        </div>
      </div>

      <div class="settings-section">
        <h3>Slow Spin</h3>
        <div class="status-grid">
          <div>
            <label for="slowDuration">Duration (seconds)</label>
            <input id="slowDuration" type="number" min="0.1" step="0.1">
          </div>
          <div>
            <label for="slowSpeed">Speed (rotations/sec)</label>
            <input id="slowSpeed" type="number" min="0.01" step="0.01">
          </div>
        </div>
      </div>

      <div class="button-row" style="margin-top:12px">
        <button class="secondary" onclick="saveSettings()">Save Settings</button>
      </div>
    </div>

    <div class="card">
      <h2>Status</h2>
      <div class="status-grid">
        <div class="status-box">
          <div><strong>WiFi AP</strong></div>
          <div>SSID: <span id="ap_ssid" class="mono">-</span></div>
          <div>IP: <span id="ap_ip" class="mono">-</span></div>
        </div>
        <div class="status-box">
          <div><strong>Spin</strong></div>
          <div>Running: <span id="spin_running">-</span></div>
        </div>
      </div>
      <div style="margin-top:12px"><strong>Last action:</strong> <span id="last_action" class="mono">-</span></div>
    </div>
  </div>

  <script>
    async function post(url) {
      const r = await fetch(url, { method: 'POST' });
      const t = await r.text();
      try {
        const j = JSON.parse(t);
        if (!j.ok) alert(j.message || 'Command failed');
      } catch (e) {
        alert('Unexpected response: ' + t);
      }
    }

    async function startSpin(mode) {
      await post('/api/spin/start?mode=' + encodeURIComponent(mode));
    }

    async function resetSystem() {
      await post('/api/system/reset');
    }

    async function saveSettings() {
      const params = new URLSearchParams({
        motorCurrent: String(Math.round(Number(document.getElementById('motorCurrent').value || '0'))),
        fastDuration: String(Number(document.getElementById('fastDuration').value || '0')),
        fastSpeed: String(Number(document.getElementById('fastSpeed').value || '0')),
        slowDuration: String(Number(document.getElementById('slowDuration').value || '0')),
        slowSpeed: String(Number(document.getElementById('slowSpeed').value || '0')),
      });
      await post('/api/settings/save?' + params.toString());
    }

    function applyLive(j) {
      document.getElementById('ap_ssid').textContent = j.ap_ssid || '-';
      document.getElementById('ap_ip').textContent = j.ap_ip || '-';
      document.getElementById('spin_running').textContent = String(j.spin_running);
      document.getElementById('last_action').textContent = j.last_action || '-';
      const remaining = Number(j.spin_remaining_s || 0);
      const card = document.getElementById('countdownCard');
      const el = document.getElementById('countdown');
      if (remaining > 0) {
        el.textContent = remaining.toFixed(1) + 's remaining';
        card.style.display = '';
      } else {
        card.style.display = 'none';
      }
    }

    function applySettings(j) {
      document.getElementById('motorCurrent').value = j.motor_current || 0;
      document.getElementById('fastDuration').value = j.fast_duration_s || 0;
      document.getElementById('fastSpeed').value = j.fast_speed_rps || 0;
      document.getElementById('slowDuration').value = j.slow_duration_s || 0;
      document.getElementById('slowSpeed').value = j.slow_speed_rps || 0;
    }

    async function refreshLive() {
      try {
        const r = await fetch('/api/live');
        const j = await r.json();
        applyLive(j);
      } catch(e) {}
    }

    async function loadInitial() {
      const r = await fetch('/api/live');
      const j = await r.json();
      applyLive(j);
      applySettings(j);
    }

    loadInitial();
    setInterval(refreshLive, 500);
  </script>
</body>
</html>
)HTML";

  g_server.send(200, "text/html", k_index_html);
}

static void setup_routes() {
  g_server.on("/", HTTP_GET, []() { handle_root(); });
  g_server.on("/api/live", HTTP_GET, []() { send_live_json(); });

  g_server.on("/api/spin/start", HTTP_POST, []() {
    if (g_spin_running || g_spin_requested) {
      send_action_json(false, "Spin already running or queued", 409);
      return;
    }
    const String mode = g_server.arg("mode");
    g_spin_request_is_slow = (mode == "slow");
    g_spin_requested = true;
    send_action_json(true, g_spin_request_is_slow ? "Slow spin queued" : "Fast spin queued");
  });

  g_server.on("/api/system/reset", HTTP_POST, []() {
    if (g_spin_running) {
      g_reset_requested = true;
      send_action_json(true, "System reset will interrupt spin");
      return;
    }
    perform_system_reset();
    send_action_json(true, "System reset sent");
  });

  g_server.on("/api/settings/save", HTTP_POST, []() {
    if (g_spin_running) {
      send_action_json(false, "Action rejected while spin is running", 409);
      return;
    }
    const uint16_t current = (uint16_t)g_server.arg("motorCurrent").toInt();
    const float f_dur = g_server.arg("fastDuration").toFloat();
    const float f_spd = g_server.arg("fastSpeed").toFloat();
    const float s_dur = g_server.arg("slowDuration").toFloat();
    const float s_spd = g_server.arg("slowSpeed").toFloat();
    if (current > 390u) {
      send_action_json(false, "Motor current must be 0..390", 400);
      return;
    }
    if (!(f_dur > 0.0f) || !(f_spd > 0.0f)) {
      send_action_json(false, "Fast spin duration and speed must be > 0", 400);
      return;
    }
    if (!(s_dur > 0.0f) || !(s_spd > 0.0f)) {
      send_action_json(false, "Slow spin duration and speed must be > 0", 400);
      return;
    }
    g_motor_current = current;
    g_fast_duration_s = f_dur;
    g_fast_speed_rps = f_spd;
    g_slow_duration_s = s_dur;
    g_slow_speed_rps = s_spd;
    save_settings();
    set_last_action("Settings saved");
    send_action_json(true, "Settings saved");
  });

  g_server.onNotFound([]() { g_server.send(404, "text/plain", "Not found"); });
}

static void handle_button(ButtonState &state, int pin, void (*on_press)()) {
  const bool raw = (digitalRead(pin) != LOW);
  const uint32_t now = millis();
  if (raw != state.raw_last) {
    state.raw_last = raw;
    state.last_change_ms = now;
  }
  if ((uint32_t)(now - state.last_change_ms) < k_button_debounce_ms) return;
  if (state.stable != raw) {
    state.stable = raw;
    if (!state.stable && state.armed) {
      state.armed = false;
      on_press();
    }
    if (state.stable) state.armed = true;
  }
}

static void on_fast_spin_button_pressed() {
  if (g_spin_running || g_spin_requested) return;
  g_spin_request_is_slow = false;
  g_spin_requested = true;
  set_last_action("Fast spin queued (GPIO button)");
}

static void on_slow_spin_button_pressed() {
  if (g_spin_running || g_spin_requested) return;
  g_spin_request_is_slow = true;
  g_spin_requested = true;
  set_last_action("Slow spin queued (GPIO button)");
}

static void on_reset_button_pressed() {
  if (g_spin_running) {
    g_reset_requested = true;
    return;
  }
  perform_system_reset();
}

static void handle_gpio_buttons() {
  handle_button(g_fast_spin_button_state, k_fast_spin_button_pin, on_fast_spin_button_pressed);
  handle_button(g_slow_spin_button_state, k_slow_spin_button_pin, on_slow_spin_button_pressed);
  handle_button(g_reset_button_state, k_reset_button_pin, on_reset_button_pressed);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("Magnetic Disk Alignment Jig starting...");
  pinMode(k_fast_spin_button_pin, INPUT_PULLUP);
  pinMode(k_slow_spin_button_pin, INPUT_PULLUP);
  pinMode(k_reset_button_pin, INPUT_PULLUP);
  configure_motor_units();
  load_persistent_state();
  WiFi.mode(WIFI_AP);
  const bool ap_ok = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  Serial.printf("WiFi AP %s\n", ap_ok ? "started" : "failed");
  Serial.printf("WiFi AP IP: %s\n", WiFi.softAPIP().toString().c_str());
  setup_routes();
  g_server.begin();
  set_last_action("Ready");
}

void loop() {
  handle_gpio_buttons();
  g_server.handleClient();
  if (g_spin_requested && !g_spin_running) {
    const bool slow = g_spin_request_is_slow;
    g_spin_requested = false;
    run_spin_sequence(slow);
  }
  delay(10);
}
