/*
  Project: camera robot car (Access Point Mode), версія v2 для дослідження
  Основа: Keyestudio camera robot car (змінений код)

  Що нового порівняно з попередньою версією:
   1. Аварійна зупинка (failsafe): якщо від сторінки немає команд довше за FAILSAFE_MS, моторы зупиняються.
      Сторінка під час утримання кнопки повторює команду кожні 200 мс (heartbeat).
   2. Виправлено потік відео: раніше кадри шириною <= 400 px (QVGA, CIF) не надсилались.
   3. Лише 3 рівні швидкості: 85, 170, 255 (як у документації Keyestudio).
   4. /set  : зміна роздільної здатності, якості JPEG, потужності Wi-Fi й failsafe без перепрошивки.
   5. /status: JSON зі станом (RSSI, FPS, розмір кадру, причина перезапуску тощо).
   6. Тестова панель на сторінці: RTT, RSSI, FPS, запис у CSV.
   7. Керування клавіатурою не спрацьовує, коли курсор у полі введення.

  ВАЖЛИВО: код перевірено на синтаксис без плати. Перед дослідом перевірте його на машинці
  на безпечній поверхні (колеса вгору), особливо аварійну зупинку.
*/
#include "esp_camera.h"        // драйвер камери ESP32-CAM
#include <WiFi.h>              // Wi-Fi
#include "esp_timer.h"         // таймер
#include "img_converters.h"    // конвертер зображень
#include "Arduino.h"           // Arduino
#include "fb_gfx.h"            // графіка буфера кадру
#include "soc/soc.h"           // для вимкнення brownout
#include "soc/rtc_cntl_reg.h"  // для вимкнення brownout
#include "esp_http_server.h"   // HTTP-сервер
#include "esp_wifi.h"          // список підключених клієнтів (RSSI)
#include "esp_system.h"        // причина перезапуску

// ---------- Налаштування ----------
const char *ssid = "ESP32_Car_AP";   // Ім'я точки доступу
const char *password = "12345678";   // Пароль (мінімум 8 символів)
#define WIFI_CHANNEL 1               // Канал Wi-Fi 1..11 (змінюється лише перепрошивкою)
#define DISABLE_BROWNOUT 1           // 1 = детектор просідання живлення вимкнено (як було); 0 = увімкнено
#define FAILSAFE_MS 500              // стоп, якщо немає команд довше за цей час, мс

// Піни камери
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27

#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22

// Піни моторів
#define MOTOR_R_PIN_1 14
#define MOTOR_R_PIN_2 15
#define MOTOR_L_PIN_1 13
#define MOTOR_L_PIN_2 12
// Світлодіод
#define LED_GPIO_NUM 4

// Швидкість: 85 (низька), 170 (середня), 255 (висока)
int MOTOR_R_Speed = 255;
int MOTOR_L_Speed = 255;

// Вертикальне віддзеркалення відео
bool Video_Flip = true;

// ---------- Аварійна зупинка ----------
volatile bool moving = false;               // чи їде машинка зараз
volatile unsigned long lastCmdMs = 0;       // час останньої команди руху
volatile bool failsafeOn = true;            // можна вимкнути для експерименту через /set?failsafe=off
volatile unsigned long failsafeTrips = 0;   // скільки разів спрацювала аварійна зупинка

// ---------- Стан камери та Wi-Fi ----------
struct ResOpt {
  const char *name;
  framesize_t fs;
};
const ResOpt RES_OPTS[] = {
  { "qvga", FRAMESIZE_QVGA },  // 320x240
  { "cif", FRAMESIZE_CIF },    // 400x296
  { "hvga", FRAMESIZE_HVGA },  // 480x320
  { "vga", FRAMESIZE_VGA },    // 640x480
  { "svga", FRAMESIZE_SVGA }   // 800x600
};
int resMaxIdx = 2;     // найбільший дозволений індекс (без PSRAM: hvga; з PSRAM: svga)
int resIdx = 2;        // поточна роздільна здатність
int jpegQuality = 12;  // 10..40, менше = краща якість і більший кадр
int txDbm = 20;        // позначка потужності: 20 (19.5 дБм), 15, 11, 8 (8.5 дБм), 5, 2

// ---------- Статистика потоку ----------
volatile float streamFps = 0;
volatile unsigned long lastFrameLen = 0;
volatile unsigned long lastFrameMs = 0;
static unsigned long statT0 = 0;
static unsigned int statFrames = 0;

#define PART_BOUNDARY "123456789000000000000987654321"  // межа MIME-потоку
static const char *_STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *_STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *_STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

httpd_handle_t camera_httpd = NULL;
httpd_handle_t stream_httpd = NULL;

void startCameraServer();

// ---------- Допоміжні функції ----------
const char *resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog";
    default: return "other";
  }
}

void setMotors(int r1, int r2, int l1, int l2) {
  analogWrite(MOTOR_R_PIN_1, r1);
  analogWrite(MOTOR_R_PIN_2, r2);
  analogWrite(MOTOR_L_PIN_1, l1);
  analogWrite(MOTOR_L_PIN_2, l2);
}

void stopMotors() {
  setMotors(0, 0, 0, 0);
  moving = false;
}

bool applyTxPower(int dbm) {
  wifi_power_t p;
  switch (dbm) {
    case 20: p = WIFI_POWER_19_5dBm; break;
    case 15: p = WIFI_POWER_15dBm; break;
    case 11: p = WIFI_POWER_11dBm; break;
    case 8: p = WIFI_POWER_8_5dBm; break;
    case 5: p = WIFI_POWER_5dBm; break;
    case 2: p = WIFI_POWER_2dBm; break;
    default: return false;
  }
  WiFi.setTxPower(p);
  txDbm = dbm;
  return true;
}

void setup() {
#if DISABLE_BROWNOUT
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // вимкнути детектор просідання живлення
#endif

  pinMode(MOTOR_R_PIN_1, OUTPUT);
  pinMode(MOTOR_R_PIN_2, OUTPUT);
  pinMode(MOTOR_L_PIN_1, OUTPUT);
  pinMode(MOTOR_L_PIN_2, OUTPUT);
  pinMode(LED_GPIO_NUM, OUTPUT);
  stopMotors();
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  Serial.printf("\nReset reason: %s\n", resetReasonStr());

  bool hasPsram = psramFound();
  if (hasPsram) {
    resMaxIdx = 4;  // svga
    resIdx = 3;     // за замовчуванням vga
  } else {
    resMaxIdx = 2;  // hvga
    resIdx = 2;
  }

  // Налаштування камери
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  // Ініціалізуємо на максимальній дозволеній роздільній здатності, щоб буфери
  // були достатніми, а потім знижуємо до робочої.
  config.frame_size = RES_OPTS[resMaxIdx].fs;
  config.jpeg_quality = jpegQuality;
  if (hasPsram) {
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;  // завжди найновіший кадр, без накопичення затримки
  } else {
    config.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return;
  }

  sensor_t *s = esp_camera_sensor_get();
  s->set_framesize(s, RES_OPTS[resIdx].fs);
  s->set_quality(s, jpegQuality);
  s->set_vflip(s, Video_Flip ? 1 : 0);
  s->set_hmirror(s, 0);

  // Режим точки доступу (Access Point)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password, WIFI_CHANNEL);
  WiFi.setSleep(false);  // без енергозбереження Wi-Fi: швидша реакція
  applyTxPower(txDbm);
  delay(100);

  Serial.println("");
  Serial.println("Access Point Started!");
  Serial.print("Camera Stream Ready! Go to: http://");
  Serial.println(WiFi.softAPIP());

  startCameraServer();
}

void loop() {
  // Аварійна зупинка: немає команд довше за FAILSAFE_MS, а машинка їде
  if (moving && failsafeOn && (millis() - lastCmdMs > FAILSAFE_MS)) {
    stopMotors();
    failsafeTrips++;
    Serial.println("FAILSAFE: no commands, motors stopped");
  }
  delay(10);
}

// Сторінка керування
static const char PROGMEM INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
  <meta name="theme-color" content="#1C1C1E">
  <title>ESP32-CAM Robot</title>
  <style>
    :root {
      --coal: #1C1C1E;
      --coal-2: #272729;
      --coal-3: #333336;
      --line: #3D3D41;
      --amber: #FFBF00;
      --text: #F2F2F2;
      --muted: #939398;
      --danger: #FF5A52;
    }
    * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
    html, body {
      margin: 0;
      background: var(--coal);
      color: var(--text);
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
    }
    body { min-height: 100vh; display: flex; justify-content: center; padding: 16px; }
    .app { width: 100%; max-width: 520px; display: flex; flex-direction: column; gap: 18px; }

    header { display: flex; align-items: center; justify-content: space-between; gap: 12px; }
    h1 { margin: 0; font-size: 20px; font-weight: 800; letter-spacing: -0.01em; }
    .status { display: flex; align-items: center; gap: 8px; font-size: 13px; font-weight: 600; color: var(--muted); }
    .dot { width: 9px; height: 9px; border-radius: 50%; background: var(--muted); }
    .status.ok { color: var(--text); }
    .status.ok .dot { background: var(--amber); box-shadow: 0 0 8px var(--amber); }
    .status.bad { color: var(--danger); }
    .status.bad .dot { background: var(--danger); }

    /* Video frame with amber corner marks */
    .video {
      position: relative;
      aspect-ratio: 4 / 3;
      width: 100%;
      background: #000;
      border-radius: 6px;
      overflow: hidden;
    }
    .video img { width: 100%; height: 100%; object-fit: contain; display: block; }
    .video::before, .video::after {
      content: "";
      position: absolute;
      width: 28px;
      height: 28px;
      border: 3px solid var(--amber);
      pointer-events: none;
    }
    .video::before { top: 10px; left: 10px; border-right: 0; border-bottom: 0; border-top-left-radius: 4px; }
    .video::after { bottom: 10px; right: 10px; border-left: 0; border-top: 0; border-bottom-right-radius: 4px; }

    .ctrl { display: flex; flex-direction: column; gap: 16px; align-items: center; }

    /* Drive pad */
    .pad {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      grid-template-areas:
        ". up ."
        "lt st rt"
        ". dn .";
      gap: 10px;
      width: 100%;
      max-width: 320px;
    }
    .k-up { grid-area: up; }
    .k-lt { grid-area: lt; }
    .k-st { grid-area: st; }
    .k-rt { grid-area: rt; }
    .k-dn { grid-area: dn; }
    .btn {
      aspect-ratio: 1;
      position: relative;
      display: grid;
      place-items: center;
      border: 1px solid var(--line);
      border-radius: 20px;
      background: var(--coal-2);
      color: var(--amber);
      cursor: pointer;
      touch-action: none;
      user-select: none;
      -webkit-user-select: none;
      -webkit-touch-callout: none;
      transition: background .08s, color .08s, transform .08s;
    }
    .btn svg { width: 36%; fill: currentColor; pointer-events: none; }
    .btn.on, .btn:active { background: var(--amber); border-color: var(--amber); color: var(--coal); transform: scale(.95); }
    .k-dn svg { transform: rotate(180deg); }
    .k-lt svg { transform: rotate(-90deg); }
    .k-rt svg { transform: rotate(90deg); }
    .k-st { color: var(--danger); border-radius: 50%; }
    .k-st:active { background: var(--danger); border-color: var(--danger); color: #fff; }

    /* Light and speed */
    .row { display: flex; gap: 10px; width: 100%; max-width: 320px; }
    .toggle {
      flex: 1;
      height: 54px;
      display: flex;
      align-items: center;
      justify-content: center;
      gap: 10px;
      border: 1px solid var(--line);
      border-radius: 12px;
      background: var(--coal-2);
      color: var(--text);
      font: 700 15px system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
      cursor: pointer;
      touch-action: manipulation;
    }
    .lamp { width: 10px; height: 10px; border-radius: 50%; background: var(--coal-3); border: 1px solid var(--muted); }
    .toggle.on { background: var(--amber); border-color: var(--amber); color: var(--coal); }
    .toggle.on .lamp { background: var(--coal); border-color: var(--coal); }

    .speed {
      flex: 1.25;
      height: 54px;
      display: flex;
      align-items: center;
      justify-content: space-between;
      padding: 0 7px;
      border: 1px solid var(--line);
      border-radius: 12px;
      background: var(--coal-2);
    }
    .mini {
      width: 40px;
      height: 40px;
      border: 0;
      border-radius: 8px;
      background: var(--coal-3);
      color: var(--amber);
      font: 700 22px/1 system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
      cursor: pointer;
      touch-action: manipulation;
    }
    .mini:active { background: var(--amber); color: var(--coal); }
    .bars { display: flex; align-items: flex-end; gap: 4px; height: 24px; }
    .bars i { width: 9px; border-radius: 2px; background: var(--line); }
    .bars i:nth-child(1) { height: 10px; }
    .bars i:nth-child(2) { height: 17px; }
    .bars i:nth-child(3) { height: 24px; }
    .bars i.on { background: var(--amber); }

    .hint { margin: 0; font-size: 13px; color: var(--muted); text-align: center; }
    @media (hover: none) { .hint { display: none; } }

    /* Test panel */
    .test {
      width: 100%;
      max-width: 320px;
      border: 1px solid var(--line);
      border-radius: 12px;
      background: var(--coal-2);
      padding: 8px 12px;
      font-size: 13px;
    }
    .test summary { cursor: pointer; color: var(--muted); font-weight: 600; }
    .test .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin: 10px 0; }
    .test label { display: flex; flex-direction: column; gap: 4px; color: var(--muted); }
    .test label.chk { flex-direction: row; align-items: center; gap: 8px; }
    .test select, .test input[type=number], .test input[type=text] {
      background: var(--coal);
      color: var(--text);
      border: 1px solid var(--line);
      border-radius: 8px;
      padding: 6px;
      font: inherit;
      width: 100%;
    }
    .test button {
      background: var(--coal-3);
      color: var(--amber);
      border: 0;
      border-radius: 8px;
      padding: 8px 10px;
      font: 700 13px system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
      cursor: pointer;
      margin: 4px 4px 0 0;
    }
    .test button.rec { background: var(--danger); color: #fff; }
    .test .stats { margin-top: 8px; line-height: 1.5; color: var(--text); word-break: break-word; }
    .test .note { margin-top: 6px; }

    /* Phone held sideways: video on the left, controls on the right */
    @media (orientation: landscape) and (max-height: 520px) {
      body { padding: 10px 14px; }
      .app {
        max-width: none;
        display: grid;
        grid-template-columns: minmax(0, 1.5fr) minmax(0, 1fr);
        grid-template-areas: "hd hd" "vd ct";
        gap: 10px 18px;
        align-items: center;
      }
      header { grid-area: hd; }
      .video { grid-area: vd; max-height: calc(100vh - 72px); }
      .ctrl { grid-area: ct; }
      .pad, .row { max-width: 280px; }
    }

    /* Key hints on the drive buttons (shown on computers only) */
    .btn kbd {
      display: none;
      position: absolute;
      top: 9px;
      left: 12px;
      font: 600 13px system-ui, -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
      color: var(--muted);
    }
    .btn.on kbd { color: var(--coal); }

    /* Computer: everything fits on one screen, the video takes the free space */
    @media (min-width: 900px) and (min-height: 521px) {
      body { padding: 24px; align-items: center; }
      .app {
        max-width: 1320px;
        height: calc(100vh - 48px);
        display: grid;
        grid-template-columns: minmax(0, 1fr) 360px;
        grid-template-rows: auto minmax(0, 1fr);
        grid-template-areas: "hd hd" "vd ct";
        gap: 16px 24px;
      }
      header { grid-area: hd; }
      .video { grid-area: vd; aspect-ratio: auto; height: 100%; }
      .ctrl {
        grid-area: ct;
        justify-content: flex-start;
        padding: 24px 20px;
        background: var(--coal-2);
        border: 1px solid var(--line);
        border-radius: 16px;
        overflow-y: auto;
      }
      .btn, .toggle, .speed { background: var(--coal); }
      .test { background: var(--coal); }
      .pad { max-width: min(300px, 40vh); }
      .row { max-width: 300px; }
      .btn kbd { display: block; }
      .hint { line-height: 1.5; }
    }
  </style>
</head>
<body>
  <main class="app">
    <header>
      <h1>ESP32-CAM Robot</h1>
      <div class="status" id="status"><span class="dot"></span><span id="statusText">Connecting</span></div>
    </header>

    <div class="video"><img id="cam" alt="Camera view"></div>

    <div class="ctrl">
      <div class="pad">
        <button class="btn k-up" data-go="forward" aria-label="Forward"><kbd>W</kbd><svg viewBox="0 0 24 24"><path d="M12 4l8 9h-5v7H9v-7H4z"/></svg></button>
        <button class="btn k-lt" data-go="left" aria-label="Left"><kbd>A</kbd><svg viewBox="0 0 24 24"><path d="M12 4l8 9h-5v7H9v-7H4z"/></svg></button>
        <button class="btn k-st" id="stop" aria-label="Stop"><svg viewBox="0 0 24 24"><rect x="5" y="5" width="14" height="14" rx="2.5"/></svg></button>
        <button class="btn k-rt" data-go="right" aria-label="Right"><kbd>D</kbd><svg viewBox="0 0 24 24"><path d="M12 4l8 9h-5v7H9v-7H4z"/></svg></button>
        <button class="btn k-dn" data-go="backward" aria-label="Backward"><kbd>S</kbd><svg viewBox="0 0 24 24"><path d="M12 4l8 9h-5v7H9v-7H4z"/></svg></button>
      </div>

      <div class="row">
        <button class="toggle" id="led"><span class="lamp"></span><span id="ledText">Light off</span></button>
        <div class="speed">
          <button class="mini" id="spMinus" aria-label="Slower">&minus;</button>
          <div class="bars" id="bars" aria-label="Speed"><i></i><i></i><i></i></div>
          <button class="mini" id="spPlus" aria-label="Faster">+</button>
        </div>
      </div>

      <p class="hint">Drive with W A S D or the arrow keys. Space stops, L toggles the light, + and &minus; change the speed.</p>

      <details class="test" id="test">
        <summary>Test panel</summary>
        <div class="grid">
          <label>Resolution
            <select id="selRes">
              <option value="qvga">QVGA 320x240</option>
              <option value="cif">CIF 400x296</option>
              <option value="hvga">HVGA 480x320</option>
              <option value="vga">VGA 640x480</option>
              <option value="svga">SVGA 800x600</option>
            </select>
          </label>
          <label>JPEG quality (10-40)
            <input id="inQ" type="number" min="10" max="40" value="12">
          </label>
          <label>Wi-Fi TX power
            <select id="selTx">
              <option value="20">19.5 dBm</option>
              <option value="15">15 dBm</option>
              <option value="11">11 dBm</option>
              <option value="8">8.5 dBm</option>
              <option value="5">5 dBm</option>
              <option value="2">2 dBm</option>
            </select>
          </label>
          <label class="chk"><input type="checkbox" id="chkFs" checked> Failsafe</label>
        </div>
        <button id="btnApply">Apply</button>
        <div class="stats" id="stats">-</div>
        <div class="note"><input id="inNote" type="text" placeholder="note for log (distance, wall...)"></div>
        <button id="btnLog">Start log</button>
        <button id="btnCsv">Save CSV</button>
      </details>
    </div>
  </main>

  <script>
    (function () {
      var $ = function (id) { return document.getElementById(id); };
      var statusEl = $('status');
      var statusText = $('statusText');
      var cam = $('cam');
      var moveSeq = 0;

      function link(ok) {
        statusEl.className = 'status ' + (ok ? 'ok' : 'bad');
        statusText.textContent = ok ? 'Connected' : 'No signal';
      }

      // Heartbeat: while a drive button is held, the command is repeated every 200 ms.
      // The car stops by itself if the commands stop arriving (failsafe).
      var hbTimer = null;
      var hbBusy = false;
      var hbQs = '';
      function stopHB() {
        if (hbTimer) { clearInterval(hbTimer); hbTimer = null; }
      }
      function startHB(qs) {
        stopHB();
        hbQs = qs;
        hbTimer = setInterval(function () {
          if (hbBusy) return;
          hbBusy = true;
          fetch('/action?' + hbQs, { cache: 'no-store' })
            .then(function () { link(true); }, function () { link(false); })
            .then(function () { hbBusy = false; });
        }, 200);
      }

      // Commands are sent instantly. "Stop" is repeated once, unless a new move
      // started in the meantime, in case two requests arrive out of order.
      function send(qs) {
        var isStop = qs === 'go=stop';
        var isGo = qs.indexOf('go=') === 0;
        if (isGo && !isStop) { moveSeq++; startHB(qs); }
        if (isStop) stopHB();
        fetch('/action?' + qs, { cache: 'no-store' })
          .then(function () { link(true); }, function () { link(false); });
        if (isStop) {
          var mine = moveSeq;
          setTimeout(function () {
            if (moveSeq === mine) fetch('/action?go=stop', { cache: 'no-store' }).catch(function () {});
          }, 120);
        }
      }

      // Hold-to-drive buttons (touch and mouse)
      var pads = document.querySelectorAll('[data-go]');
      pads.forEach(function (b) {
        var go = b.getAttribute('data-go');
        function release() {
          if (b.classList.contains('on')) {
            b.classList.remove('on');
            send('go=stop');
          }
        }
        b.addEventListener('pointerdown', function (e) {
          e.preventDefault();
          b.setPointerCapture(e.pointerId);
          b.classList.add('on');
          send('go=' + go);
        });
        b.addEventListener('pointerup', release);
        b.addEventListener('pointercancel', release);
        b.addEventListener('contextmenu', function (e) { e.preventDefault(); });
      });
      $('stop').addEventListener('pointerdown', function (e) {
        e.preventDefault();
        send('go=stop');
      });

      // Keyboard control (by key position, so it works with any layout)
      var keys = {
        ArrowUp: 'forward', KeyW: 'forward',
        ArrowDown: 'backward', KeyS: 'backward',
        ArrowLeft: 'left', KeyA: 'left',
        ArrowRight: 'right', KeyD: 'right'
      };
      var held = null;
      function mark(go, on) {
        var b = document.querySelector('[data-go="' + go + '"]');
        if (b) b.classList.toggle('on', on);
      }
      window.addEventListener('keydown', function (e) {
        var tag = e.target && e.target.tagName;
        if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
        if (e.repeat) return;
        if (e.code === 'Space') {
          e.preventDefault();
          if (held) { mark(keys[held], false); held = null; }
          send('go=stop');
          return;
        }
        if (e.code === 'KeyL') { toggleLed(); return; }
        if (e.code === 'Equal' || e.code === 'NumpadAdd') { speedUp(); return; }
        if (e.code === 'Minus' || e.code === 'NumpadSubtract') { speedDown(); return; }
        var go = keys[e.code];
        if (!go) return;
        e.preventDefault();
        if (held) mark(keys[held], false);
        held = e.code;
        mark(go, true);
        send('go=' + go);
      });
      window.addEventListener('keyup', function (e) {
        if (e.code === held) {
          mark(keys[held], false);
          held = null;
          send('go=stop');
        }
      });

      // Stop the car if the page loses focus or goes to the background
      function halt() {
        held = null;
        pads.forEach(function (b) { b.classList.remove('on'); });
        send('go=stop');
      }
      window.addEventListener('blur', halt);
      document.addEventListener('visibilitychange', function () { if (document.hidden) halt(); });

      // Light
      var ledOn = false;
      function toggleLed() {
        ledOn = !ledOn;
        $('led').classList.toggle('on', ledOn);
        $('ledText').textContent = ledOn ? 'Light on' : 'Light off';
        send('led=' + (ledOn ? 'on' : 'off'));
      }
      $('led').addEventListener('click', toggleLed);

      // Speed: 3 levels (85, 170, 255), as in the Keyestudio documentation
      var speeds = [85, 170, 255];
      var level = 3;
      var bars = $('bars').children;
      function drawSpeed() {
        for (var i = 0; i < bars.length; i++) bars[i].classList.toggle('on', i < level);
      }
      function applySpeed() {
        drawSpeed();
        send('speed=' + speeds[level - 1]);
      }
      function speedUp() {
        level = Math.min(3, level + 1);
        applySpeed();
      }
      function speedDown() {
        level = Math.max(1, level - 1);
        applySpeed();
      }
      $('spPlus').addEventListener('click', speedUp);
      $('spMinus').addEventListener('click', speedDown);
      applySpeed();

      // ---------- Test panel: status polling, RTT, CSV log ----------
      var testEl = $('test');
      var pollTimer = null;
      var polling = false;
      var synced = false;
      var logOn = false;
      var rows = [];

      function noteText() {
        return String($('inNote').value || '').replace(/[,\r\n]/g, ' ');
      }

      function poll() {
        if (polling) return;
        polling = true;
        var t0 = performance.now();
        var ctl = new AbortController();
        var to = setTimeout(function () { ctl.abort(); }, 1500);
        fetch('/status', { cache: 'no-store', signal: ctl.signal })
          .then(function (r) { return r.json(); })
          .then(function (s) {
            clearTimeout(to);
            var rtt = performance.now() - t0;
            link(true);
            $('stats').textContent =
              'RTT ' + rtt.toFixed(0) + ' ms | RSSI ' + s.rssi + ' dBm | ' +
              s.fps.toFixed(1) + ' fps | ' + (s.flen / 1024).toFixed(1) + ' KB/frame | ' +
              s.res + ' q' + s.q + ' | TX ' + s.tx + ' | failsafe trips ' + s.trips +
              ' | last reset: ' + s.rst;
            if (!synced) {
              $('selRes').value = s.res;
              $('inQ').value = s.q;
              $('selTx').value = String(s.tx);
              $('chkFs').checked = s.fs === 1;
              synced = true;
            }
            if (logOn) {
              rows.push([new Date().toISOString(), rtt.toFixed(1), 1, s.rssi, s.fps, s.flen,
                s.res, s.q, s.tx, s.spd, s.fs, s.trips, s.heap, s.up, s.rst, noteText()].join(','));
            }
            polling = false;
          })
          .catch(function () {
            clearTimeout(to);
            link(false);
            $('stats').textContent = 'No response';
            if (logOn) {
              rows.push([new Date().toISOString(), '', 0, '', '', '', '', '', '', '', '', '', '', '', '', noteText()].join(','));
            }
            polling = false;
          });
      }

      testEl.addEventListener('toggle', function () {
        if (testEl.open) {
          synced = false;
          poll();
          pollTimer = setInterval(poll, 500);
        } else {
          clearInterval(pollTimer);
          pollTimer = null;
        }
      });

      $('btnApply').addEventListener('click', function () {
        var qs = 'res=' + $('selRes').value +
          '&q=' + encodeURIComponent($('inQ').value) +
          '&tx=' + $('selTx').value +
          '&failsafe=' + ($('chkFs').checked ? 'on' : 'off');
        fetch('/set?' + qs, { cache: 'no-store' }).then(poll, function () { link(false); });
      });

      $('btnLog').addEventListener('click', function () {
        logOn = !logOn;
        $('btnLog').textContent = logOn ? 'Stop log' : 'Start log';
        $('btnLog').classList.toggle('rec', logOn);
        if (logOn) rows = [];
      });

      $('btnCsv').addEventListener('click', function () {
        var head = 'time,rtt_ms,ok,rssi_dbm,fps,frame_bytes,res,jpeg_q,tx_dbm,speed,failsafe,trips,heap,uptime_ms,reset,note';
        var blob = new Blob([head + '\n' + rows.join('\n')], { type: 'text/csv' });
        var a = document.createElement('a');
        a.href = URL.createObjectURL(blob);
        a.download = 'log_' + Date.now() + '.csv';
        document.body.appendChild(a);
        a.click();
        a.remove();
      });

      // Video stream (port 81), reconnects on its own
      function startStream() {
        cam.src = location.protocol + '//' + location.hostname + ':81/stream?' + Date.now();
      }
      cam.onload = function () { link(true); };
      cam.onerror = function () {
        link(false);
        setTimeout(startStream, 2000);
      };
      startStream();
    })();
  </script>
</body>
</html>
)rawliteral";

static esp_err_t index_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, (const char *)INDEX_HTML, strlen(INDEX_HTML));
}

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  size_t jpg_len = 0;
  uint8_t *jpg_buf = NULL;
  char part_buf[64];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) {
    return res;
  }

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
    } else if (fb->format == PIXFORMAT_JPEG) {
      // Кадр уже у форматі JPEG: надсилаємо як є, для будь-якої роздільної здатності
      jpg_len = fb->len;
      jpg_buf = fb->buf;
    } else {
      bool ok = frame2jpg(fb, 80, &jpg_buf, &jpg_len);
      esp_camera_fb_return(fb);
      fb = NULL;
      if (!ok) {
        Serial.println("JPEG compression failed");
        res = ESP_FAIL;
      }
    }
    if (res == ESP_OK) {
      size_t hlen = snprintf(part_buf, sizeof(part_buf), _STREAM_PART, (unsigned int)jpg_len);
      res = httpd_resp_send_chunk(req, part_buf, hlen);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, (const char *)jpg_buf, jpg_len);
    }
    if (res == ESP_OK) {
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if (res == ESP_OK) {
      // Статистика: фактична кількість кадрів, надісланих клієнту за секунду
      lastFrameLen = jpg_len;
      unsigned long now = millis();
      lastFrameMs = now;
      statFrames++;
      if (now - statT0 >= 1000) {
        streamFps = statFrames * 1000.0f / (float)(now - statT0);
        statFrames = 0;
        statT0 = now;
      }
    }
    if (fb) {
      esp_camera_fb_return(fb);
      fb = NULL;
      jpg_buf = NULL;
    } else if (jpg_buf) {
      free(jpg_buf);
      jpg_buf = NULL;
    }
    if (res != ESP_OK) {
      break;
    }
  }
  return res;
}

// Обробка руху
static int curDir = 0;  // 0 стоп, 1 вперед, 2 назад, 3 вліво, 4 вправо
static const char *DIR_NAMES[] = { "Stop", "Forward", "Backward", "Left", "Right" };

static void handleGo(const char *dir) {
  int r = MOTOR_R_Speed;
  int l = MOTOR_L_Speed;
  int newDir = -1;
  if (strcmp(dir, "forward") == 0) newDir = 1;
  else if (strcmp(dir, "backward") == 0) newDir = 2;
  else if (strcmp(dir, "left") == 0) newDir = 3;
  else if (strcmp(dir, "right") == 0) newDir = 4;
  else if (strcmp(dir, "stop") == 0) newDir = 0;
  if (newDir < 0) return;

  if (newDir == 0) {
    stopMotors();
  } else {
    lastCmdMs = millis();  // спершу час, потім прапорець, щоб failsafe не спрацював завчасно
    moving = true;
    if (newDir == 1) setMotors(0, r, l, 0);       // вперед
    else if (newDir == 2) setMotors(r, 0, 0, l);  // назад
    else if (newDir == 3) setMotors(r, 0, l, 0);  // вліво (на місці)
    else setMotors(0, r, 0, l);                   // вправо (на місці)
  }
  if (newDir != curDir) {
    Serial.println(DIR_NAMES[newDir]);
    curDir = newDir;
  }
}

// Керування: go=..., led=..., speed=...
static esp_err_t action_handler(httpd_req_t *req) {
  char query[100];
  char val[16];
  int len = httpd_req_get_url_query_len(req) + 1;
  if (len > (int)sizeof(query)) {
    httpd_resp_send_404(req);
    return ESP_OK;
  }

  if (len > 1 && httpd_req_get_url_query_str(req, query, len) == ESP_OK) {
    if (httpd_query_key_value(query, "go", val, sizeof(val)) == ESP_OK) {
      handleGo(val);
    } else if (httpd_query_key_value(query, "led", val, sizeof(val)) == ESP_OK) {
      digitalWrite(LED_GPIO_NUM, strcmp(val, "on") == 0 ? HIGH : LOW);
    } else if (httpd_query_key_value(query, "speed", val, sizeof(val)) == ESP_OK) {
      // Лише 3 рівні: 85, 170, 255 (будь-яке значення округлюється до найближчого)
      int v = atoi(val);
      int snapped = (v <= 127) ? 85 : ((v <= 212) ? 170 : 255);
      MOTOR_R_Speed = snapped;
      MOTOR_L_Speed = snapped;
    }
  }

  httpd_resp_send(req, "", HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

// Налаштування експерименту: res=..., q=..., tx=..., failsafe=on|off
static esp_err_t set_handler(httpd_req_t *req) {
  char query[120];
  char val[16];
  int len = httpd_req_get_url_query_len(req) + 1;
  if (len <= 1 || len > (int)sizeof(query) || httpd_req_get_url_query_str(req, query, len) != ESP_OK) {
    httpd_resp_send_404(req);
    return ESP_OK;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s && httpd_query_key_value(query, "res", val, sizeof(val)) == ESP_OK) {
    for (int i = 0; i <= resMaxIdx; i++) {
      if (strcmp(val, RES_OPTS[i].name) == 0) {
        s->set_framesize(s, RES_OPTS[i].fs);
        resIdx = i;
        break;
      }
    }
  }
  if (s && httpd_query_key_value(query, "q", val, sizeof(val)) == ESP_OK) {
    int q = atoi(val);
    if (q < 10) q = 10;
    if (q > 40) q = 40;
    s->set_quality(s, q);
    jpegQuality = q;
  }
  if (httpd_query_key_value(query, "tx", val, sizeof(val)) == ESP_OK) {
    applyTxPower(atoi(val));
  }
  if (httpd_query_key_value(query, "failsafe", val, sizeof(val)) == ESP_OK) {
    failsafeOn = (strcmp(val, "off") != 0);
  }

  httpd_resp_send(req, "", HTTPD_RESP_USE_STRLEN);
  return ESP_OK;
}

// Стан у форматі JSON
static esp_err_t status_handler(httpd_req_t *req) {
  int rssi = 0;
  int clients = 0;
  wifi_sta_list_t sta_list;
  memset(&sta_list, 0, sizeof(sta_list));
  if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
    clients = sta_list.num;
    if (clients > 0) rssi = sta_list.sta[0].rssi;  // RSSI першого підключеного клієнта
  }

  float fps = streamFps;
  if (millis() - lastFrameMs > 2000) fps = 0;  // потік не йде

  char buf[420];
  snprintf(buf, sizeof(buf),
           "{\"up\":%lu,\"rst\":\"%s\",\"heap\":%u,\"rssi\":%d,\"cl\":%d,\"ch\":%d,\"tx\":%d,"
           "\"res\":\"%s\",\"q\":%d,\"fps\":%.1f,\"flen\":%lu,\"spd\":%d,\"fs\":%d,\"trips\":%lu}",
           (unsigned long)millis(), resetReasonStr(), (unsigned int)ESP.getFreeHeap(), rssi, clients,
           WIFI_CHANNEL, txDbm, RES_OPTS[resIdx].name, jpegQuality, (double)fps,
           (unsigned long)lastFrameLen, MOTOR_R_Speed, failsafeOn ? 1 : 0, (unsigned long)failsafeTrips);

  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;
  config.stack_size = 6144;
  config.lru_purge_enable = true;  // звільняти найстаріші з'єднання, коли їх забагато

  httpd_uri_t index_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_handler,
    .user_ctx = NULL
  };
  httpd_uri_t cmd_uri = {
    .uri = "/action",
    .method = HTTP_GET,
    .handler = action_handler,
    .user_ctx = NULL
  };
  httpd_uri_t set_uri = {
    .uri = "/set",
    .method = HTTP_GET,
    .handler = set_handler,
    .user_ctx = NULL
  };
  httpd_uri_t status_uri = {
    .uri = "/status",
    .method = HTTP_GET,
    .handler = status_handler,
    .user_ctx = NULL
  };
  httpd_uri_t stream_uri = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = stream_handler,
    .user_ctx = NULL
  };
  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &index_uri);
    httpd_register_uri_handler(camera_httpd, &cmd_uri);
    httpd_register_uri_handler(camera_httpd, &set_uri);
    httpd_register_uri_handler(camera_httpd, &status_uri);
  }
  config.server_port += 1;
  config.ctrl_port += 1;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
  }
}
