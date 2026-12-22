/*
  Car Logic - hospital delivery car (Freenove 4WD, ESP32-WROVER, OV2640).

  How to use
    Power on        : all LEDs blink white, nothing moves, the line sensor is not used.
    Remote 0        : beep, white chase = ready (only 0 starts the car).
    Remote 1/2/3    : circle / square / triangle. The car follows the line (blue) and checks every door.
    Remote POWER    : drive straight on to the end of the line (doors ignored), turn 180, stop ready.
    Door  (1 1 1)   : stop, camera turns right (up to 10 s), then left (up to 10 s), model on.
                      target >= 80% = found (green + beep, wait). Not found = red + buzz, go on.
    End   (1 0 1)   : back up a little, turn 180, keep searching the other way.
    Obstacle < 20cm : stop, flashing red + beeps, go on when the path is clear.
    New shape while driving / at a door: 2 white flashes + beep, search for the new shape.
    After finding   : any shape button first checks this door again, then drives on if it is not here.

  Dashboard (no video): join the car's own WiFi (name and password from secrets.h), open http://192.168.4.1
  Serial Monitor: 115200 baud shows the same log.

  Software design (FreeRTOS)
    core 1: drive  (prio 3) state machine, PID line following, motors, servo, line sensor (only I2C user)
            ir     (prio 2) decodes the Sony remote from marks timed by an interrupt
            sonar  (prio 2) triggers the ultrasonic sensor, echo timed by an interrupt
            led    (prio 1) LED patterns         buzzer (prio 1) sounds from a queue
    core 0: ai     (prio 1) camera + shape model, only while the drive task asks for it (at doors)
            web    (prio 1) WiFi dashboard (WiFi driver also runs on core 0)
    Between tasks: command queue (remote/web -> drive), sound queue, task notification (LED flash),
                   mutex (Serial), spinlocks (model result, log, last button).
*/
#include <MediRun_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "secrets.h"
#include "car_types.h"
#include "web_page.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "driver/gpio.h"
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Freenove_WS2812_Lib_for_ESP32.h>

// ============================================================ settings to tune
// motors (0..4095)
#define BASE_SPEED        1000   // forward speed on the line (slow)
#define TURN_LEFT         2000   // turning 180 in place: left side forward ...
#define TURN_RIGHT        2000   // ... right side backward. If the car circles instead of spinning, raise the side that stands still
#define TURN_KICK_PCT      150   // short stronger start (percent) so both sides start turning together
#define TURN_KICK_MS       150
#define TURN_BRAKE_MS       40   // short opposite pulse at the end so it stops on the line
#define CURVE_SLOW         120   // in curves the car slows down by this much per unit of error (keeps the middle sensor on the line)
#define BACK_SPEED        1300   // backing up
#define MOTOR_MIN        -1800   // limits for the PID output per side
#define MOTOR_MAX         3000
#define TRIM_LEFT_PCT      100   // if the car drifts to one side on a straight line, lower the stronger side (e.g. 95)
#define TRIM_RIGHT_PCT     100

// PID line following. error: 0 = line under the middle, -1/-3 = line to the left, +1/+3 = right, +-5 = lost
#define KP               350.0f  // power per unit of error. Too much = sharp swinging, too little = leaves the line in curves
#define KI                50.0f  // fixes a steady drift (e.g. one side weaker)
#define KD                20.0f  // damps the swinging
#define SMALL_ERR          1.0f  // error for 1 1 0 / 0 1 1
#define BIG_ERR            3.0f  // error for 1 0 0 / 0 0 1
#define LOST_ERR           5.0f  // error for 0 0 0 (line lost)
#define STEER_STEP      4000     // steering may change at most this much per loop (10 ms). 4000 = no limit
#define I_LIMIT            1.0f  // limit of the integral (error x seconds)
#define D_FILTER           0.3f  // 0..1, smoothing of the derivative (the sensors only give steps)
#define LOOP_MS             10   // control loop period

// markers and line ends
#define DOOR_READS           1   // 1 1 1 read this many loops in a row = door (react at once: the bar is thin)
#define END_READS            2   // 1 0 1 read this many loops in a row = end marker
#define END_STRAIGHT_MS    300   // 1 0 1 counts only if the car was not in a sharp turn during this time

#define REARM_MS           250   // after a marker, it must see the normal line this long before the next one counts
#define LOST_GRACE_MS       80   // 0 0 0 shorter than this: keep driving (the line only slipped between the sensors)
#define SEARCH_MS          250   // 0 0 0 longer: stop, turn in place this long toward the side the line was seen last,
                                 // then 2x this long to the other side. Line found = go on. Not found = end of the line
#define TURN_MIN_MS        400   // 180 turn: ignore the middle sensor this long (it is still near the line end)
#define TURN_MAX_MS       8000   // 180 turn: give up after this long

// door check
#define DOOR_BACK_MS       125   // after stopping at a door, reverse this long so the shapes are in the picture
#define BAR_WAIT_MS        800   // after a door, markers count again once the bar was crossed, or after this long on the line
#define CONFIRM_SCORE    0.80f   // score that counts as "this is the shape"
#define SIDE_WAIT_MS     10000   // longest look at each side (counted from when the camera starts turning)
#define SETTLE_MS          800   // "wrong shape" pictures count only after the camera stood still this long
#define WRONG_SHOW_MS     1500   // red after a wrong door
#define FOUND_SHOW_MS     3000   // green after finding, then white chase (listening)

// obstacle
#define OBSTACLE_CM         20   // stop when closer than this
#define CLEAR_CM            25   // path is clear when farther than this ...
#define CLEAR_MS           500   // ... for this long

// servo 1 (camera). Wherever it is at power-on counts as forward (90). Bigger angle = LEFT.
#define SERVO_CENTER        90
#define SIDE_ANGLE          90   // right = 0, left = 180
#define SERVO_STEP_DEG       2   // slow: 2 degrees every 45 ms
#define SERVO_STEP_MS       45

// measured on this car
#define MOTOR_DIR_LEFT      -1
#define MOTOR_DIR_RIGHT     -1

// Sony remote (SIRC)
#define IR_0         0x0320C     // measured on this remote
#define IR_1         0x03200
#define IR_2         0x03201
#define IR_3         0x03202
#define IR_POWER     0x02215
#define IR_REPEAT_MS     300     // the same code again within this time = same press

// pins and chips
#define PIN_IR           0
#define PIN_BUZZER       2
#define PIN_LEDS        32
#define PIN_TRIG        12
#define PIN_ECHO        15
#define PIN_SDA         13
#define PIN_SCL         14
#define PCA_ADDR      0x5F       // motors + servos
#define PCF_ADDR      0x20       // line sensor
#define BUZZER_CH        4       // LEDC channel 4: the camera clock uses channel/timer 0
#define LED_COUNT       12

// WiFi dashboard
// AP_SSID and AP_PASS come from secrets.h (copy secrets.example.h)

// ============================================================ shared data
const char* SHAPE[3] = {"circle", "square", "triangle"};
const char* STATE_NAME[] = {"waiting for 0", "ready", "searching", "door", "found", "wrong", "going to the end",
                            "obstacle", "turning 180"};
const char* LED_NAME[] = {"off", "blinking white", "white chase", "blue", "green", "red", "flashing red"};
int labelOf[3] = {-1, -1, -1};   // model label index of each shape
int labelNothing = -1;

QueueHandle_t cmdQueue, soundQueue;
SemaphoreHandle_t serialMutex;
TaskHandle_t ledTaskHandle;
portMUX_TYPE aiMux  = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

volatile CarState carState = ST_WAIT0;
volatile LedMode ledMode = LED_BLINK_WHITE;
volatile int target = -1;           // 0 circle, 1 square, 2 triangle
volatile int lineBits = -1;         // -1 = not read yet
volatile int sonarCm = -1;          // -1 = nothing ahead
volatile int nearCount = 0;         // sonar readings in a row under OBSTACLE_CM
volatile int servoAngle = SERVO_CENTER;
volatile bool aiOn = false;
volatile bool turned = false;       // true after an odd number of 180 turns
bool camOk = false;

AiResult aiLast = {};               // guarded by aiMux
const char* aiDecision = "-";
char lastButton[32] = "-";          // guarded by logMux

// ============================================================ log (Serial + last 20 lines for the dashboard)
#define LOG_N   20
#define LOG_LEN 80
char logLines[LOG_N][LOG_LEN];
int logHead = 0, logCount = 0;

void logf(const char* fmt, ...) {
  char msg[64], line[LOG_LEN];
  va_list a; va_start(a, fmt); vsnprintf(msg, sizeof msg, fmt, a); va_end(a);
  for (char* p = msg; *p; p++) if (*p == '"' || *p == '\\') *p = '\'';   // keeps the JSON valid
  uint32_t ms = millis();
  snprintf(line, sizeof line, "%4lu.%lu %s", (unsigned long)(ms / 1000), (unsigned long)(ms / 100 % 10), msg);
  portENTER_CRITICAL(&logMux);
  memcpy(logLines[logHead], line, LOG_LEN);
  logHead = (logHead + 1) % LOG_N;
  if (logCount < LOG_N) logCount++;
  portEXIT_CRITICAL(&logMux);
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  Serial.println(line);
  xSemaphoreGive(serialMutex);
}

void setState(CarState s) { carState = s; }
void setLed(LedMode m) { ledMode = m; }
void ledFlashTwice() { xTaskNotifyGive(ledTaskHandle); }
void sound(Sound s) { uint8_t v = s; xQueueSend(soundQueue, &v, 0); }
void sendCmd(Cmd c) { uint8_t v = c; xQueueSend(cmdQueue, &v, 0); }

void setButton(const char* name, uint32_t code) {
  char b[32];
  if (code) snprintf(b, sizeof b, "%s (0x%05lX)", name, (unsigned long)code);
  else snprintf(b, sizeof b, "%s", name);
  portENTER_CRITICAL(&logMux); memcpy(lastButton, b, sizeof b); portEXIT_CRITICAL(&logMux);
}

// ============================================================ buzzer task
void tone2(int hz, int ms) { ledcWriteTone(PIN_BUZZER, hz); vTaskDelay(pdMS_TO_TICKS(ms)); ledcWriteTone(PIN_BUZZER, 0); }
void waitMs(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

void buzzerTask(void*) {
  uint8_t s;
  for (;;) {
    xQueueReceive(soundQueue, &s, portMAX_DELAY);
    switch (s) {
      case SND_READY:      tone2(1500, 100); waitMs(60); tone2(2500, 150); break;
      case SND_NEW_TARGET: tone2(2500, 120); break;
      case SND_FOUND:      tone2(1500, 150); tone2(2000, 150); tone2(2600, 350); break;
      case SND_WRONG:      tone2(400, 500); break;
      case SND_OBSTACLE:   tone2(3000, 80); waitMs(60); tone2(3000, 80); break;
      case SND_HOME:       tone2(2500, 120); waitMs(60); tone2(1500, 200); break;
    }
  }
}

// ============================================================ LED task
Freenove_ESP32_WS2812 leds(LED_COUNT, PIN_LEDS, 0, TYPE_GRB);

void ledFill(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < LED_COUNT; i++) leds.setLedColorData(i, r, g, b);
  leds.show();
}

void ledTask(void*) {
  leds.begin();
  leds.setBrightness(40);
  uint32_t k = 0;
  for (;;) {
    if (ulTaskNotifyTake(pdTRUE, 0))                       // 2 white flashes = new target accepted
      for (int i = 0; i < 2; i++) { ledFill(255, 255, 255); waitMs(150); ledFill(0, 0, 0); waitMs(150); }
    k++;
    switch (ledMode) {
      case LED_BLINK_WHITE: if ((k / 25) % 2) ledFill(255, 255, 255); else ledFill(0, 0, 0); break;
      case LED_CHASE_WHITE: {
        int pos = (k / 4) % LED_COUNT;
        for (int i = 0; i < LED_COUNT; i++) { uint8_t v = (i == pos) ? 255 : 15; leds.setLedColorData(i, v, v, v); }
        leds.show();
        break;
      }
      case LED_BLUE:        ledFill(0, 0, 255); break;
      case LED_GREEN:       ledFill(0, 255, 0); break;
      case LED_RED:         ledFill(255, 0, 0); break;
      case LED_RED_FLASH:   if ((k / 10) % 2) ledFill(255, 0, 0); else ledFill(0, 0, 0); break;
      default:              ledFill(0, 0, 0);
    }
    waitMs(20);
  }
}

// ============================================================ ultrasonic (echo timed by interrupt)
volatile uint32_t echoRise = 0, echoUs = 0, echoCount = 0;

void IRAM_ATTR echoIsr() {
  uint32_t now = micros();
  if (gpio_get_level((gpio_num_t)PIN_ECHO)) echoRise = now;
  else if (echoRise) { echoUs = now - echoRise; echoRise = 0; echoCount++; }
}

void sonarTask(void*) {
  for (;;) {
    uint32_t before = echoCount;
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
    waitMs(60);                                             // echo comes within 30 ms; also keeps echoes apart
    int cm = -1;
    if (echoCount != before && echoUs < 25000) { cm = echoUs / 58; if (cm < 2) cm = -1; }   // < 2 cm = glitch
    sonarCm = cm;
    if (cm >= 0 && cm < OBSTACLE_CM) { if (nearCount < 100) nearCount++; }
    else nearCount = 0;
  }
}

// ============================================================ IR remote (marks timed by interrupt)
#define IR_MAX_MARKS 48
volatile uint16_t irMarks[IR_MAX_MARKS];
volatile int irCount = 0;
volatile uint32_t irLowStart = 0, irLastEdge = 0;
portMUX_TYPE irMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR irIsr() {                                   // the receiver pulls the pin LOW during a mark
  uint32_t now = micros();
  irLastEdge = now;
  if (gpio_get_level((gpio_num_t)PIN_IR) == 0) { irLowStart = now; return; }
  if (!irLowStart) return;
  uint32_t mark = now - irLowStart;
  irLowStart = 0;
  portENTER_CRITICAL_ISR(&irMux);
  if (irCount < IR_MAX_MARKS) irMarks[irCount++] = mark > 65535 ? 65535 : mark;
  portEXIT_CRITICAL_ISR(&irMux);
}

uint32_t sonyDecode(const uint16_t* m, int n) {           // 0 = not a Sony frame
  int s = 0;
  while (s < n && (m[s] < 1900 || m[s] > 2900)) s++;       // 2400 us start mark
  int bits = n - s - 1;
  if (s >= n || (bits != 12 && bits != 15 && bits != 20)) return 0;
  uint32_t v = 0;
  for (int b = 0; b < bits; b++) if (m[s + 1 + b] > 900) v |= 1UL << b;   // LSB first, long mark = 1
  return v;
}

void irTask(void*) {
  uint16_t m[IR_MAX_MARKS];
  uint32_t lastCode = 0, lastMs = 0;
  for (;;) {
    waitMs(5);
    if (irCount == 0 || micros() - irLastEdge < 10000) continue;    // wait until the frame is over
    portENTER_CRITICAL(&irMux);
    int n = irCount;
    for (int i = 0; i < n; i++) m[i] = irMarks[i];
    irCount = 0;
    portEXIT_CRITICAL(&irMux);
    uint32_t code = sonyDecode(m, n);
    if (!code) continue;
    uint32_t now = millis();
    bool repeat = (code == lastCode && now - lastMs < IR_REPEAT_MS);
    lastCode = code; lastMs = now;
    if (repeat) continue;                                  // held button: one press
    const char* name = "unused";
    switch (code) {
      case IR_0:     name = "0";     sendCmd(CMD_START);  break;
      case IR_1:     name = "1";     sendCmd(CMD_SHAPE1); break;
      case IR_2:     name = "2";     sendCmd(CMD_SHAPE2); break;
      case IR_3:     name = "3";     sendCmd(CMD_SHAPE3); break;
      case IR_POWER: name = "POWER"; sendCmd(CMD_POWER);  break;
    }
    setButton(name, code);
    logf("remote: %s (0x%05lX)", name, (unsigned long)code);
  }
}

// ============================================================ camera + model task (core 0)
uint8_t* rgbBuf;                                            // 320x240x3, then shrunk in place to 96x96x3

bool cameraStart(int xclkHz) {                              // same settings as the training pictures
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 4;  c.pin_d1 = 5;  c.pin_d2 = 18; c.pin_d3 = 19;
  c.pin_d4 = 36; c.pin_d5 = 39; c.pin_d6 = 34; c.pin_d7 = 35;
  c.pin_xclk = 21; c.pin_pclk = 22; c.pin_vsync = 25; c.pin_href = 23;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = xclkHz;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QVGA;
  c.jpeg_quality = 12;
  c.fb_count = 2;
  c.grab_mode = CAMERA_GRAB_LATEST;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  if (esp_camera_init(&c) != ESP_OK) { esp_camera_deinit(); return false; }
  sensor_t* s = esp_camera_sensor_get();
  s->set_hmirror(s, 1); s->set_vflip(s, 1);
  s->set_exposure_ctrl(s, 1); s->set_aec2(s, 1); s->set_ae_level(s, 0);
  s->set_gain_ctrl(s, 1);
  s->set_whitebal(s, 1); s->set_awb_gain(s, 1); s->set_wb_mode(s, 0);
  s->set_brightness(s, 0); s->set_contrast(s, 0); s->set_saturation(s, 0);
  s->set_lenc(s, 1); s->set_bpc(s, 1); s->set_wpc(s, 1); s->set_raw_gma(s, 1); s->set_dcw(s, 1);
  return true;
}

static int aiGetData(size_t offset, size_t length, float* out) {
  size_t p = offset * 3;
  for (size_t i = 0; i < length; i++, p += 3)
    out[i] = (rgbBuf[p + 2] << 16) + (rgbBuf[p + 1] << 8) + rgbBuf[p];   // camera gives BGR
  return 0;
}

AiResult aiGet() { portENTER_CRITICAL(&aiMux); AiResult r = aiLast; portEXIT_CRITICAL(&aiMux); return r; }

void aiTask(void*) {
  for (;;) {
    if (!aiOn) { ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)); continue; }   // sleeps until a door
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) { esp_camera_fb_return(fb); fb = esp_camera_fb_get(); }      // drop the old frame, take a fresh one
    if (!fb) { waitMs(20); continue; }
    uint32_t shotMs = millis();
    int w = fb->width, h = fb->height;
    bool ok = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, rgbBuf);
    esp_camera_fb_return(fb);
    if (!ok) continue;
    ei::image::processing::crop_and_interpolate_rgb888(rgbBuf, w, h, rgbBuf,
        EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT);           // = "Fit shortest axis"
    ei::signal_t sig;
    sig.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    sig.get_data = &aiGetData;
    ei_impulse_result_t r = {0};
    if (run_classifier(&sig, &r, false) != EI_IMPULSE_OK) continue;
    AiResult a;
    for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) a.score[i] = r.classification[i].value;
    a.ms = r.timing.classification;
    a.frameMs = shotMs;
    portENTER_CRITICAL(&aiMux); a.seq = aiLast.seq + 1; aiLast = a; portEXIT_CRITICAL(&aiMux);
  }
}
TaskHandle_t aiTaskHandle;

// ============================================================ PCA9685: motors and servo (drive task only)
void pcaReg(uint8_t reg, uint8_t v) { Wire.beginTransmission(PCA_ADDR); Wire.write(reg); Wire.write(v); Wire.endTransmission(); }

void pcaPwm(uint8_t ch, uint16_t on, uint16_t off) {
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(0x06 + 4 * ch);
  Wire.write(on & 0xFF); Wire.write(on >> 8); Wire.write(off & 0xFF); Wire.write(off >> 8);
  Wire.endTransmission();
}

bool pcaInit() {                                            // 50 Hz, all channels off (servo 2 stays off forever)
  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() != 0) return false;
  pcaReg(0x00, 0x10); pcaReg(0xFE, 121); pcaReg(0x00, 0x20); delay(2); pcaReg(0x00, 0xA0);
  pcaReg(0x01, 0x04);
  for (uint8_t ch = 0; ch < 16; ch++) pcaPwm(ch, 0, 4096);
  return true;
}

void motorOne(uint8_t a, uint8_t b, int s) {
  if (s > 0)      { pcaPwm(a, 0, s);    pcaPwm(b, 0, 4096); }
  else if (s < 0) { pcaPwm(a, 0, 4096); pcaPwm(b, 0, -s); }
  else            { pcaPwm(a, 0, 4096); pcaPwm(b, 0, 4096); }
}

int curLeft = 99999, curRight = 99999;
void motors(int left, int right) {                          // + = forward. Writes only a side that changed
  left  = constrain(left  * TRIM_LEFT_PCT  / 100, -4095, 4095);
  right = constrain(right * TRIM_RIGHT_PCT / 100, -4095, 4095);
  if (left != curLeft)   { curLeft = left;   motorOne(15, 14, left * MOTOR_DIR_LEFT);   motorOne(9, 8, left * MOTOR_DIR_LEFT); }
  if (right != curRight) { curRight = right; motorOne(12, 13, right * MOTOR_DIR_RIGHT); motorOne(10, 11, right * MOTOR_DIR_RIGHT); }
}
void stopCar() { motors(0, 0); }

void servoSet(int a) {                                      // servo 1 = channel 0
  a = constrain(a, 0, 180);
  pcaPwm(0, 0, 102 + (512 - 102) * a / 180);
  servoAngle = a;
}

void servoSlow(int to) {                                    // no flash writes: flash + camera reset the ESP32
  servoSet(servoAngle);
  while (servoAngle != to) {
    int d = to - servoAngle;
    servoSet(servoAngle + (d > 0 ? min(d, SERVO_STEP_DEG) : max(d, -SERVO_STEP_DEG)));
    waitMs(SERVO_STEP_MS);
  }
}

int readLine() {                                            // bits 1 = left, 2 = middle, 4 = right (1 = black), -1 = error
  Wire.beginTransmission(PCF_ADDR); Wire.write(0xFF);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom(PCF_ADDR, 1) != 1) return -1;
  int v = Wire.read() & 0x07;
  lineBits = v;
  return v;
}

// ============================================================ PID line following
float pidI = 0, pidD = 0, pidLastE = 0, pidU = 0;
int lastSide = 1;                                           // side where the line was last off-center: -1 left, 1 right

void pidReset() { pidI = 0; pidD = 0; pidLastE = 0; pidU = 0; }

float lineError(int t) {
  switch (t) {
    case 2: return 0;                                       // 0 1 0
    case 3: return -SMALL_ERR;                                      // 1 1 0  line a bit left
    case 1: return -BIG_ERR;                                      // 1 0 0  line far left
    case 6: return SMALL_ERR;                                       // 0 1 1
    case 4: return BIG_ERR;                                       // 0 0 1
    case 0: return LOST_ERR * lastSide;                         // lost: turn toward where it was last seen
    default: return 0;                                      // 1 1 1 / 1 0 1 markers: straight
  }
}

void pidStep(float e, float dt) {
  pidI = constrain(pidI + e * dt, -I_LIMIT, I_LIMIT);
  pidD += D_FILTER * ((e - pidLastE) / dt - pidD);
  pidLastE = e;
  float want = KP * e + KI * pidI + KD * pidD;              // u < 0: turn left
  pidU += constrain(want - pidU, -STEER_STEP, STEER_STEP);  // move toward it in small steps
  float u = pidU;
  float base = BASE_SPEED - CURVE_SLOW * fabsf(e);           // slower in curves
  motors(constrain((int)(base + u), MOTOR_MIN, MOTOR_MAX),
         constrain((int)(base - u), MOTOR_MIN, MOTOR_MAX));
}

// ============================================================ moves
void backUp(int ms) { motors(-BACK_SPEED, -BACK_SPEED); waitMs(ms); stopCar(); waitMs(100); }

// turn in place: dir 1 = right (left side forward), -1 = left. Stops early when any sensor sees black.
bool spinLook(int dir, int ms) {
  motors(dir * TURN_LEFT, -dir * TURN_RIGHT);
  uint32_t s = millis();
  bool found = false;
  while (millis() - s < (uint32_t)ms) {
    waitMs(5);
    int t = readLine();
    if (t > 0) { found = true; break; }
  }
  motors(-dir * TURN_LEFT, dir * TURN_RIGHT); waitMs(TURN_BRAKE_MS);   // brake
  stopCar();
  return found;
}

// line lost: look a little to both sides in place before deciding it is the end
bool searchNear() {
  logf("line lost - looking around");
  waitMs(100);
  int first = lastSide < 0 ? -1 : 1;
  if (spinLook(first, SEARCH_MS)) return true;
  if (spinLook(-first, 2 * SEARCH_MS)) return true;
  return false;
}

void turn180() {                                            // left forward, right backward; stop when the middle finds the line again
  setState(ST_TURN);
  logf("turning 180");
  stopCar(); waitMs(200);                                   // fully stopped first
  uint32_t s = millis();
  motors(TURN_LEFT * TURN_KICK_PCT / 100, -TURN_RIGHT * TURN_KICK_PCT / 100);   // left forward, right backward = in place
  waitMs(TURN_KICK_MS);
  motors(TURN_LEFT, -TURN_RIGHT);
  bool leftLine = false;
  for (;;) {
    waitMs(5);
    int t = readLine();
    uint32_t el = millis() - s;
    if (t >= 0 && !(t & 2)) leftLine = true;
    if (el >= TURN_MIN_MS && leftLine && t >= 0 && (t & 2)) break;
    if (el >= TURN_MAX_MS) { logf("turn: line not found"); break; }
  }
  motors(-TURN_LEFT, TURN_RIGHT); waitMs(TURN_BRAKE_MS);    // brake
  stopCar();
  turned = !turned;
  waitMs(150);
}

void obstaclePause() {                                      // stop, keep goal and progress, go on when clear
  CarState was = carState; LedMode ledWas = ledMode;
  stopCar();
  setState(ST_OBSTACLE); setLed(LED_RED_FLASH);
  logf("obstacle at %d cm", (int)sonarCm);
  uint32_t beepAt = 0, clearSince = 0;
  for (;;) {
    if (millis() - beepAt >= 1000) { sound(SND_OBSTACLE); beepAt = millis(); }
    int cm = sonarCm;
    if (cm < 0 || cm > CLEAR_CM) { if (!clearSince) clearSince = millis(); else if (millis() - clearSince >= CLEAR_MS) break; }
    else clearSince = 0;
    waitMs(20);
  }
  nearCount = 0;
  logf("path clear");
  setState(was); setLed(ledWas);
}

void newTarget(int s) {
  target = s;
  ledFlashTwice(); sound(SND_NEW_TARGET);
  logf("target: %s (button %d)", SHAPE[s], s + 1);
}

// ============================================================ door check
uint32_t doorStartMs;

int bestLabel(const AiResult& r) {
  int b = 0;
  for (int i = 1; i < EI_CLASSIFIER_LABEL_COUNT; i++) if (r.score[i] > r.score[b]) b = i;
  return b;
}

// turn the camera to one side and look; pictures are checked while it turns too
SideEnd lookSide(int angle, const char* side) {
  logf("looking %s for the %s", side, SHAPE[target]);
  uint32_t start = millis(), stepAt = 0;
  uint32_t stillSince = (servoAngle == angle) ? start : 0;
  uint32_t seq = aiGet().seq;
  int other = 0;                                            // pictures in a row sure of another label
  while (millis() - start < SIDE_WAIT_MS) {
    uint8_t c;
    while (xQueueReceive(cmdQueue, &c, 0)) {
      if (c == CMD_POWER) { sound(SND_HOME); logf("POWER: stop checking, drive to the end"); return SIDE_HOME; }
      if (c >= CMD_SHAPE1 && c <= CMD_SHAPE3) { newTarget(c - CMD_SHAPE1); other = 0; }
    }
    if (servoAngle != angle && millis() - stepAt >= SERVO_STEP_MS) {
      stepAt = millis();
      int d = angle - servoAngle;
      servoSet(servoAngle + (d > 0 ? min(d, SERVO_STEP_DEG) : max(d, -SERVO_STEP_DEG)));
      if (servoAngle == angle) stillSince = millis();
    }
    AiResult r = aiGet();
    if (r.seq != seq) {
      seq = r.seq;
      if (r.frameMs >= doorStartMs) {                       // ignore a picture from before this door
        int best = bestLabel(r);
        float tScore = r.score[labelOf[target]];
        logf("%s: %s %d%%, %s %d%%", side, ei_classifier_inferencing_categories[best], (int)(r.score[best] * 100),
             SHAPE[target], (int)(tScore * 100));
        if (tScore >= CONFIRM_SCORE) { aiDecision = "found"; return SIDE_FOUND; }
        bool still = stillSince && r.frameMs >= stillSince + SETTLE_MS;
        if (still && r.score[best] >= CONFIRM_SCORE) {     // sure it is something else
          if (++other >= 2) { aiDecision = (best == labelNothing) ? "nothing" : "wrong"; return SIDE_NOT; }
        } else other = 0;
      }
    }
    waitMs(10);
  }
  aiDecision = "nothing";
  return SIDE_NOT;
}

DoorEnd doorCheck(bool backFirst) {          // backFirst: just stopped on the bar, back up first
  stopCar();
  setState(ST_DOOR);
  logf("door: looking for the %s", SHAPE[target]);
  if (backFirst) backUp(DOOR_BACK_MS);                      // the car stops past the bar: back up so the shapes fit
  waitMs(200);                                              // let the car stand still
  doorStartMs = millis();
  aiDecision = "-";
  aiOn = true; xTaskNotifyGive(aiTaskHandle);
  SideEnd r = lookSide(SERVO_CENTER - SIDE_ANGLE, "right");
  if (r == SIDE_NOT) r = lookSide(SERVO_CENTER + SIDE_ANGLE, "left");
  aiOn = false;
  if (r == SIDE_FOUND) { setState(ST_FOUND); setLed(LED_GREEN); sound(SND_FOUND); logf("FOUND the %s", SHAPE[target]); }
  servoSlow(SERVO_CENTER);
  if (r == SIDE_FOUND) return DOOR_FOUND;
  if (r == SIDE_HOME) return DOOR_HOME;
  setState(ST_WRONG); setLed(LED_RED); sound(SND_WRONG);
  logf("the %s is not here - going on", SHAPE[target]);
  waitMs(WRONG_SHOW_MS);
  return DOOR_NOT;
}

// ============================================================ drive along the line
void runLook(bool toEnd) { setState(toEnd ? ST_HOME : ST_SEARCH); setLed(LED_BLUE); }

// toEnd = false: search doors for the target. toEnd = true: POWER, drive to the end, ignore doors.
// behindBar = true: the car backed up before a door bar; that bar must not count again.
RunEnd runLine(bool toEnd, bool behindBar) {
  runLook(toEnd);
  pidReset();
  bool armed = false;                                       // markers count only after normal line for REARM_MS
  uint32_t normalSince = millis(), lostSince = 0, lastUs = micros(), barSince = millis();
  int markPrev = -1, markReads = 0;
  uint32_t sharpAt = 0;                                     // last time the car was in a sharp turn or lost the line
  for (;;) {
    waitMs(LOOP_MS);

    uint8_t c;                                              // remote / web while driving
    while (xQueueReceive(cmdQueue, &c, 0)) {
      if (c >= CMD_SHAPE1 && c <= CMD_SHAPE3) { newTarget(c - CMD_SHAPE1); toEnd = false; runLook(false); }
      else if (c == CMD_POWER && !toEnd) { toEnd = true; sound(SND_HOME); logf("POWER: drive to the end of the line"); runLook(true); }
    }

    if (nearCount >= 2) {                                   // obstacle: wait, then go on forward
      obstaclePause();
      pidReset(); lastUs = micros(); lostSince = 0; normalSince = millis();
    }

    int t = readLine();
    if (t < 0) { stopCar(); continue; }
    uint32_t now = micros();
    float dt = (now - lastUs) / 1e6f;
    lastUs = now;
    if (dt <= 0 || dt > 0.1f) dt = LOOP_MS / 1000.0f;

    bool marker = (t == 7 || t == 5);
    markReads = marker ? (t == markPrev ? markReads + 1 : 1) : 0;
    markPrev = t;
    if (marker) { normalSince = millis(); behindBar = false; }       // crossing the bar we backed away from
    if (behindBar && millis() - barSince >= BAR_WAIT_MS) behindBar = false;
    if (!marker && t != 0 && !armed && !behindBar && millis() - normalSince >= REARM_MS) armed = true;

    if (t == 0 || t == 1 || t == 4) sharpAt = millis();
    bool doorHit = armed && t == 7 && markReads >= DOOR_READS;
    bool endHit  = armed && t == 5 && markReads >= END_READS && millis() - sharpAt >= END_STRAIGHT_MS;

    if (doorHit || endHit) {
      if (doorHit) {                                        // 1 1 1 door
        if (toEnd) logf("door ignored");
        else {
          stopCar();
          DoorEnd d = doorCheck(true);
          if (d == DOOR_FOUND) return RUN_FOUND;
          if (d == DOOR_HOME) toEnd = true;
          behindBar = true; barSince = millis();
        }
      } else {                                              // 1 0 1 end marker
        stopCar();
        logf("END: 1 0 1 marker");
        waitMs(150);
        turn180();
        if (toEnd) return RUN_HOME;
      }
      runLook(toEnd);
      armed = false; normalSince = millis(); markReads = 0; lostSince = 0;
      pidReset(); lastUs = micros();
      continue;
    }

    float e = lineError(t);
    if (t == 0) {                                           // 0 0 0 line lost
      if (!lostSince) lostSince = millis();
      if (millis() - lostSince >= LOST_GRACE_MS) {
        stopCar();
        if (searchNear()) {                                 // the line was just beside the sensors: go on
          lostSince = 0; pidReset(); lastUs = micros();
          continue;
        }
        logf("END: no line on either side");
        turn180();
        if (toEnd) return RUN_HOME;
        runLook(false);
        armed = false; normalSince = millis(); markReads = 0; lostSince = 0;
        pidReset(); lastUs = micros();
        continue;
      }
    } else {
      lostSince = 0;
      if (!marker && e != 0) lastSide = (e < 0) ? -1 : 1;
    }
    pidStep(e, dt);
  }
}

// ============================================================ drive task: the car's behaviour
void driveTask(void*) {
  setState(ST_WAIT0); setLed(LED_BLINK_WHITE);
  logf("press 0 on the remote to start");
  uint8_t c;
  for (;;) {                                                // idle: only 0 starts the car
    xQueueReceive(cmdQueue, &c, portMAX_DELAY);
    if (c == CMD_START) break;
    logf("press 0 first");
  }
  sound(SND_READY);
  int t = readLine();
  logf("ready. line %d %d %d, distance %d cm", t & 1, (t >> 1) & 1, (t >> 2) & 1, (int)sonarCm);

  bool atFound = false;                                     // standing at the door where the target was found
  for (;;) {
    stopCar();
    if (atFound) {
      setState(ST_FOUND); setLed(LED_GREEN);
      if (!xQueueReceive(cmdQueue, &c, pdMS_TO_TICKS(FOUND_SHOW_MS))) {
        setLed(LED_CHASE_WHITE);
        xQueueReceive(cmdQueue, &c, portMAX_DELAY);
      }
    } else {
      setState(ST_READY); setLed(LED_CHASE_WHITE);
      xQueueReceive(cmdQueue, &c, portMAX_DELAY);
    }
    if (c == CMD_START) continue;                           // already started

    RunEnd r;
    if (c == CMD_POWER) {
      sound(SND_HOME); logf("POWER: drive to the end of the line");
      r = runLine(true, atFound);
    } else {
      newTarget(c - CMD_SHAPE1);
      if (atFound) {                                        // check this door first
        logf("checking this door again");
        DoorEnd d = doorCheck(false);                      // the car is already backed up here
        if (d == DOOR_FOUND) continue;
        r = runLine(d == DOOR_HOME, true);
      } else r = runLine(false, false);
    }
    atFound = (r == RUN_FOUND);
    if (r == RUN_HOME) { sound(SND_HOME); logf("at the end: ready"); }
  }
}

// ============================================================ web dashboard task (core 0)
WebServer server(80);
char json[3400];
int jsonLen;

void jsonAdd(const char* fmt, ...) {
  if (jsonLen >= (int)sizeof json - 1) return;
  va_list a; va_start(a, fmt);
  int n = vsnprintf(json + jsonLen, sizeof json - jsonLen, fmt, a);
  va_end(a);
  jsonLen = min(jsonLen + max(n, 0), (int)sizeof json - 1);
}

void handleStatus() {
  AiResult a = aiGet();
  char logs[LOG_N][LOG_LEN], btn[32];
  int head, count;
  portENTER_CRITICAL(&logMux);
  memcpy(logs, logLines, sizeof logs); head = logHead; count = logCount; memcpy(btn, lastButton, sizeof btn);
  portEXIT_CRITICAL(&logMux);

  int lb = lineBits, cm = sonarCm, tg = target;
  char line[8] = "-", dist[8] = "clear";
  if (lb >= 0) snprintf(line, sizeof line, "%d %d %d", lb & 1, (lb >> 1) & 1, (lb >> 2) & 1);
  if (cm >= 0) snprintf(dist, sizeof dist, "%d", cm);

  jsonLen = 0;
  jsonAdd("{\"state\":\"%s\",\"target\":\"%s\",\"line\":\"%s\",\"cm\":\"%s\",\"servo\":%d,\"model\":\"%s\","
          "\"dir\":\"%s\",\"button\":\"%s\",\"led\":\"%s\",\"heap\":\"%u KB\",\"ai_ms\":%d,\"decision\":\"%s\",\"scores\":{",
          STATE_NAME[carState], tg >= 0 ? SHAPE[tg] : "-", line, dist, (int)servoAngle, aiOn ? "on" : "off",
          turned ? "turned back" : "as started", btn, LED_NAME[ledMode], (unsigned)(ESP.getFreeHeap() / 1024),
          a.ms, aiDecision);
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++)
    jsonAdd("%s\"%s\":%.3f", i ? "," : "", ei_classifier_inferencing_categories[i], a.score[i]);
  jsonAdd("},\"log\":[");
  for (int k = 0; k < count; k++) jsonAdd("%s\"%s\"", k ? "," : "", logs[(head - count + k + LOG_N) % LOG_N]);
  jsonAdd("]}");
  server.send(200, "application/json", json);
}

void handleCmd() {
  String b = server.arg("b");
  if      (b == "start") { setButton("web 0", 0);     sendCmd(CMD_START); }
  else if (b == "1")     { setButton("web 1", 0);     sendCmd(CMD_SHAPE1); }
  else if (b == "2")     { setButton("web 2", 0);     sendCmd(CMD_SHAPE2); }
  else if (b == "3")     { setButton("web 3", 0);     sendCmd(CMD_SHAPE3); }
  else if (b == "home")  { setButton("web POWER", 0); sendCmd(CMD_POWER); }
  server.send(200, "text/plain", "ok");
}

void webTask(void*) {
  server.on("/", []() { server.send(200, "text/html", WEB_PAGE); });
  server.on("/status", handleStatus);
  server.on("/cmd", handleCmd);
  server.begin();
  for (;;) { server.handleClient(); waitMs(5); }
}

// ============================================================ setup
void setup() {
  Serial.begin(115200);
  serialMutex = xSemaphoreCreateMutex();
  cmdQueue = xQueueCreate(8, sizeof(uint8_t));
  soundQueue = xQueueCreate(8, sizeof(uint8_t));

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  bool pcaOk = pcaInit();                                   // motors stopped, servos off (servo 1 is not moved)

  ledcAttachChannel(PIN_BUZZER, 2000, 10, BUZZER_CH);
  ledcWriteTone(PIN_BUZZER, 0);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

  camOk = cameraStart(20000000) || cameraStart(10000000);
  rgbBuf = (uint8_t*)ps_malloc(320 * 240 * 3);
  for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
    const char* l = ei_classifier_inferencing_categories[i];
    char name[16]; int n = 0;                               // labels may have spaces ("Circle ")
    for (const char* p = l; *p && n < 15; p++) if (*p != ' ') name[n++] = *p;
    name[n] = 0;
    for (int s = 0; s < 3; s++) if (!strcasecmp(name, SHAPE[s])) labelOf[s] = i;
    if (!strcasecmp(name, "nothing")) labelNothing = i;
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 2);

  pinMode(PIN_IR, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), irIsr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoIsr, CHANGE);

  xTaskCreatePinnedToCore(buzzerTask, "buzzer", 2048, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(ledTask,    "led",    3072, NULL, 1, &ledTaskHandle, 1);
  xTaskCreatePinnedToCore(sonarTask,  "sonar",  2048, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(irTask,     "ir",     4096, NULL, 2, NULL, 1);
  bool modelOk = camOk && rgbBuf && labelOf[0] >= 0 && labelOf[1] >= 0 && labelOf[2] >= 0;
  if (modelOk) xTaskCreatePinnedToCore(aiTask, "ai", 16384, NULL, 1, &aiTaskHandle, 0);
  xTaskCreatePinnedToCore(webTask,    "web",    8192, NULL, 1, NULL, 0);

  logf("camera %s, motor chip %s, model %s, WiFi %s", camOk ? "OK" : "FAILED", pcaOk ? "OK" : "NOT FOUND",
       modelOk ? "OK" : "NOT READY", apOk ? AP_SSID " 192.168.4.1" : "FAILED");
  logf("free RAM %u KB, free PSRAM %u KB", (unsigned)(ESP.getFreeHeap() / 1024), (unsigned)(ESP.getFreePsram() / 1024));

  if (modelOk) xTaskCreatePinnedToCore(driveTask, "drive", 6144, NULL, 3, NULL, 1);
  else logf("ERROR: not ready (picture memory %s, labels %d %d %d) - the car will not drive",
            rgbBuf ? "OK" : "NONE", labelOf[0], labelOf[1], labelOf[2]);
}

void loop() { vTaskDelete(NULL); }                          // everything runs in tasks
