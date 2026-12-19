#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <BleMouse.h>

#define DEBUG_SERIAL 1

#if DEBUG_SERIAL
  #define LOG(x) Serial.println(x)
#else
  #define LOG(x)
#endif

Adafruit_MPU6050 mpu;
BleMouse bleMouse("GyroGlove", "DIY", 100);
bool mpuOK = false;

// ---------- Pins ----------
const int SDA_PIN   = 6;
const int SCL_PIN   = 7;
const int BTN_WRITE = 3;   // Switch 1
const int BTN_MODE  = 4;   // Switch 2

// ---------- Settings ----------
float biasX = 0, biasY = 0, biasZ = 0;
const float SENS_H = 18.0;     // left-right speed
const float SENS_V = 18.0;     // up-down speed
const float DEADZONE = 0.06;

#define AXIS_HORIZ  gz         // +x ki taraf jhukao = right, -x = left
#define AXIS_VERT   gx         // +z ki taraf jhukao = up, -z = down
const int DIR_H = -1;
const int DIR_V = -1;

// ---------- State ----------
bool gameMode = true;          // true = GAME, false = WRITE
bool writing = false;

// ---------- Button debounce ----------
struct Btn {
  int pin;
  bool lastRaw = false;
  bool stable = false;
  unsigned long lastChange = 0;
};
Btn bWrite{BTN_WRITE};
Btn bMode{BTN_MODE};

bool updateBtn(Btn &b, bool &released) {
  bool raw = (digitalRead(b.pin) == LOW);
  released = false;
  bool pressedEvent = false;
  if (raw != b.lastRaw) { b.lastChange = millis(); b.lastRaw = raw; }
  if (millis() - b.lastChange > 25 && raw != b.stable) {
    b.stable = raw;
    if (raw) pressedEvent = true;
    else released = true;
  }
  return pressedEvent;
}

// Calibration: haath hil raha ho to khud dobara try karta hai
void calibrate() {
  sensors_event_t a, g, t;
  for (int attempt = 0; attempt < 5; attempt++) {
    for (int i = 0; i < 50; i++) { mpu.getEvent(&a, &g, &t); delay(10); }  // purane samples fenko

    float sx = 0, sy = 0, sz = 0;
    float minX = 99, maxX = -99, minY = 99, maxY = -99, minZ = 99, maxZ = -99;
    const int N = 200;
    for (int i = 0; i < N; i++) {
      mpu.getEvent(&a, &g, &t);
      float x = g.gyro.x, y = g.gyro.y, z = g.gyro.z;
      sx += x; sy += y; sz += z;
      if (x < minX) minX = x; if (x > maxX) maxX = x;
      if (y < minY) minY = y; if (y > maxY) maxY = y;
      if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
      delay(10);
    }
    biasX = sx / N; biasY = sy / N; biasZ = sz / N;

    bool still = (maxX - minX < 0.08) && (maxY - minY < 0.08) && (maxZ - minZ < 0.08);
    if (still) break;   // haath still tha, calibration sahi
  }
  LOG("Calibration done");
}

void releaseIfWriting(bool connected) {
  if (writing) { if (connected) bleMouse.release(MOUSE_LEFT); writing = false; }
}

void setup() {
#if DEBUG_SERIAL
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
#endif

  pinMode(BTN_WRITE, INPUT_PULLUP);
  pinMode(BTN_MODE, INPUT_PULLUP);

  bleMouse.begin();

  Wire.begin(SDA_PIN, SCL_PIN);
  mpuOK = mpu.begin();
  if (mpuOK) {
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    delay(3000);        // sensor garam hone do, glove table par still rakho
    calibrate();
  }
}

unsigned long modeHoldStart = 0;
bool modeLongDone = false;

void loop() {
  if (!mpuOK) { delay(500); return; }

  bool connected = bleMouse.isConnected();
  if (!connected && writing) writing = false;

  // ---------- Switch 2: mode / calibrate ----------
  bool relM;
  bool pressM = updateBtn(bMode, relM);
  if (pressM) { modeHoldStart = millis(); modeLongDone = false; }

  if (bMode.stable && !modeLongDone && millis() - modeHoldStart > 2000) {
    modeLongDone = true;               // 2 sec dabao = calibrate
    releaseIfWriting(connected);
    calibrate();
  }
  if (relM && !modeLongDone) {         // chhoti press = GAME <-> WRITE
    releaseIfWriting(connected);
    gameMode = !gameMode;
    LOG(gameMode ? "Mode: GAME" : "Mode: WRITE");
  }

  // ---------- Switch 1: click / write ----------
  bool relW;
  bool pressW = updateBtn(bWrite, relW);
  if (pressW && connected) {
    if (gameMode) {
      bleMouse.click(MOUSE_LEFT);
    } else {
      writing = !writing;
      if (writing) bleMouse.press(MOUSE_LEFT);
      else         bleMouse.release(MOUSE_LEFT);
    }
  }

  // ---------- Gyro ----------
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  float gx = g.gyro.x - biasX;
  float gy = g.gyro.y - biasY;
  float gz = g.gyro.z - biasZ;

  // Auto drift correction
  float mag = fabs(gx) + fabs(gy) + fabs(gz);
  if (mag < 0.12) {
    biasX += gx * 0.01;
    biasY += gy * 0.01;
    biasZ += gz * 0.01;
  }

  if (connected && (gameMode || writing)) {
    float h = AXIS_HORIZ;
    float v = AXIS_VERT;
    if (fabs(h) < DEADZONE) h = 0;
    if (fabs(v) < DEADZONE) v = 0;

    int dx = (int)(DIR_H * h * SENS_H);
    int dy = (int)(DIR_V * v * SENS_V);
    if (dx || dy) bleMouse.move(dx, dy);
  }
  delay(10);
}
