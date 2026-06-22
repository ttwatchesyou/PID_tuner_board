#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#define MQTT_MAX_PACKET_SIZE 512
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <time.h>

// ====================== Config ======================
const char* mqtt_server = "0d495914d04845f5914e55fd3e65c6e4.s1.eu.hivemq.cloud";
const int   mqtt_port   = 8883;
const char* mqtt_user   = "ttwatchesyou";
const char* mqtt_pass   = "Greenpig001";
const char* ssid        = "TRC-Teacher";
const char* password    = "RayongTC2022";

// ====================== Pins ======================
#define PWM_PIN 26
#define DIR_PIN 25
#define ENC_A   18
#define ENC_B   19

// ====================== Mechanical constants ======================
const float PPR = 500.0f;
const float WHEEL_DIAMETER = 0.008f; // 8 mm = 0.008 m
const float PULSES_PER_METER = PPR / (PI * WHEEL_DIAMETER);
const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER;


// [แก้] RPM <-> encoder: (pulses/dt) / PPR * 60
// จาก encoder ticks ใน dt วินาที → RPM = (delta_ticks / PPR) / dt * 60
// ใช้แทน rpmToMps/mpsToRpm ใน PID loop mode v (ยังคงไว้สำหรับ telemetry mode p เท่านั้น)
inline float ticksToRpm(long delta_ticks, float dt) {
  return (delta_ticks / PPR) / dt * 60.0f;
}

const float POSITION_TOLERANCE = 0.002f; // 2 mm

// ====================== Motor spec / safety limits ======================
const float MOTOR_RATED_RPM  = 200.0f;
const float MAX_COMMAND_RPM  = MOTOR_RATED_RPM; // 4240 RPM

// ยังคงไว้ใช้ใน telemetry mode p (แสดง vel เป็น m/s)
inline double rpmToMps(double rpm) {
  return rpm * WHEEL_CIRCUMFERENCE / 60.0;
}
inline double mpsToRpm(double mps) {
  return mps * 60.0 / WHEEL_CIRCUMFERENCE;
}

// ====================== Forward declarations ======================
void IRAM_ATTR readEncoder();
void syncTime();
void setup_wifi();
void tryReconnect();
void callback(char* topic, byte* payload, unsigned int length);

// ====================== Kalman Filter ======================
class KalmanFilter {
  private:
    //  q  = process noise  (ยิ่งสูง → เชื่อ measurement มากขึ้น → ตอบสนองเร็วขึ้น)
    //  r  = measurement noise (ยิ่งสูง → กรองแรงขึ้น, smooth กว่า)
    //  ตั้งค่าใหม่: กรองแรงขึ้น ลด noise จาก encoder แต่ยังตามทันการเปลี่ยนแปลง
    float q = 0.005f;  // ลดลง (เดิม 0.01) → เชื่อ model มากขึ้น
    float r = 2.0f;    // เพิ่มขึ้น (เดิม 0.5) → กรองแรงขึ้น ลด noise เยอะขึ้น
    float p = 1.0f, x = 0.0f, k;
  public:
    float update(float measurement) {
      p += q;
      k = p / (p + r);
      x += k * (measurement - x);
      p = (1 - k) * p;
      return x;
    }
};
KalmanFilter kf;

// ====================== Globals ======================
volatile long encoderCount = 0;
long lastEncoderCount = 0;
unsigned long lastTime = 0;
unsigned long lastCmdTime = 0;
unsigned long lastReconnectAttempt = 0;
const unsigned long RECONNECT_INTERVAL_MS = 5000;

char ctrlMode = 'v';

// [แก้] target_value หน่วยภายใน:
//   mode=v → RPM  (รับจาก MQTT เป็น RPM แล้ว clamp ไว้เลย ไม่แปลงเป็น m/s อีกต่อไป)
//   mode=p → เมตร (ไม่เปลี่ยน)
// เหตุผล: PID loop mode v เปรียบ current_rpm vs target_rpm ตรงๆ
//   kp=1 → error 100 RPM → pwm=100 ซึ่งอ่านออกสัญชาตญาณทันที
//   (เดิม kp=20 ก็แค่ชดเชยสเกล m/s ที่เล็กมาก ไม่ใช่ค่า kp จริง)
double target_value = 0;

// [แก้] เก็บความเร็วปัจจุบันเป็น RPM (เดิมเป็น m/s)
double current_rpm_filtered = 0;
double current_pos = 0; // เมตร (ไม่เปลี่ยน)

// PID — ค่าเริ่มต้นปรับให้เหมาะกับหน่วย RPM
// kp=1.0 หมายถึง error 100 RPM → pwm=100 (เหมาะสม ไม่ต้องใช้ค่าสูงอีกต่อไป)
double kp = 1.0, ki = 0.1, kd = 0.01;
double integral = 0, last_error = 0;
const double INTEGRAL_LIMIT = 200.0;

bool motorStoppedAtTarget = false;

WiFiClientSecure espClient;
PubSubClient client(espClient);

// ====================== Encoder ISR ======================
void IRAM_ATTR readEncoder() {
  if (digitalRead(ENC_B) == HIGH) encoderCount--;
  else encoderCount++;
}

// ====================== NTP ======================
void syncTime() {
  configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
}

// ====================== WiFi ======================
void setup_wifi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nConnected! IP: " + WiFi.localIP().toString());
}

void tryReconnect() {
  unsigned long now = millis();
  if (now - lastReconnectAttempt < RECONNECT_INTERVAL_MS) return;
  lastReconnectAttempt = now;

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi หลุด กำลังลองเชื่อมต่อใหม่...");
    WiFi.disconnect(); WiFi.begin(ssid, password); return;
  }

  Serial.print("Connecting MQTT...");
  String clientId = "ESP32_Motor_" + String((uint32_t)ESP.getEfuseMac(), HEX);
  if (client.connect(clientId.c_str(), mqtt_user, mqtt_pass)) {
    Serial.println("connected");
    client.subscribe("cmd/target");
    client.subscribe("cmd/pid");
    syncTime();
  } else {
    Serial.print("failed, rc="); Serial.print(client.state());
    Serial.print(" wifi="); Serial.println(WiFi.status());
  }
}

// ====================== MQTT Callback ======================
void callback(char* topic, byte* payload, unsigned int length) {
  if (length > 200) return;

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, payload, length);
  if (err) { Serial.print("JSON parse failed: "); Serial.println(err.c_str()); return; }

  String t = String(topic);

  if (t == "cmd/target") {
    const char* modeStr = doc["mode"] | "v";
    double value = doc["value"] | 0.0;
    char newMode = (modeStr[0] == 'p') ? 'p' : 'v';

    double newTargetInternal;
    if (newMode == 'v') {
      // [แก้] เก็บเป็น RPM โดยตรง ไม่แปลงเป็น m/s แล้ว
      double rpmClamped = constrain(value, -MAX_COMMAND_RPM, MAX_COMMAND_RPM);
      if (rpmClamped != value) {
        Serial.printf("คำเตือน: RPM ที่สั่ง (%.1f) เกินลิมิต ปรับเหลือ %.1f\n", value, rpmClamped);
      }
      newTargetInternal = rpmClamped; // ← RPM ตรงๆ
    } else {
      newTargetInternal = value; // เมตร (ไม่เปลี่ยน)
    }

    if (newMode != ctrlMode || newTargetInternal != target_value) {
      integral = 0; last_error = 0; motorStoppedAtTarget = false;
    }

    ctrlMode     = newMode;
    target_value = newTargetInternal;
    lastCmdTime  = millis();

    if (ctrlMode == 'v') {
      Serial.printf("New target: mode=v %.1f RPM\n", target_value);
    } else {
      Serial.printf("New target: mode=p %.3f m\n", target_value);
    }
  }
  else if (t == "cmd/pid") {
    if (doc["kp"].is<double>()) kp = doc["kp"];
    if (doc["ki"].is<double>()) ki = doc["ki"];
    if (doc["kd"].is<double>()) kd = doc["kd"];
    integral = 0;
    Serial.printf("New PID: kp=%.3f ki=%.3f kd=%.3f\n", kp, ki, kd);
  }
}

// ====================== Setup ======================
void setup() {
  Serial.begin(115200);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), readEncoder, RISING);

  ledcSetup(0, 20000, 8);
  ledcAttachPin(PWM_PIN, 0);

  setup_wifi();
  syncTime();
  espClient.setInsecure();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
  client.setSocketTimeout(5);
  client.setKeepAlive(15);

  lastTime    = millis();
  lastCmdTime = millis();
}

// ====================== Main loop ======================
void loop() {
  if (!client.connected()) tryReconnect();
  client.loop();

  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0f;

  if (dt >= 0.05f) {
    // --- อ่าน encoder ---
    noInterrupts();
    long countSnapshot = encoderCount;
    interrupts();

    long deltaCount = countSnapshot - lastEncoderCount;

    // [แก้] คำนวณความเร็วเป็น RPM โดยตรง (ไม่ผ่าน m/s อีกต่อไป)
    float current_rpm_raw = ticksToRpm(deltaCount, dt);
    current_rpm_filtered  = kf.update(current_rpm_raw);

    // ตำแหน่งยังเป็นเมตรเหมือนเดิม (mode p ใช้)
    current_pos = countSnapshot / PULSES_PER_METER;

    bool mqttDisconnected = !client.connected();

    double error = 0;
    int pwm = 0;

    if (mqttDisconnected) {
      integral = 0; last_error = 0; pwm = 0;
    }
    else if (ctrlMode == 'v') {
      // [แก้] PID ทำงานเป็น RPM ตลอด: error = RPM - RPM
      // kp=1 → error 100 RPM → output=100 PWM  ←  อ่านออกทันทีโดยไม่ต้องแปลงสเกล
      error = target_value - current_rpm_filtered;

      integral += error * dt;
      integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
      double derivative = (error - last_error) / dt;
      double output = (kp * error) + (ki * integral) + (kd * derivative);

      pwm = constrain((int)output, -255, 255);
      last_error = error;
    }
    else {
      // mode p ไม่เปลี่ยน (ยังเป็น เมตร)
      error = target_value - current_pos;

      if (fabs(error) <= POSITION_TOLERANCE) {
        motorStoppedAtTarget = true;
        integral = 0; last_error = 0; pwm = 0;
      } else {
        motorStoppedAtTarget = false;
        integral += error * dt;
        integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        double derivative = (error - last_error) / dt;
        double output = (kp * error) + (ki * integral) + (kd * derivative);
        pwm = constrain((int)output, -255, 255);
        last_error = error;
      }
    }

    // --- ขับมอเตอร์ ---
    // [เพิ่ม] Deadband: pwm ต่ำกว่า 5 → 0 (ยืมจากไฟล์ STM32 setMotor())
    // ป้องกันกระแสรั่วไหลเล็กน้อยทำให้มอเตอร์สั่นแทนที่จะหยุด
    if (abs(pwm) < 5) pwm = 0;

    digitalWrite(DIR_PIN, (pwm >= 0) ? HIGH : LOW);
    ledcWrite(0, abs(pwm));

    // --- Telemetry ---
    // mode v: ส่ง vel/target เป็น RPM (ตรงกับหน่วยที่รับเข้ามา และ PID ทำงานอยู่)
    // mode p: vel เป็น m/s (ดูความเร็วขณะเข้าหาตำแหน่ง), target เป็น เมตร
    JsonDocument outDoc;
    outDoc["pos"] = current_pos;
    if (ctrlMode == 'v') {
      outDoc["vel"]    = current_rpm_filtered; // RPM
      outDoc["target"] = target_value;         // RPM
    } else {
      outDoc["vel"]    = rpmToMps(current_rpm_filtered); // m/s ดูง่ายขณะวิ่งเข้า position
      outDoc["target"] = target_value;                   // เมตร
    }
    outDoc["mode"]     = String(ctrlMode);
    outDoc["pwm"]      = pwm;
    outDoc["atTarget"] = motorStoppedAtTarget;

    char payload[256];
    size_t len = serializeJson(outDoc, payload, sizeof(payload));
    client.publish("telemetry/data", payload, len);

    lastEncoderCount = countSnapshot;
    lastTime = now;
  }
}