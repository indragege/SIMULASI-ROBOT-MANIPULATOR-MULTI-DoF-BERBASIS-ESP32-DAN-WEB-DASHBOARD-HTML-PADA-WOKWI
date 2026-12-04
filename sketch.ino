/*
 * Praktikum IoT - Bab 8: Simulasi Robot Manipulator 3-DoF Spasial + Gripper
 * Mikrokontroler : ESP32 DevKit V1 (Wokwi Simulator)
 * Protokol       : MQTT (broker.hivemq.com) + Web Dashboard (HTML/MQTT.js)
 * Fitur          : 4x Motor Servo (Smooth Movement), Push Button Home Lokal,
 *                  Limit Switch Safety Stop, Forward Kinematics (X, Y, Z),
 *                  dan Telemetri Dua Arah Real-Time.
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <ESP32Servo.h>
#include <math.h>

// ==========================================
// 1. KONFIGURASI JARINGAN & MQTT BROKER
// ==========================================
const char* ssid        = "Wokwi-GUEST";
const char* password    = "";
const char* mqtt_server = "broker.hivemq.com";
const int   mqtt_port   = 1883;

// Ubah DEVICE_ID jika diperlukan (misalnya tambahkan NIM) agar unik di broker publik
const String DEVICE_ID  = "301230005";

WiFiClient espClient;
PubSubClient client(espClient);

// ==========================================
// 2. PEMETAAN PIN GPIO ESP32 & OBJEK SERVO
// ==========================================
Servo servoBase;       // Joint 1: Rotasi horizontal sumbu z0 (theta 1)
Servo servoShoulder;   // Joint 2: Elevasi lengan atas sumbu z1 (theta 2)
Servo servoElbow;      // Joint 3: Tekukan lengan bawah sumbu z2 (theta 3)
Servo servoGripper;    // End-Effector: Penjepit objek

const int pinBase        = 13;  // PWM Aman
const int pinShoulder    = 14;  // PWM Aman
const int pinElbow       = 27;  // PWM Aman
const int pinGripper     = 26;  // PWM Aman
const int pinBtnHome     = 32;  // Push Button Lokal (INPUT_PULLUP, aktif LOW)
const int pinLimitSwitch = 33;  // Limit Switch / Slide Switch (INPUT_PULLUP, aktif LOW)
const int pinLedAlarm    = 25;  // LED Merah Indikator Bahaya Limit Switch
const int pinLedStatus   = 2;   // LED Built-in ESP32 Indikator Koneksi MQTT

// ==========================================
// 3. PARAMETER KINEMATIKA LENGAN (CM)
// ==========================================
const float L1 = 10.0;  // Tinggi alas (Base) ke sendi Shoulder (cm)
const float L2 = 12.0;  // Panjang segmen lengan atas (Shoulder ke Elbow) (cm)
const float L3 = 10.0;  // Panjang segmen lengan bawah (Elbow ke End-Effector) (cm)

// ==========================================
// 4. VARIABEL STATUS SUDUT & SMOOTH MOVEMENT
// ==========================================
int currBase     = 90, targetBase     = 90;
int currShoulder = 90, targetShoulder = 90;
int currElbow    = 90, targetElbow    = 90;
int currGripper  = 45, targetGripper  = 45;

unsigned long lastMoveMillis      = 0;
unsigned long lastTelemetryMillis = 0;
unsigned long lastBtnMillis       = 0;

const unsigned long MOVE_INTERVAL_MS      = 15;   // 15 ms per 1 derajat (halus)
const unsigned long TELEMETRY_INTERVAL_MS = 400;  // Kirim telemetri setiap 400 ms saat bergerak
const unsigned long DEBOUNCE_MS           = 250;

bool limitTriggered     = false;
bool lastLimitState     = false;
bool telemetryDirty     = true;
String currentMode      = "IDLE";

// ==========================================
// 5. STATE MACHINE UNTUK PRESET BERURUTAN
// ==========================================
struct PresetStep {
  int base;
  int shoulder;
  int elbow;
  int gripper;
};

PresetStep activeSequence[4];
int seqLength = 0;
int seqIndex  = -1;

// ==========================================
// 6. FUNGSI KALKULASI FORWARD KINEMATICS (X, Y, Z)
// ==========================================
void computeForwardKinematics(float &x, float &y, float &z) {
  // Konversi derajat ke radian (posisi netral 90 deg = lurus vertikal/tengah)
  float t1 = radians(currBase - 90.0);
  float t2 = radians(currShoulder);
  float t3 = radians(currElbow - 90.0);

  // Proyeksi jangkauan horizontal planar (r) dan elevasi vertikal (z)
  float r = L2 * cos(t2) + L3 * cos(t2 + t3);
  x = r * cos(t1);
  y = r * sin(t1);
  z = L1 + L2 * sin(t2) + L3 * sin(t2 + t3);
}

// ==========================================
// 7. PUBLIKASI TELEMETRI KE WEB DASHBOARD
// ==========================================
void publishTelemetry() {
  if (!client.connected()) return;

  float x, y, z;
  computeForwardKinematics(x, y, z);

  String payload = "{";
  payload += "\"base\":" + String(currBase) + ",";
  payload += "\"shoulder\":" + String(currShoulder) + ",";
  payload += "\"elbow\":" + String(currElbow) + ",";
  payload += "\"gripper\":" + String(currGripper) + ",";
  payload += "\"limit\":" + String(limitTriggered ? "true" : "false") + ",";
  payload += "\"mode\":\"" + currentMode + "\",";
  payload += "\"x\":" + String(x, 1) + ",";
  payload += "\"y\":" + String(y, 1) + ",";
  payload += "\"z\":" + String(z, 1);
  payload += "}";

  String telTopic = "praktikum/" + DEVICE_ID + "/telemetry";
  client.publish(telTopic.c_str(), payload.c_str());

  String limTopic = "praktikum/" + DEVICE_ID + "/status/limit";
  client.publish(limTopic.c_str(), limitTriggered ? "LIMIT_REACHED" : "NORMAL");
}

// ==========================================
// 8. MEMULAI PRESET SEQUENCE BERURUTAN
// ==========================================
void startPreset(const String &presetName) {
  if (limitTriggered) {
    Serial.println("[SAFETY] Preset ditolak: Limit Switch sedang aktif!");
    return;
  }

  if (presetName == "home") {
    currentMode = "PRESET: HOME";
    activeSequence[0].base = 90; activeSequence[0].shoulder = 90;
    activeSequence[0].elbow = 90; activeSequence[0].gripper = 45;
    seqLength = 1;
  } else if (presetName == "pick") {
    currentMode = "PRESET: PICK";
    // Urutan: Buka gripper & arahkan base -> Turunkan lengan -> Jepit objek
    activeSequence[0].base = 45; activeSequence[0].shoulder = 90;
    activeSequence[0].elbow = 90; activeSequence[0].gripper = 90;
    activeSequence[1].base = 45; activeSequence[1].shoulder = 135;
    activeSequence[1].elbow = 60; activeSequence[1].gripper = 90;
    activeSequence[2].base = 45; activeSequence[2].shoulder = 135;
    activeSequence[2].elbow = 60; activeSequence[2].gripper = 20;
    seqLength = 3;
  } else if (presetName == "place") {
    currentMode = "PRESET: PLACE";
    // Urutan: Angkat objek -> Putar base ke tujuan -> Turunkan -> Lepas objek
    activeSequence[0].base = currBase; activeSequence[0].shoulder = 90;
    activeSequence[0].elbow = 90; activeSequence[0].gripper = currGripper;
    activeSequence[1].base = 140; activeSequence[1].shoulder = 80;
    activeSequence[1].elbow = 110; activeSequence[1].gripper = currGripper;
    activeSequence[2].base = 140; activeSequence[2].shoulder = 80;
    activeSequence[2].elbow = 110; activeSequence[2].gripper = 150;
    seqLength = 3;
  } else {
    return;
  }

  seqIndex = 0;
  targetBase     = activeSequence[0].base;
  targetShoulder = activeSequence[0].shoulder;
  targetElbow    = activeSequence[0].elbow;
  targetGripper  = activeSequence[0].gripper;
  telemetryDirty = true;

  Serial.println("[PRESET] Menjalankan: " + currentMode);
}

// ==========================================
// 9. KONEKSI WI-FI & CALLBACK MQTT
// ==========================================
void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Menghubungkan ke Wi-Fi: ");
  Serial.println(ssid);

  WiFi.begin(ssid, password, 6);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi Terhubung!");
  Serial.print("Alamat IP: ");
  Serial.println(WiFi.localIP());
}

void callback(char* topic, byte* payload, unsigned int length) {
  String topikStr = String(topic);
  String pesanStr = "";
  for (unsigned int i = 0; i < length; i++) {
    pesanStr += (char)payload[i];
  }
  pesanStr.trim();

  Serial.print("[MQTT RX] Topik: ");
  Serial.print(topikStr);
  Serial.print(" | Pesan: ");
  Serial.println(pesanStr);

  // Jika Limit Switch aktif, tolak semua perintah gerakan demi keselamatan mekanis
  if (limitTriggered) {
    Serial.println("[SAFETY] Perintah diabaikan karena Limit Switch AKTIF!");
    publishTelemetry();
    return;
  }

  if (topikStr.endsWith("/preset")) {
    startPreset(pesanStr);
    return;
  }

  // Perintah manual membatalkan preset sequence yang sedang berjalan
  seqIndex = -1;
  int sudut = constrain(pesanStr.toInt(), 0, 180);
  currentMode = "MANUAL";

  if (topikStr.endsWith("/base")) {
    targetBase = sudut;
  } else if (topikStr.endsWith("/shoulder")) {
    targetShoulder = sudut;
  } else if (topikStr.endsWith("/elbow")) {
    targetElbow = sudut;
  } else if (topikStr.endsWith("/gripper")) {
    targetGripper = sudut;
  }
  telemetryDirty = true;
}

void reconnect() {
  while (!client.connected()) {
    digitalWrite(pinLedStatus, LOW);
    Serial.print("Menghubungkan ke MQTT Broker...");

    String clientId = "ESP32Arm-" + String(random(0xffff), HEX);
    if (client.connect(clientId.c_str())) {
      Serial.println(" Terhubung!");
      digitalWrite(pinLedStatus, HIGH);

      String subTopic = "praktikum/" + DEVICE_ID + "/cmd/#";
      client.subscribe(subTopic.c_str());
      Serial.println("Subscribe ke: " + subTopic);

      // Kirim status awal segera setelah terhubung
      publishTelemetry();
    } else {
      Serial.print(" Gagal, rc=");
      Serial.print(client.state());
      Serial.println(" mencoba lagi dalam 2 detik...");
      delay(2000);
    }
  }
}

// ==========================================
// 10. SETUP & MAIN LOOP (NON-BLOCKING)
// ==========================================
void setup() {
  Serial.begin(115200);

  pinMode(pinLedStatus, OUTPUT);
  pinMode(pinLedAlarm, OUTPUT);
  pinMode(pinBtnHome, INPUT_PULLUP);
  pinMode(pinLimitSwitch, INPUT_PULLUP);

  digitalWrite(pinLedStatus, LOW);
  digitalWrite(pinLedAlarm, LOW);

  // Inisialisasi kanal PWM dan pin Servo (lebar pulsa 500 - 2400 us)
  servoBase.attach(pinBase, 500, 2400);
  servoShoulder.attach(pinShoulder, 500, 2400);
  servoElbow.attach(pinElbow, 500, 2400);
  servoGripper.attach(pinGripper, 500, 2400);

  // Posisi awal netral (Home Position)
  servoBase.write(currBase);
  servoShoulder.write(currShoulder);
  servoElbow.write(currElbow);
  servoGripper.write(currGripper);

  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setBufferSize(512);
  client.setCallback(callback);
}

void updateSmoothServos() {
  bool moved = false;

  if (currBase != targetBase) {
    currBase += (targetBase > currBase) ? 1 : -1;
    servoBase.write(currBase);
    moved = true;
  }
  if (currShoulder != targetShoulder) {
    currShoulder += (targetShoulder > currShoulder) ? 1 : -1;
    servoShoulder.write(currShoulder);
    moved = true;
  }
  if (currElbow != targetElbow) {
    currElbow += (targetElbow > currElbow) ? 1 : -1;
    servoElbow.write(currElbow);
    moved = true;
  }
  if (currGripper != targetGripper) {
    currGripper += (targetGripper > currGripper) ? 1 : -1;
    servoGripper.write(currGripper);
    moved = true;
  }

  if (moved) {
    telemetryDirty = true;
  } else {
    // Jika sedang menjalankan preset sequence, lanjut ke langkah berikutnya
    if (seqIndex >= 0) {
      seqIndex++;
      if (seqIndex < seqLength) {
        targetBase     = activeSequence[seqIndex].base;
        targetShoulder = activeSequence[seqIndex].shoulder;
        targetElbow    = activeSequence[seqIndex].elbow;
        targetGripper  = activeSequence[seqIndex].gripper;
      } else {
        seqIndex = -1;
        currentMode = "IDLE";
        publishTelemetry();
        telemetryDirty = false;
      }
    } else if (currentMode == "MANUAL") {
      currentMode = "IDLE";
      publishTelemetry();
      telemetryDirty = false;
    }
  }
}

void loop() {
  if (!client.connected()) {
    reconnect();
  }
  client.loop();

  unsigned long now = millis();

  // 1. Cek Limit Switch (Prioritas Tertinggi - Safety Stop)
  limitTriggered = (digitalRead(pinLimitSwitch) == LOW);
  if (limitTriggered != lastLimitState) {
    lastLimitState = limitTriggered;
    if (limitTriggered) {
      // Hentikan pergerakan servo seketika di posisi terakhir
      targetBase     = currBase;
      targetShoulder = currShoulder;
      targetElbow    = currElbow;
      targetGripper  = currGripper;
      seqIndex       = -1;
      currentMode    = "LIMIT STOP";
      digitalWrite(pinLedAlarm, HIGH);
      Serial.println("[BAHAYA] LIMIT SWITCH TERPICU! Seluruh servo dihentikan otomatis.");
    } else {
      currentMode = "IDLE";
      digitalWrite(pinLedAlarm, LOW);
      Serial.println("[AMAN] Limit Switch dilepas. Sistem kembali normal.");
    }
    publishTelemetry();
    telemetryDirty = false;
  }

  // 2. Cek Push Button Lokal (Home Position)
  if (!limitTriggered && digitalRead(pinBtnHome) == LOW && (now - lastBtnMillis > DEBOUNCE_MS)) {
    lastBtnMillis = now;
    Serial.println("[LOKAL] Tombol Push Button HOME ditekan!");
    startPreset("home");
  }

  // 3. Eksekusi Pergerakan Halus (Smooth Movement) jika tidak dalam kondisi Limit Stop
  if (!limitTriggered && (now - lastMoveMillis >= MOVE_INTERVAL_MS)) {
    lastMoveMillis = now;
    updateSmoothServos();
  }

  // 4. Kirim Telemetri Periodik saat sudut berubah
  if (telemetryDirty && (now - lastTelemetryMillis >= TELEMETRY_INTERVAL_MS)) {
    lastTelemetryMillis = now;
    publishTelemetry();
    telemetryDirty = false;
  }
}
