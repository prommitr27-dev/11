#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <FirebaseClient.h>
#include <AccelStepper.h>
#include <PID_v1.h>
#include <esp_now.h>
#include <esp_wifi.h> 

// --- ตั้งค่า WiFi & Firebase ---
#define WIFI_SSID       "JooYai"
#define WIFI_PASSWORD   "12345678"
#define DATABASE_URL    "https://car-and-beam-default-rtdb.asia-southeast1.firebasedatabase.app"

NoAuth no_auth;
FirebaseApp app;
WiFiClientSecure ssl_client;
DefaultNetwork network;
AsyncClientClass aClient(ssl_client, getNetwork(network));
RealtimeDatabase Database;

#define STEP_PIN 2
#define DIR_PIN 5
#define MS1_PIN 19
#define MS2_PIN 18
#define TRIG_PIN 17
#define ECHO_PIN 16

AccelStepper stepper(AccelStepper::DRIVER, STEP_PIN, DIR_PIN);

int control_mode = 0; // 0 = Web, 1 = ESP-CAM
float min_dist = 2.5;
float max_dist = 26.5;

double Setpoint = 13.5; 
double Input, Output;
float filtered_distance = 13.5;

// *** ตัวแปรเก็บค่าระยะจากกล้องโดยเฉพาะ ***
float cam_distance = 0.0; 

double Kp = 600.0; 
double Ki = 0.0;
double Kd = 100.0;
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

long max_steps = 600;
long min_steps = -600;
volatile long target_step_sync = 0;

typedef struct struct_message {
  float currentDistance;
} struct_message;
struct_message incomingData;

// --- ฟังก์ชันรับข้อมูลจากกล้อง ---
void OnDataRecv(const uint8_t * mac, const uint8_t *data, int len) {
  memcpy(&incomingData, data, sizeof(incomingData));
  
  // เก็บค่าที่อ่านได้จากกล้องไว้ตลอดเวลา เพื่อส่งขึ้นเว็บโชว์อาจารย์
  cam_distance = incomingData.currentDistance;

  if (control_mode == 1) { 
      if (cam_distance >= min_dist && cam_distance <= max_dist) {
          Setpoint = cam_distance;
      }
  }
}

// --- ฟังก์ชันรับค่าจากเว็บ ---
void getSetpointCb(AsyncResult &aResult) {
    if (aResult.available()) {
        float new_set = aResult.to<RealtimeDatabaseResult>().to<float>();
        if (control_mode == 0 && new_set >= min_dist && new_set <= max_dist) {
            Setpoint = new_set; 
        }
    }
}

void getModeCb(AsyncResult &aResult) {
    if (aResult.available()) {
        control_mode = aResult.to<RealtimeDatabaseResult>().to<int>();
    }
}

void MotorTask(void *pvParameters) {
  long current_target = 0;
  for (;;) {
    if (target_step_sync != current_target) {
      current_target = target_step_sync;
      stepper.moveTo(current_target);
    }
    stepper.run();
    if (stepper.distanceToGo() == 0) {
        vTaskDelay(1); 
    } else {
        taskYIELD(); 
    }
  }
}

float getFilteredDistance() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 10000);
  if (duration == 0 || duration < 150) return filtered_distance;
  float raw_cm = (duration / 2.0) * 0.0343;
  filtered_distance = (0.7 * raw_cm) + (0.3 * filtered_distance);
  return filtered_distance;
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  pinMode(MS1_PIN, OUTPUT); pinMode(MS2_PIN, OUTPUT);
  digitalWrite(MS1_PIN, HIGH); digitalWrite(MS2_PIN, HIGH);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting WiFi");
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println("\nWiFi Connected!");
  
  // *** ทริคสำคัญ: ปิดโหมดประหยัดพลังงาน WiFi เพื่อไม่ให้ ESP-NOW ดีเลย์ ***
  esp_wifi_set_ps(WIFI_PS_NONE); 
  
  if (esp_now_init() == ESP_OK) {
      esp_now_register_recv_cb(OnDataRecv);
  }

  ssl_client.setInsecure();
  initializeApp(aClient, app, getAuth(no_auth));
  app.getApp<RealtimeDatabase>(Database);
  Database.url(DATABASE_URL);

  stepper.setMaxSpeed(25000.0);
  stepper.setAcceleration(18000.0);
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(-350, 350);
  myPID.SetSampleTime(20);

  xTaskCreatePinnedToCore(MotorTask, "MotorTask", 4096, NULL, 3, NULL, 1);
}

void loop() {
  app.loop();
  Input = getFilteredDistance();

  if (abs(Input - Setpoint) < 0.4) {
    target_step_sync = stepper.currentPosition();
  } else {
    long targetStep = (Input - Setpoint) * 100;
    if (targetStep > max_steps) targetStep = max_steps;
    if (targetStep < min_steps) targetStep = min_steps;
    target_step_sync = targetStep;
  }

  // --- กำหนดค่าเวลาแค่รอบเดียวตรงนี้ ---
  static unsigned long lastUpdate = 0;
  
  if (millis() - lastUpdate >= 300) { 
    lastUpdate = millis();
    
    if (app.ready()) {
        Database.get(aClient, "/car_beam/control_mode", getModeCb); 
        Database.get(aClient, "/car_beam/target_setpoint", getSetpointCb);
        
        Database.set<float>(aClient, "/car_beam/position", (float)Input);
        Database.set<float>(aClient, "/car_beam/setpoint", (float)Setpoint);
        Database.set<float>(aClient, "/car_beam/error", (float)(Setpoint - Input));
        Database.set<float>(aClient, "/car_beam/cam_position", cam_distance);

        Serial.printf("Send OK -> Pos: %.2f | Set: %.2f | Cam: %.2f\n", Input, Setpoint, cam_distance);
    } else {
        Serial.println("รอ Firebase เชื่อมต่อ...");
    }
  }
}