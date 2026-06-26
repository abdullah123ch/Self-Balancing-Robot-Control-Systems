// ================================================================
// Self-Balancing Robot WITH Live Web Tuning & Light Following
// ESP32 + MPU6050 + L298N + 3x Digital LDRs
// Updated for Native WebServer.h & ESP32 Arduino Core v3.x API
// ================================================================

#include <Wire.h>
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ---- WiFi Credentials ----
const char* ssid     = "Robot_Tuner_AP";
const char* password = "Password123"; 

// ---- Hardware pins ----
#define PIN_IN1   25
#define PIN_IN2   26
#define PIN_IN3   27
#define PIN_IN4   14
#define PIN_ENA   33
#define PIN_ENB   12

// ---- LDR Sensor Pins ----
#define PIN_LDR_L 5
#define PIN_LDR_C 18
#define PIN_LDR_R 19

// ---- MPU6050 Configuration ----
const uint8_t MPU_ADDR = 0x68;
#define GYRO_SENS  131.0f     
#define ACCEL_SENS 16384.0f   
#define ALPHA 0.98f

// ================================================================
// LIVE TUNABLE PARAMETERS (Marked volatile for memory sync safety)
// ================================================================
volatile float Kp = 15.0f;
volatile float Ki = 0.01f;
volatile float Kd = 10.0f;
volatile float BASE_SETPOINT = -2.3f; 

// ---- Safety Limits ----
#define FALL_ANGLE  35.0f
#define MAX_PWM     223   

// ---- State variables ----
float         angle      = 0.0f;
float         gyroOffset = 0.0f;
float         errorSum   = 0.0f;
float         lastError  = 0.0f;
bool          fallen     = false;
unsigned long lastTime   = 0;

// Dynamic steering rate filter variable
float         steeringOffset = 0.0f;

// Native synchronous web server instance on Port 80
WebServer server(80);

// ================================================================
// HTML / JS Dashboard Webpage
// ================================================================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <title>ESP32 PID Live Tuner</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        body { font-family: Arial, sans-serif; text-align: center; margin:0; padding: 20px; background-color: #1e1e24; color: #f5f5f5; }
        h1 { color: #00adb5; }
        .container { max-width: 500px; margin: auto; background: #2a2a35; padding: 20px; border-radius: 10px; box-shadow: 0 4px 10px rgba(0,0,0,0.3); }
        .slider-group { margin: 25px 0; text-align: left; }
        label { font-weight: bold; display: block; margin-bottom: 5px; color: #eeeeee; }
        input[type=range] { width: 100%; height: 8px; border-radius: 5px; background: #393e46; outline: none; -webkit-appearance: none; }
        input[type=range]::-webkit-slider-thumb { -webkit-appearance: none; width: 20px; height: 20px; border-radius: 50%; background: #00adb5; cursor: pointer; }
        .value-display { float: right; font-weight: normal; color: #00adb5; background: #393e46; padding: 2px 8px; border-radius: 4px; }
    </style>
</head>
<body>
    <h1>🤖 Robot Live Tuner</h1>
    <div class="container">
        <div class="slider-group">
            <label>Kp (Proportional) <span id="kp_val" class="value-display">15.0</span></label>
            <input type="range" id="kp" min="0" max="100" step="0.1" value="15.0" oninput="updateParam('kp', this.value)">
        </div>
        <div class="slider-group">
            <label>Ki (Integral) <span id="ki_val" class="value-display">0.01</span></label>
            <input type="range" id="ki" min="0" max="2" step="0.001" value="0.01" oninput="updateParam('ki', this.value)">
        </div>
        <div class="slider-group">
            <label>Kd (Derivative) <span id="kd_val" class="value-display">10.0</span></label>
            <input type="range" id="kd" min="0" max="50" step="0.1" value="10.0" oninput="updateParam('kd', this.value)">
        </div>
        <div class="slider-group">
            <label>Bias (Base Setpoint) <span id="bias_val" class="value-display">-2.3</span></label>
            <input type="range" id="bias" min="-10" max="10" step="0.05" value="-2.3" oninput="updateParam('bias', this.value)">
        </div>
    </div>

    <script>
        function updateParam(param, value) {
            document.getElementById(param + '_val').innerText = value;
            fetch(`/update?${param}=${value}`).catch(err => console.log(err));
        }
    </script>
</body>
</html>
)rawliteral";

// ================================================================
// Web Server Route Handlers
// ================================================================
void handleRoot() {
  server.send_P(200, "text/html", index_html);
}

void handleUpdate() {
  bool changed = false;
  if (server.hasArg("kp"))   { Kp = server.arg("kp").toFloat(); changed = true; }
  if (server.hasArg("ki"))   { Ki = server.arg("ki").toFloat(); changed = true; }
  if (server.hasArg("kd"))   { Kd = server.arg("kd").toFloat(); changed = true; }
  if (server.hasArg("bias")) { BASE_SETPOINT = server.arg("bias").toFloat(); changed = true; }

  if (changed) {
    Serial.printf("[WEB UPDATE] Kp: %.2f | Ki: %.4f | Kd: %.2f | Bias: %.2f\n", Kp, Ki, Kd, BASE_SETPOINT);
  }
  server.send(200, "text/plain", "OK");
}

// ================================================================
// MPU6050 Low-Level Interface
// ================================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

void mpuInit() {
  mpuWrite(0x6B, 0x00); // Wake up MPU6050
  delay(100);
  mpuWrite(0x1B, 0x00); // Gyro full scale range ±250°/s
  mpuWrite(0x1C, 0x00); // Accelerometer full scale range ±2g
  mpuWrite(0x1A, 0x03); // Digital Low Pass Filter (DLPF) setting ~42Hz
  delay(100);
}

void mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  
  Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)14, true);
  
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Skip temperature registers
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
}

void calibrateGyro() {
  Serial.println("Calibrating gyro — keep robot STILL...");
  long sum = 0;
  for (int i = 0; i < 1000; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    mpuRead(ax, ay, az, gx, gy, gz);
    sum += gx; // Summing X-axis rotation values
    delay(3);
  }
  gyroOffset = (sum / 1000.0f) / GYRO_SENS;
  Serial.println("Calibration completed successfully.");
}

// ================================================================
// Motor Controls (Core v3.x Compatible Architecture)
// ================================================================
void motorsStop() {
  ledcWrite(PIN_ENA, 0); 
  ledcWrite(PIN_ENB, 0);
  digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW);
}

void motorsInit() {
  pinMode(PIN_IN1, OUTPUT);  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);  pinMode(PIN_IN4, OUTPUT);

  // v3.x API: ledcAttach(pin, frequency, resolution_bits);
  ledcAttach(PIN_ENA, 20000, 8); 
  ledcAttach(PIN_ENB, 20000, 8); 

  motorsStop(); 
}

void setMotors(float uL, float uR) {
  int pwmL = (int)constrain(fabsf(uL), 0, MAX_PWM);
  int pwmR = (int)constrain(fabsf(uR), 0, MAX_PWM);

  // Left Motor Direction Configuration
  if (uL > 0) {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH); 
  } else {
    digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);   
  }

  // Right Motor Direction Configuration
  if (uR > 0) {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH); 
  } else {
    digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);   
  }

  // v3.x API: ledcWrite(pin, duty_cycle);
  ledcWrite(PIN_ENA, pwmL);
  ledcWrite(PIN_ENB, pwmR);
}

// ================================================================
// Setup
// ================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n--- Initializing Balancing System Setup ---");

  motorsInit();   

  // Setup LDR Sensor Pins
  pinMode(PIN_LDR_L, INPUT);
  pinMode(PIN_LDR_C, INPUT);
  pinMode(PIN_LDR_R, INPUT);

  // Initialize I2C Communication Lines
  Wire.begin(21, 22);
  Wire.setClock(400000);   
  
  // Test I2C hardware line presence before starting calibration loops
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("❌ ERROR: MPU6050 IMU not found on I2C bus! Execution halted.");
    while (1) { delay(500); }
  }

  mpuInit();
  calibrateGyro();

  // ---- Spin Up Wi-Fi Client Hotspot Interface ----
  WiFi.softAP(ssid, password);
  Serial.print("Tuning AP Interface Live! Target Address: http://");
  Serial.println(WiFi.softAPIP());

  // Attach URI paths to server methods
  server.on("/", handleRoot);
  server.on("/update", handleUpdate);
  server.begin();
  Serial.println("Tuning configuration network server initialized.");

  // Pre-seed complementary filter memory parameters
  Serial.println("Warming up angle calculation filters...");
  {
    int16_t ax, ay, az, gx, gy, gz;
    for (int i = 0; i < 200; i++) {
      mpuRead(ax, ay, az, gx, gy, gz);
      float axf = ax / ACCEL_SENS;
      float azf = az / ACCEL_SENS;
      float accelAngle = atan2f(axf, azf) * 180.0f / PI;
      angle = 0.5f * angle + 0.5f * accelAngle;
      delay(5);
    }
  }

  Serial.println("Place robot upright. Balancing engine initializes in 3 seconds...");
  delay(3000);

  lastTime = micros();
  fallen   = false;
}

// ================================================================
// Main Real-Time Core Control Loop
// ================================================================
void loop() {
  // Check for configuration slider page input requests cleanly at top of cycle
  server.handleClient();

  unsigned long now = micros();
  float dt = (now - lastTime) / 1000000.0f;

  // Protect against timing edge cases or initialization gaps
  if (dt <= 0.0f || dt > 0.05f) dt = 0.005f;

  // ---- Read Dynamic IMU State ----
  int16_t ax, ay, az, gx, gy, gz;
  mpuRead(ax, ay, az, gx, gy, gz);

  float axf   = ax / ACCEL_SENS;
  float azf   = az / ACCEL_SENS;
  float gyroX = (gx / GYRO_SENS) - gyroOffset;

  // 2-Axis Accelerometer Pitch calculation
  float accelAngle = atan2f(axf, azf) * 180.0f / PI;
  
  // Complementary Sensor Fusion calculation block
  angle = ALPHA * (angle + gyroX * dt) + (1.0f - ALPHA) * accelAngle;

  // ---- Crash Safety Check ----
  if (fabsf(angle) > FALL_ANGLE) {
    motorsStop();
    errorSum  = 0.0f;
    lastError = 0.0f;
    fallen    = true;
    
    // Smooth timing constraint to keep the server handling updates gracefully while down
    while ((micros() - now) < 5000) { yield(); }
    lastTime = now;
    return;
  }

  if (fallen) {
    fallen    = false;
    errorSum  = 0.0f;
    lastError = 0.0f;
  }

  // ================================================================
  // Light Following Input Routing & Slew Rate Smoothing
  // Most digital LDR modules output LOW (0) when light is detected. 
  // ================================================================
  bool lightLeft   = (digitalRead(PIN_LDR_L) == LOW);
  bool lightCenter = (digitalRead(PIN_LDR_C) == LOW);
  bool lightRight  = (digitalRead(PIN_LDR_R) == LOW);

  float targetSteering = 0.0f;
  float currentSetpoint = BASE_SETPOINT;

  // 1. Locomotion Shift: Lean/Move Forward when center detects light
  if (lightCenter) {
    currentSetpoint = BASE_SETPOINT + 1.5f; 
  }

  // 2. Differential Turning Strategy Setup
  if (lightLeft && !lightRight) {
    targetSteering = -20.0f; 
  } else if (lightRight && !lightLeft) {
    targetSteering = 20.0f;
  }

  // Linear Software Interpolation (Slew Rate Limit) to prevent balance loop shock
  steeringOffset = (0.92f * steeringOffset) + (0.08f * targetSteering);

  // ---- Control Calculations (PID Engine) ----
  float error = currentSetpoint - angle;

  // Implement anti-windup accumulator configuration thresholds
  if (fabsf(error) > 0.1f) {
    errorSum += error * dt;
    errorSum  = constrain(errorSum, -25.0f, 25.0f);
  } else {
    errorSum = 0.0f;
  }

  float dError = (error - lastError) / dt;
  lastError    = error;

  // Calculate final absolute output voltage regulation target
  float base_u = Kp * error + Ki * errorSum + Kd * dError;

  // Blend base stabilization output with filtered differential yaw vectors
  float uLeft  = base_u + steeringOffset;
  float uRight = base_u - steeringOffset;

  setMotors(uLeft, uRight);

  // ---- Safe Loop Control Window Constraints ----
  while ((micros() - now) < 5000) {
    yield(); // Keeps background Wi-Fi and network drivers stable
  }
  lastTime = now;
}