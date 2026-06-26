// Define GPIO pins for the three digital photoresistor modules
const int SENSOR_LEFT   = 25;
const int SENSOR_CENTER = 26;
const int SENSOR_RIGHT  = 27;

void setup() {
  // Initialize Serial Monitor for debugging at 115200 baud rate
  Serial.begin(115200);
  while (!Serial) {
    delay(10); // Wait for serial port to connect (needed for ESP32)
  }

  // Configure sensor pins as INPUTs
  pinMode(SENSOR_LEFT, INPUT);
  pinMode(SENSOR_CENTER, INPUT);
  pinMode(SENSOR_RIGHT, INPUT);

  Serial.println("--- Robot Photoresistor Navigation Initialized ---");
}

void loop() {
  // Read the digital state of each sensor
  // Note: Most digital modules output LOW when light is detected and HIGH in the dark.
  int leftState   = digitalRead(SENSOR_LEFT);
  int centerState = digitalRead(SENSOR_CENTER);
  int rightState  = digitalRead(SENSOR_RIGHT);

  // Display raw data in the Serial Monitor
  Serial.print("Left: ");   Serial.print(leftState);   Serial.print(" | ");
  Serial.print("Center: "); Serial.print(centerState); Serial.print(" | ");
  Serial.print("Right: ");  Serial.print(rightState);  Serial.print(" -> ");

  // Navigation logic based on sensor inputs
  // (Assuming LOW = Light detected, HIGH = Dark/No Light)
  if (leftState == LOW && rightState == HIGH && centerState == LOW) {
    Serial.println("Action: TURN LEFT (Light is on the left)");
    // Insert your left turn motor function here
  } 
  else if (rightState == LOW && leftState == HIGH && centerState == LOW) {
    Serial.println("Action: TURN RIGHT (Light is on the right)");
    // Insert your right turn motor function here
  }   
  else if  (rightState == LOW && leftState == LOW && centerState == LOW) {
    Serial.println("Action: MOVE FORWARD");
    // Insert your stop or spin function here
  }
  else {
    Serial.println("Action: NO LIGHT DETECTED");
  }

  // Small delay to make the Serial Monitor readable
  delay(200);
}