//libraries
#include <Wire.h>
#include <Servo.h>

//MPU registers
#define MPU_ADDR 0x68
#define PWR_MGMT_1 0x6B
#define ACCEL_CONFIG 0x1C
#define GYRO_CONFIG 0x1B
#define ACCEL_XOUT_H 0x3B

//freefall and angle limits
#define FALL_THRESHOLD_MS2 3.0
#define ANGLE_LIMIT_DEG 90.0
#define COMPLEMENTARY_ALPHA 0.98
#define FREEFALL_CONSECUTIVE_REQUIRED 2
#define PARACHUTE_PIN 9

//sensor conversion constants
const float ACCEL_SENSITIVITY = 16384.0;
const float GYRO_SENSITIVITY = 131.0;
const float G_TO_MSS = 9.80665;

//angle calculation variables
float pitch = 0.0;
float roll = 0.0;
unsigned long lastTime = 0;
int freefallCount = 0;
bool deployed = false;

//servo for parachute
Servo parachuteServo;

//function to write to MPU
void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

//function to read MPU data
void readMPU(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)len);
  uint8_t i = 0;
  while (Wire.available() && i < len) {
    buf[i++] = Wire.read();
  }
}

//setup the sensor config
void setupMPU() {
  writeMPU(PWR_MGMT_1, 0x01);
  delay(100);
  writeMPU(ACCEL_CONFIG, 0x00);
  writeMPU(GYRO_CONFIG, 0x00);
}

//just printing line style
void printSeparator() {
  Serial.println("================================================================================");
}

//main setup
void setup() {
  Serial.begin(115200);
  delay(200);
  
  printSeparator();
  Serial.println("           MPU9250 FREEFALL DETECTION SYSTEM - FLIGHT MONITOR");
  printSeparator();
  Serial.println();
  
  Wire.begin();

  //check if MPU connected properly
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("[ERROR] MPU9250 not detected! Check wiring.");
    while (1) { delay(500); }
  }
  
  parachuteServo.attach(PARACHUTE_PIN);
  parachuteServo.write(0);  //servo starting position
  setupMPU();
  lastTime = millis();
  
  Serial.println("[OK] MPU9250 initialized successfully");
  Serial.println("[OK] Parachute servo ready");
  Serial.println();
  Serial.println("Monitoring flight data...");
  Serial.println();
  delay(1000);
}

//program loop
void loop() {
  uint8_t buf[14];
  readMPU(ACCEL_XOUT_H, buf, 14);

  //raw accel and gyro values
  int16_t ax_raw = (int16_t)((buf[0] << 8) | buf[1]);
  int16_t ay_raw = (int16_t)((buf[2] << 8) | buf[3]);
  int16_t az_raw = (int16_t)((buf[4] << 8) | buf[5]);
  int16_t gx_raw = (int16_t)((buf[8] << 8) | buf[9]);
  int16_t gy_raw = (int16_t)((buf[10] << 8) | buf[11]);
  int16_t gz_raw = (int16_t)((buf[12] << 8) | buf[13]);

  //convert to actual units
  float ax = (float)ax_raw / ACCEL_SENSITIVITY * G_TO_MSS;
  float ay = (float)ay_raw / ACCEL_SENSITIVITY * G_TO_MSS;
  float az = (float)az_raw / ACCEL_SENSITIVITY * G_TO_MSS;
  
  float gx_dps = (float)gx_raw / GYRO_SENSITIVITY;
  float gy_dps = (float)gy_raw / GYRO_SENSITIVITY;
  float gz_dps = (float)gz_raw / GYRO_SENSITIVITY;
  
  //total acceleration magnitude
  float totalAccel = sqrt(ax*ax + ay*ay + az*az);

  //calculate delta time
  unsigned long now = millis();
  float dt = (now - lastTime) / 1000.0;
  if (dt <= 0) dt = 0.001;
  lastTime = now;

  //angles from accelerometer
  float accelPitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0 / PI;
  float accelRoll = atan2(ay, az) * 180.0 / PI;
  
  //angle filtering
  pitch = COMPLEMENTARY_ALPHA * (pitch + gy_dps * dt) + (1.0 - COMPLEMENTARY_ALPHA) * accelPitch;
  roll = COMPLEMENTARY_ALPHA * (roll + gx_dps * dt) + (1.0 - COMPLEMENTARY_ALPHA) * accelRoll;
  
  //print basic readings
  Serial.print("Time: ");
  Serial.print(millis() / 1000.0, 1);
  Serial.print("s | ");

  Serial.print("Accel: ");
  Serial.print(totalAccel, 2);
  Serial.print(" m/s² | ");

  Serial.print("Pitch: ");
  Serial.print(pitch, 1);
  Serial.print("° | ");

  Serial.print("Roll: ");
  Serial.print(roll, 1);
  Serial.print("° | ");

  //basic up/down check
  if (az > 1.5) {
    Serial.print("GOING UP | ");
  } else if (az < -1.5) {
    Serial.print("GOING DOWN | ");
  }

  //freefall detection printing
  if (totalAccel < FALL_THRESHOLD_MS2) {
    bool safeAngle = abs(pitch) <= ANGLE_LIMIT_DEG && abs(roll) <= ANGLE_LIMIT_DEG;
    
    if (safeAngle) {
      Serial.print("STATUS: FREEFALL [");
      Serial.print(freefallCount);
      Serial.print("/");
      Serial.print(FREEFALL_CONSECUTIVE_REQUIRED);
      Serial.print("]");
    } else {
      Serial.print("STATUS: Low G (Unsafe angle)");
    }
  } else {
    Serial.print("STATUS: Normal flight");
  }
  
  if (deployed) {
    Serial.print(" ✓ CHUTE DEPLOYED");
  }

  Serial.println();

  //freefall decision logic
  if (totalAccel < FALL_THRESHOLD_MS2) {
    bool safeAngle = abs(pitch) <= ANGLE_LIMIT_DEG && abs(roll) <= ANGLE_LIMIT_DEG;
    
    if (safeAngle) {
      freefallCount++;

      //deploy when confirmed
      if (freefallCount >= FREEFALL_CONSECUTIVE_REQUIRED && !deployed) {
        Serial.println();
        printSeparator();
        Serial.println("           DEPLOYING PARACHUTE! ");
        printSeparator();
        Serial.println();
        
        parachuteServo.write(180);
        delay(700);
        parachuteServo.write(0);
        deployed = true;
      }
    } else {
      freefallCount = 0; //reset if bad angle
    }
  } else {
    freefallCount = 0; //reset if no freefall
  }

  delay(150); //small delay for readability
}
