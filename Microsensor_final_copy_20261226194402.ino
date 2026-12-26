

/*"""""" motion ,capacitive and buzzer final code*"""""*/

#include <Wire.h>
#include <MPU9250_WE.h>       // this file also contains the MPU6500_WE class
#include "Adafruit_MPR121.h"

#define MPU6500_ADDR 0x68
MPU6500_WE myMPU = MPU6500_WE(&Wire, MPU6500_ADDR);

Adafruit_MPR121 cap = Adafruit_MPR121();

// ---------- MOTION THRESHOLDS ----------
const float LINEAR_ACC_THRESHOLD_G = 1.5;   // deviation from 1g resting baseline
const float ROTATION_THRESHOLD_DPS = 150.0; // degrees/sec

// ---------- CAPACITIVE THRESHOLD (calibrated) ----------
int CAP_THRESHOLD = 8;   // filtered value above this = displaced/no-contact
const uint8_t CAP_ELECTRODE = 0;

// ---------- BUZZER ----------
const int BUZZER_PIN = 7;   // change to whichever digital pin your buzzer is on

void setup() {
  Serial.begin(9600);
  while (!Serial) delay(10);

  Wire.begin();

  // ---- MPU6500 init ----
  if (!myMPU.init()) {
    Serial.println("MPU6500 does not respond! Check wiring.");
    while (1) delay(10);
  }
  Serial.println("MPU6500 ready. Calibrating offsets, keep it still...");
  delay(1000);
  myMPU.autoOffsets();
  Serial.println("Offsets done.");

  // ---- MPR121 init ----
  if (!cap.begin(0x5A)) {
    Serial.println("MPR121 not found! Check wiring (VCC must be 3.3V).");
    while (1) delay(10);
  }
  cap.setThresholds(4, 2);
  Serial.println("MPR121 ready.");

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println("---- Starting combined readings ----");
}

void loop() {
  // ================= MOTION CHECK =================
  xyzFloat gValue = myMPU.getGValues();
  xyzFloat gyr    = myMPU.getGyrValues();

  float accMag = sqrt(gValue.x * gValue.x + gValue.y * gValue.y + gValue.z * gValue.z);
  float accDeviation = abs(accMag - 1.0);

  float rotMag = sqrt(gyr.x * gyr.x + gyr.y * gyr.y + gyr.z * gyr.z);

  bool motionSeizureFlag = (accDeviation > LINEAR_ACC_THRESHOLD_G) ||
                            (rotMag > ROTATION_THRESHOLD_DPS);

  // ================= CAPACITIVE CHECK =================
  uint16_t filtered = cap.filteredData(CAP_ELECTRODE);
  uint16_t baseline  = cap.baselineData(CAP_ELECTRODE);
  bool capDisplacementFlag = (filtered > CAP_THRESHOLD);

  // ================= PRINT EVERYTHING =================
  Serial.print("AccDev(g): "); Serial.print(accDeviation, 2);
  Serial.print(" | Rot(dps): "); Serial.print(rotMag, 1);
  Serial.print(" | MOTION_FLAG: "); Serial.print(motionSeizureFlag ? "YES" : "no");

  Serial.print("   ||   CapFiltered: "); Serial.print(filtered);
  Serial.print(" CapBaseline: "); Serial.print(baseline);
  Serial.print(" | CAP_FLAG: "); Serial.print(capDisplacementFlag ? "YES" : "no");

  Serial.println();

  // ================= BUZZER LOGIC (EITHER one triggers) =================
  bool trigger = motionSeizureFlag || capDisplacementFlag;

  if (trigger) {
    Serial.println(">>> TRIGGER: buzzer ON <<<");
    digitalWrite(BUZZER_PIN, HIGH);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
  }

  delay(200); // 5 readings/sec
}