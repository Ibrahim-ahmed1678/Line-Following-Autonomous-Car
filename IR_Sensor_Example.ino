#include <ECE3.h>
//#include <studio.h>

// Sensor array
const int left_nslp_pin  = 31;  // nslp = not sleep --> set high --> digitalWrite
const int left_dir_pin   = 29;  // control direction of motor --> digitalWrite
const int left_pwm_pin   = 40;  // use to control motor speed --> analogWrite
const int right_nslp_pin = 11;
const int right_dir_pin  = 30;
const int right_pwm_pin  = 39;
const int LED_RF = 41;

int wheelSpd = 80;
int diistance = 800;
uint16_t sensorValues[8];

// Calibration arrays (from your spreadsheet data)
int minimums[8] = {667, 596, 573, 550, 573, 550, 545, 619};
int maximums[8] = {1833, 1904, 1927, 1950, 1927, 1948, 1955, 1881};

// ---------------- WEIGHTS & WEIGHT SETS ----------------

// Global weights actually used by PD:
int weights[8] = { -20, -15, -8, -4, 4, 8, 15, 20 };

// Donut section weights (your original)
const int WEIGHTS_DONUT[8] = {
  -10, -8, -6, -4, 12, 16, 20, 25
};

// Normal symmetric weights
const int WEIGHTS_NORMAL[8] = {
  -20, -15, -8, -4, 4, 8, 15, 20
};

// LEFT-BIASED weights to avoid dead end / prefer left path
// Right side has slightly larger positive values → error > 0 → turn LEFT.
const int WEIGHTS_LEFT_BIAS[8] = {
  -10, -8, -6, -4, 12, 16, 20, 25
};

// Helper to update the global weights
void setWeights(const int newWeights[8]) {
  for (int i = 0; i < 8; i++) {
    weights[i] = newWeights[i];
  }
}

// Motor speed variables
const int baseSpeed = 30;  // For timed 32 Adjust this value (0-255)
int leftSpeed = 0 , rightSpeed = 0;

// Error term
float Kp = 4;      // For timed 5 Proportional gain (adjust experimentally)
float Kd = 0.05;   // Derivative gain
float error = 0;
float lastError = 0;
int average;

// ====================== STOP LINE LOGIC ======================
const int BLACK_THRESHOLD = 1500;
const int STOP_BLACK_COUNT = 5;

int stopLineCount = 0;
// bool slowMode = false;

// ====================== DONUT SETTINGS ======================
const float DONUT_ANGLE_DEG = 225.0;
const float ENCODER_COUNTS_PER_DEGREE = 2.0; // *** YOU MUST TUNE THIS ***

// ====================== FUNCTIONS ======================

void setMotorPWM(int left, int right) {

  if (left >= 0) {
    digitalWrite(left_dir_pin, LOW);
    analogWrite(left_pwm_pin, left);
  } else {
    digitalWrite(left_dir_pin, HIGH);
    analogWrite(left_pwm_pin, -left);
  }

  if (right >= 0) {
    digitalWrite(right_dir_pin, LOW);
    analogWrite(right_pwm_pin, right);
  } else {
    digitalWrite(right_dir_pin, HIGH);
    analogWrite(right_pwm_pin, -right);
  }
}

void fullStop() {
  analogWrite(left_pwm_pin, 0);
  analogWrite(right_pwm_pin, 0);
  digitalWrite(LED_RF, HIGH);
}

bool isStopLine() {
  int count = 0;
  for (int i = 0; i < 8; i++) {
    if (sensorValues[i] > BLACK_THRESHOLD) count++;
  }
  return count >= STOP_BLACK_COUNT;
}

void doDonut225() {

  // Reset encoders so we measure only the donut
  resetEncoderCount_left();
  resetEncoderCount_right();

  // How many encoder counts equal 225 degrees
  long targetCounts = (long)(DONUT_ANGLE_DEG * ENCODER_COUNTS_PER_DEGREE);

  int turnSpeed = 50;  // speed of rotation (adjustable)

  // CCW = left wheel backward, right wheel forward
  digitalWrite(left_dir_pin, HIGH);   // backward
  digitalWrite(right_dir_pin, LOW);   // forward

  analogWrite(left_pwm_pin, turnSpeed);
  analogWrite(right_pwm_pin, turnSpeed);

  // Spin until encoder matches 225 degrees
  while (abs(getEncoderCount_right()) < targetCounts) {
    // (use the right encoder because it's moving forward)
    delay(5);
  }

  // Stop cleanly after rotation
  fullStop();
  delay(200);
}

// ====================== SETUP ======================
void setup() {

  ECE3_Init();

  pinMode(left_nslp_pin, OUTPUT);
  pinMode(left_dir_pin, OUTPUT);
  pinMode(left_pwm_pin, OUTPUT);

  pinMode(right_nslp_pin, OUTPUT);
  pinMode(right_dir_pin, OUTPUT);
  pinMode(right_pwm_pin, OUTPUT);

  pinMode(LED_RF, OUTPUT);

  digitalWrite(left_nslp_pin, HIGH);
  digitalWrite(right_nslp_pin, HIGH);

  Serial.begin(115200);
  delay(2000);

  // Start with normal symmetric weights
  setWeights(WEIGHTS_NORMAL);
}

// ====================== MAIN LOOP ======================
void loop() {

  // -------- Read sensors --------
  ECE3_read_IR(sensorValues);

  // -------- STOP LINE LOGIC --------
  if (isStopLine()) {

    // FIRST STOP LINE → Donut
    if (stopLineCount == 0) {
      fullStop();
      delay(150);
      doDonut225();

      // After donut, use donut weights
      setWeights(WEIGHTS_DONUT);

      stopLineCount++;
      return;
    }

    // SECOND STOP LINE → back to normal
    else if (stopLineCount == 1) {
      delay(250);

      // Normal symmetric weights
      setWeights(WEIGHTS_NORMAL);

      stopLineCount++;
      return;
    }

    // THIRD STOP LINE → LEFT BIAS (fork / dead-end area)
    else if (stopLineCount == 2) {
      delay(250);

      // Prefer LEFT path, avoid dead-end
      setWeights(WEIGHTS_LEFT_BIAS);

      stopLineCount++;
      return;
    }

    // FOURTH STOP LINE (END) → Final stop
    else if (stopLineCount == 3) {
      fullStop();
      while (true);  // hold forever
    }
  }

  // ========== LINE FOLLOWING PD CONTROLLER ==========

  float normalized[8];
  float total = 0;

  for (int i = 0; i < 8; i++) {
    int v = sensorValues[i];
    v = constrain(v, minimums[i], maximums[i]);
    normalized[i] = (float)(v - minimums[i]) * 1000.0 / (maximums[i] - minimums[i]);
    if (normalized[i] < 0) normalized[i] = 0;
    total += normalized[i];
  }

  // Compute weighted error
  float weightedSum = 0;
  for (int i = 0; i < 8; i++) {
    weightedSum += normalized[i] * weights[i];
  }

  if (total > 1)
    error = weightedSum / total;
  else
    error = lastError;

  float correction = Kp * error + Kd * (error - lastError);
  lastError = error;

  // Motor commands
  int leftCmd  = baseSpeed - correction;
  int rightCmd = baseSpeed + correction;

/*   if (slowMode) {
    leftCmd = constrain(leftCmd, 0, 40);
    rightCmd = constrain(rightCmd, 0, 40);
  } */

  leftCmd  = constrain(leftCmd, -255, 255);
  rightCmd = constrain(rightCmd, -255, 255);

  setMotorPWM(leftCmd, rightCmd);

  delay(5);
}