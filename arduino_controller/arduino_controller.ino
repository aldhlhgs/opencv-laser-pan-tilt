/* Arduino UNO R3 16-bit Timer1 双轴舵机驱动 (D9=Yaw, D10=Pitch) + IRF520 激光开关 (D7) */

const int PIN_LASER = 7, PIN_YAW = 9, PIN_PITCH = 10;
const float YAW_MIN = 5.0f, YAW_MAX = 175.0f;
const float PITCH_MIN = 15.0f, PITCH_MAX = 165.0f;
const uint16_t TICKS_MIN = 1000, TICKS_MAX = 5000; // 2MHz: 500us..2500us

float currentYaw = 90.0f, currentPitch = 90.0f;
String inputBuffer = "";

uint16_t angleToTicks(float angle) {
  float ticks = (float)TICKS_MIN + (angle / 180.0f) * (float)(TICKS_MAX - TICKS_MIN);
  return (uint16_t)(constrain(ticks, (float)TICKS_MIN, (float)TICKS_MAX) + 0.5f);
}

void moveServos(float yawDeg, float pitchDeg) {
  currentYaw = constrain(yawDeg, YAW_MIN, YAW_MAX);
  currentPitch = constrain(pitchDeg, PITCH_MIN, PITCH_MAX);
  OCR1A = angleToTicks(currentYaw);
  OCR1B = angleToTicks(currentPitch);
}

void parseCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;
  if (cmd == "L1" || cmd == "L0") {
    digitalWrite(PIN_LASER, (cmd == "L1") ? HIGH : LOW);
    Serial.println((cmd == "L1") ? "LASER ON" : "LASER OFF");
    return;
  }
  if (cmd == "?") {
    Serial.print("POS Y"); Serial.print(currentYaw, 2);
    Serial.print(" P"); Serial.println(currentPitch, 2);
    return;
  }

  float targetYaw = currentYaw, targetPitch = currentPitch;
  bool updated = false;
  int yIdx = cmd.indexOf('Y'), pIdx = cmd.indexOf('P');

  if (yIdx != -1) {
    String yStr = cmd.substring(yIdx + 1, (pIdx > yIdx) ? pIdx : cmd.length());
    yStr.trim();
    if (yStr.length() > 0) { targetYaw = yStr.toFloat(); updated = true; }
  }
  if (pIdx != -1) {
    String pStr = cmd.substring(pIdx + 1, (yIdx > pIdx) ? yIdx : cmd.length());
    pStr.trim();
    if (pStr.length() > 0) { targetPitch = pStr.toFloat(); updated = true; }
  }
  if (updated) {
    moveServos(targetYaw, targetPitch);
    Serial.print("OK Y"); Serial.print(currentYaw, 2);
    Serial.print(" P"); Serial.println(currentPitch, 2);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LASER, OUTPUT);
  digitalWrite(PIN_LASER, HIGH);
  pinMode(PIN_YAW, OUTPUT);
  pinMode(PIN_PITCH, OUTPUT);

  noInterrupts();
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  ICR1  = 39999; // 40000 * 0.5us = 20000us (50Hz)
  OCR1A = angleToTicks(90.0f);
  OCR1B = angleToTicks(90.0f);
  TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  interrupts();

  Serial.println("READY_0.5US Y90.00 P90.00");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuffer.length() > 0) { parseCommand(inputBuffer); inputBuffer = ""; }
    } else if (inputBuffer.length() < 64) {
      inputBuffer += c;
    }
  }
}
