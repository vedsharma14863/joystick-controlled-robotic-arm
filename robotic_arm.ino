#include <Adafruit_ADS1X15.h>
#include <Adafruit_PWMServoDriver.h>
#include <Arduino.h>
#include <Wire.h>

namespace {
constexpr uint8_t kServoCount = 4;
constexpr uint8_t kBaseChannel = 0;
constexpr uint8_t kShoulderChannel = 1;
constexpr uint8_t kElbowChannel = 2;
constexpr uint8_t kGripperChannel = 3;
constexpr uint8_t kPca9685Address = 0x40;
constexpr uint8_t kAds1115Address = 0x48;
constexpr uint8_t kJoystickXChannel = 0;
constexpr uint8_t kJoystickYChannel = 1;
constexpr uint8_t kJoystickButtonPin = D5;
constexpr int16_t kAdcMaxAt3V3GainOne = 26400;
constexpr int16_t kAxisDeadZone = 1700;
constexpr uint8_t kCenterSamples = 32;
constexpr uint16_t kPwmFrequencyHz = 50;
constexpr unsigned long kInputIntervalMs = 20;
constexpr unsigned long kButtonDebounceMs = 35;
constexpr float kMaxUpdateIntervalSeconds = 0.05f;

struct ServoSettings {
  int minAngle;
  int maxAngle;
  int homeAngle;
  float maxSpeedDegreesPerSecond;
  int minPulseMicros;
  int maxPulseMicros;
  int8_t direction;
};

// Calibrate each channel independently before enabling the arm.
constexpr ServoSettings kServoSettings[kServoCount] = {
    {-1, -1, -1, -1.0f, -1, -1, 1},  // CH0 base
    {-1, -1, -1, -1.0f, -1, -1, 1},  // CH1 shoulder
    {-1, -1, -1, -1.0f, -1, -1, 1},  // CH2 elbow
    {-1, -1, -1, -1.0f, -1, -1, 1},  // CH3 gripper
};

enum class ControlMode : uint8_t {
  ArmPositioning,
  ArmManipulation,
};

struct JoystickInput {
  int16_t x;
  int16_t y;
};

Adafruit_PWMServoDriver pwm(kPca9685Address);
Adafruit_ADS1115 adc;
float currentAngle[kServoCount] = {};
int lastPwmTicks[kServoCount] = {-1, -1, -1, -1};
ControlMode activeMode = ControlMode::ArmPositioning;
int16_t joystickCenterX = 0;
int16_t joystickCenterY = 0;
bool waitingForNeutral = true;
bool stableButtonState = HIGH;
bool lastRawButtonState = HIGH;
unsigned long lastButtonChangeAt = 0;
unsigned long lastInputAt = 0;
unsigned long lastMovementAt = 0;
bool hardwareReady = false;

const char* modeName(ControlMode mode) {
  return mode == ControlMode::ArmPositioning
      ? "MODE_1_ARM_POSITIONING"
      : "MODE_2_ARM_MANIPULATION";
}

bool validServoSettings() {
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    const ServoSettings& settings = kServoSettings[channel];
    if (settings.minAngle < 0 || settings.maxAngle > 180 ||
        settings.minAngle >= settings.maxAngle ||
        settings.homeAngle < settings.minAngle ||
        settings.homeAngle > settings.maxAngle ||
        settings.maxSpeedDegreesPerSecond <= 0.0f ||
        !isfinite(settings.maxSpeedDegreesPerSecond) ||
        settings.minPulseMicros < 400 ||
        settings.maxPulseMicros > 2600 ||
        settings.minPulseMicros >= settings.maxPulseMicros ||
        (settings.direction != 1 && settings.direction != -1)) {
      return false;
    }
  }
  return true;
}

void printStartupError(const char* message) {
  Serial.print("CONFIGURATION ERROR: ");
  Serial.println(message);
}

void printStatus() {
  Serial.print("STATUS,");
  Serial.print(modeName(activeMode));
  Serial.print(",controls=");
  if (activeMode == ControlMode::ArmPositioning) {
    Serial.print("CH0_BASE+CH1_SHOULDER");
  } else {
    Serial.print("CH2_ELBOW+CH3_GRIPPER");
  }
  Serial.print(",positions=");
  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    if (channel != 0) Serial.print('|');
    Serial.print(channel);
    Serial.print(':');
    Serial.print(currentAngle[channel], 1);
  }
  Serial.println();
}

void applyServoLimits(uint8_t channel, float& angle) {
  const ServoSettings& settings = kServoSettings[channel];
  if (angle < settings.minAngle) angle = settings.minAngle;
  if (angle > settings.maxAngle) angle = settings.maxAngle;
}

int angleToPwmTicks(uint8_t channel, float angle) {
  const ServoSettings& settings = kServoSettings[channel];
  const float angleRange = settings.maxAngle - settings.minAngle;
  const float pulseRange = settings.maxPulseMicros - settings.minPulseMicros;
  const float pulseMicros = settings.minPulseMicros +
      ((angle - settings.minAngle) / angleRange) * pulseRange;
  return static_cast<int>(lroundf(pulseMicros * kPwmFrequencyHz * 4096.0f / 1000000.0f));
}

bool updatePca9685Output(uint8_t channel, float angle) {
  applyServoLimits(channel, angle);
  const int ticks = angleToPwmTicks(channel, angle);
  currentAngle[channel] = angle;
  if (ticks == lastPwmTicks[channel]) return false;

  pwm.setPWM(channel, 0, ticks);
  lastPwmTicks[channel] = ticks;
  return true;
}

JoystickInput readJoystickInputs() {
  JoystickInput input;
  input.x = adc.readADC_SingleEnded(kJoystickXChannel);
  input.y = adc.readADC_SingleEnded(kJoystickYChannel);
  return input;
}

void calibrateJoystickCenter() {
  long xTotal = 0;
  long yTotal = 0;
  for (uint8_t sample = 0; sample < kCenterSamples; ++sample) {
    const JoystickInput input = readJoystickInputs();
    xTotal += input.x;
    yTotal += input.y;
    delay(3);
  }
  joystickCenterX = static_cast<int16_t>(xTotal / kCenterSamples);
  joystickCenterY = static_cast<int16_t>(yTotal / kCenterSamples);
}

float joystickSpeed(int16_t reading, int16_t center, uint8_t channel) {
  const int displacement = static_cast<int>(reading) - center;
  const int magnitude = abs(displacement);
  if (magnitude <= kAxisDeadZone) return 0.0f;

  const int availableTravel = displacement > 0
      ? kAdcMaxAt3V3GainOne - center
      : center;
  if (availableTravel <= kAxisDeadZone) return 0.0f;

  float intensity = static_cast<float>(magnitude - kAxisDeadZone) /
      static_cast<float>(availableTravel - kAxisDeadZone);
  if (intensity > 1.0f) intensity = 1.0f;
  const ServoSettings& settings = kServoSettings[channel];
  const float direction = displacement > 0 ? 1.0f : -1.0f;
  return direction * intensity * settings.maxSpeedDegreesPerSecond *
      settings.direction;
}

bool moveServoFromAxis(
    uint8_t channel,
    int16_t reading,
    int16_t center,
    float elapsedSeconds) {
  const float speed = joystickSpeed(reading, center, channel);
  if (speed == 0.0f) return false;

  float targetAngle = currentAngle[channel] + speed * elapsedSeconds;
  applyServoLimits(channel, targetAngle);
  return updatePca9685Output(channel, targetAngle);
}

bool detectButtonPress(unsigned long now) {
  const bool rawState = digitalRead(kJoystickButtonPin);
  if (rawState != lastRawButtonState) {
    lastRawButtonState = rawState;
    lastButtonChangeAt = now;
  }
  if (now - lastButtonChangeAt < kButtonDebounceMs ||
      rawState == stableButtonState) {
    return false;
  }

  stableButtonState = rawState;
  return stableButtonState == LOW;
}

void switchMode() {
  activeMode = activeMode == ControlMode::ArmPositioning
      ? ControlMode::ArmManipulation
      : ControlMode::ArmPositioning;
  waitingForNeutral = true;
  lastMovementAt = millis();
  printStatus();
  Serial.println("INPUT,return joystick to center to re-enable movement");
}

bool joystickIsCentered(const JoystickInput& input) {
  return abs(static_cast<int>(input.x) - joystickCenterX) <= kAxisDeadZone &&
      abs(static_cast<int>(input.y) - joystickCenterY) <= kAxisDeadZone;
}

bool updateActiveServos(const JoystickInput& input, float elapsedSeconds) {
  uint8_t xServo;
  uint8_t yServo;
  if (activeMode == ControlMode::ArmPositioning) {
    xServo = kBaseChannel;
    yServo = kShoulderChannel;
  } else {
    xServo = kElbowChannel;
    yServo = kGripperChannel;
  }

  const bool xChanged = moveServoFromAxis(
      xServo, input.x, joystickCenterX, elapsedSeconds);
  const bool yChanged = moveServoFromAxis(
      yServo, input.y, joystickCenterY, elapsedSeconds);
  return xChanged || yChanged;
}

void setup() {
  Serial.begin(115200);
  pinMode(kJoystickButtonPin, INPUT_PULLUP);
  stableButtonState = digitalRead(kJoystickButtonPin);
  lastRawButtonState = stableButtonState;

  if (!validServoSettings()) {
    printStartupError(
        "set independent angle, home, speed, and pulse limits for all four servos");
    return;
  }

  Wire.begin(D2, D1);
  if (!adc.begin(kAds1115Address, &Wire)) {
    printStartupError("ADS1115 not found at I2C address 0x48");
    return;
  }
  if (!pwm.begin()) {
    printStartupError("PCA9685 not found at I2C address 0x40");
    return;
  }
  adc.setGain(GAIN_ONE);
  pwm.setPWMFreq(kPwmFrequencyHz);
  delay(10);

  for (uint8_t channel = 0; channel < kServoCount; ++channel) {
    currentAngle[channel] = kServoSettings[channel].homeAngle;
    updatePca9685Output(channel, currentAngle[channel]);
  }

  calibrateJoystickCenter();
  waitingForNeutral = true;
  hardwareReady = true;
  lastInputAt = millis();
  lastMovementAt = lastInputAt;
  printStatus();
  Serial.println("INPUT,release joystick to arm controls");
}

void loop() {
  if (!hardwareReady) {
    yield();
    return;
  }

  const unsigned long now = millis();
  if (now - lastInputAt < kInputIntervalMs) {
    yield();
    return;
  }
  const float elapsedSeconds = min(
      (now - lastMovementAt) / 1000.0f,
      kMaxUpdateIntervalSeconds);
  lastInputAt = now;
  lastMovementAt = now;

  const JoystickInput input = readJoystickInputs();
  if (detectButtonPress(now)) {
    switchMode();
    return;
  }

  if (waitingForNeutral) {
    if (joystickIsCentered(input)) {
      waitingForNeutral = false;
      Serial.println("INPUT,controls enabled");
    } else {
      return;
    }
  }

  if (updateActiveServos(input, elapsedSeconds)) {
    printStatus();
  }
  yield();
}
