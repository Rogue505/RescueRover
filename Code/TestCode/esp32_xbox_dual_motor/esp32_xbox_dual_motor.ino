/*
  ESP32 (ESP-WROOM-32) + Xbox One controller -> 2 independent motor drivers

  Controls (tank style):
    Left stick  Y  -> Motor A speed/direction
    Right stick Y  -> Motor B speed/direction
    B button       -> Hold to brake both motors
    A button       -> Short rumble (test)

  Safety: both motors stop if the controller disconnects.

  Library : Bluepad32 (esp32_bluepad32 board package)
  Board   : "ESP32 Dev Module" under the esp32_bluepad32 group
  Works with both the older (2.x) and newer (3.x) Arduino-ESP32 PWM APIs.

  Wiring (L298N, TB6612FNG, DRV8833, BTS7960, etc.):
    Each motor uses two PWM pins (IN1 / IN2).
      Forward : IN1 = PWM, IN2 = 0
      Reverse : IN1 = 0,   IN2 = PWM

    Motor A driver:  IN1 -> GPIO 25   IN2 -> GPIO 26
    Motor B driver:  IN1 -> GPIO 27   IN2 -> GPIO 14

    L298N : leave the ENA/ENB jumpers on (always enabled).
    TB6612: tie STBY to 3.3V.
    ALWAYS connect ESP32 GND to the motor driver GND.
    Power motors from their own supply, NOT from the ESP32.
*/

#include <Bluepad32.h>

// ---------------- Pin configuration ----------------
const int MOTOR_A_IN1 = 25;
const int MOTOR_A_IN2 = 26;
const int MOTOR_B_IN1 = 27;
const int MOTOR_B_IN2 = 14;

// LEDC PWM channels (one per pin)
const int CH_A1 = 0;
const int CH_A2 = 1;
const int CH_B1 = 2;
const int CH_B2 = 3;

// ---------------- Motor / input tuning ----------------
const int PWM_FREQ        = 20000;  // 20 kHz (silent)
const int PWM_RESOLUTION  = 8;      // 8-bit -> duty 0..255
const int PWM_MAX         = 255;
const int STICK_DEADZONE  = 60;     // Bluepad32 axes range about -511..512
const int STICK_MAX       = 512;

// Flip these if a motor spins the wrong way
const bool INVERT_MOTOR_A = false;
const bool INVERT_MOTOR_B = false;

ControllerPtr myController = nullptr;

// ---------------- PWM compatibility layer ----------------

void pwmSetup(int pin, int channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, PWM_FREQ, PWM_RESOLUTION, channel);
#else
  ledcSetup(channel, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(pin, channel);
#endif
}

void pwmWrite(int channel, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, duty);
#else
  ledcWrite(channel, duty);
#endif
}

// ---------------- Motor helpers ----------------

// speed: -255 (full reverse) .. 0 (stop/coast) .. +255 (full forward)
void setMotor(int ch1, int ch2, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -PWM_MAX, PWM_MAX);

  if (speed > 0) {
    pwmWrite(ch1, speed);
    pwmWrite(ch2, 0);
  } else if (speed < 0) {
    pwmWrite(ch1, 0);
    pwmWrite(ch2, -speed);
  } else {
    pwmWrite(ch1, 0);
    pwmWrite(ch2, 0);  // coast
  }
}

void brakeMotor(int ch1, int ch2) {
  pwmWrite(ch1, PWM_MAX);
  pwmWrite(ch2, PWM_MAX);  // both high = brake on most H-bridges
}

void stopAllMotors() {
  setMotor(CH_A1, CH_A2, 0, false);
  setMotor(CH_B1, CH_B2, 0, false);
}

// Convert a stick axis (-511..512) to a motor speed (-255..255) with deadzone.
// Stick pushed up reports negative values, so we flip the sign.
int axisToSpeed(int axis) {
  int value = -axis;
  int magnitude = abs(value);
  if (magnitude < STICK_DEADZONE) return 0;

  magnitude = constrain(magnitude, STICK_DEADZONE, STICK_MAX);
  int speed = map(magnitude, STICK_DEADZONE, STICK_MAX, 0, PWM_MAX);
  return (value < 0) ? -speed : speed;
}

// ---------------- Bluepad32 callbacks ----------------

void onConnectedController(ControllerPtr ctl) {
  if (myController == nullptr) {
    Serial.printf("Controller connected: %s\n", ctl->getModelName().c_str());
    myController = ctl;
    ctl->playDualRumble(0, 250, 0x80, 0x40);  // quick buzz to confirm pairing
  } else {
    Serial.println("Controller connected, but one is already in use (ignored).");
  }
}

void onDisconnectedController(ControllerPtr ctl) {
  if (myController == ctl) {
    Serial.println("Controller disconnected - motors stopped.");
    myController = nullptr;
    stopAllMotors();
  }
}

// ---------------- Controller processing ----------------

void processController(ControllerPtr ctl) {
  // Brake takes priority
  if (ctl->b()) {
    brakeMotor(CH_A1, CH_A2);
    brakeMotor(CH_B1, CH_B2);
    return;
  }

  int speedA = axisToSpeed(ctl->axisY());   // left stick  Y
  int speedB = axisToSpeed(ctl->axisRY());  // right stick Y

  setMotor(CH_A1, CH_A2, speedA, INVERT_MOTOR_A);
  setMotor(CH_B1, CH_B2, speedB, INVERT_MOTOR_B);

  if (ctl->a()) {
    ctl->playDualRumble(0, 100, 0x40, 0x20);
  }

  // Uncomment to debug:
  // Serial.printf("A:%4d  B:%4d\n", speedA, speedB);
}

// ---------------- Arduino entry points ----------------

void setup() {
  Serial.begin(115200);
  Serial.printf("Bluepad32 firmware: %s\n", BP32.firmwareVersion());

  pwmSetup(MOTOR_A_IN1, CH_A1);
  pwmSetup(MOTOR_A_IN2, CH_A2);
  pwmSetup(MOTOR_B_IN1, CH_B1);
  pwmSetup(MOTOR_B_IN2, CH_B2);
  stopAllMotors();

  BP32.setup(&onConnectedController, &onDisconnectedController);

  // Uncomment ONCE if you have trouble pairing, then re-comment and re-upload.
  // BP32.forgetBluetoothKeys();

  BP32.enableVirtualDevice(false);

  Serial.println("Ready. Put the Xbox controller in pairing mode "
                 "(hold the sync button on top until the Xbox logo flashes fast).");
}

void loop() {
  bool dataUpdated = BP32.update();

  if (dataUpdated && myController && myController->isConnected() &&
      myController->hasData()) {
    processController(myController);
  }

  delay(10);  // keeps the Bluepad32 task and watchdog happy
}
