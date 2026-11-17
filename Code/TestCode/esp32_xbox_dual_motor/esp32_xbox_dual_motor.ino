/*
  ESP32 (ESP-WROOM-32) + Xbox One controller -> 4 motors (front + rear wheels)

  Controls (tank / skid-steer style):
    Left stick  Y  -> LEFT side  (front-left + rear-left motors)
    Right stick Y  -> RIGHT side (front-right + rear-right motors)
    B button       -> Hold to brake all motors
    A button       -> Short rumble (test)

  Safety: all motors stop if the controller disconnects.

  Library : Bluepad32 (esp32_bluepad32 board package)
  Board   : "ESP32 Dev Module" under the esp32_bluepad32 group
  Works with both the older (2.x) and newer (3.x) Arduino-ESP32 PWM APIs.

  Wiring - each motor uses two PWM pins (IN1 / IN2):
      Forward : IN1 = PWM, IN2 = 0
      Reverse : IN1 = 0,   IN2 = PWM

    Front-left  motor:  IN1 -> GPIO 25   IN2 -> GPIO 26
    Front-right motor:  IN1 -> GPIO 27   IN2 -> GPIO 14
    Rear-left   motor:  IN1 -> GPIO 16   IN2 -> GPIO 17
    Rear-right  motor:  IN1 -> GPIO 18   IN2 -> GPIO 19

    L298N : leave the ENA/ENB jumpers on (always enabled).
    TB6612: tie STBY to 3.3V.
    ALWAYS connect ESP32 GND to all motor driver GNDs.
    Power motors from their own supply, NOT from the ESP32.
*/

#include <Bluepad32.h>

// ---------------- Motor definition ----------------
struct Motor {
  int  pin1;      // IN1 pin
  int  pin2;      // IN2 pin
  int  ch1;       // LEDC PWM channel for IN1
  int  ch2;       // LEDC PWM channel for IN2
  bool invert;    // flip if the motor spins the wrong way
};

//                      pin1 pin2 ch1 ch2 invert
Motor leftFront  =    { 25,  26,  0,  1,  false };
Motor rightFront =    { 27,  14,  2,  3,  false };
Motor leftRear   =    { 16,  17,  4,  5,  false };
Motor rightRear  =    { 18,  19,  6,  7,  false };

// ---------------- Tuning ----------------
const int PWM_FREQ        = 20000;  // 20 kHz (silent)
const int PWM_RESOLUTION  = 8;      // 8-bit -> duty 0..255
const int PWM_MAX         = 255;
const int STICK_DEADZONE  = 60;     // Bluepad32 axes range about -511..512
const int STICK_MAX       = 512;

// Rear wheels run at this percentage of the front speed (use to match
// motors or reduce rear grip/scrub when turning). 100 = same as front.
const int REAR_SPEED_PERCENT = 100;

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

void motorBegin(const Motor &m) {
  pwmSetup(m.pin1, m.ch1);
  pwmSetup(m.pin2, m.ch2);
  pwmWrite(m.ch1, 0);
  pwmWrite(m.ch2, 0);
}

// speed: -255 (full reverse) .. 0 (stop/coast) .. +255 (full forward)
void motorSet(const Motor &m, int speed) {
  if (m.invert) speed = -speed;
  speed = constrain(speed, -PWM_MAX, PWM_MAX);

  if (speed > 0) {
    pwmWrite(m.ch1, speed);
    pwmWrite(m.ch2, 0);
  } else if (speed < 0) {
    pwmWrite(m.ch1, 0);
    pwmWrite(m.ch2, -speed);
  } else {
    pwmWrite(m.ch1, 0);
    pwmWrite(m.ch2, 0);  // coast
  }
}

void motorBrake(const Motor &m) {
  pwmWrite(m.ch1, PWM_MAX);
  pwmWrite(m.ch2, PWM_MAX);  // both high = brake on most H-bridges
}

void stopAllMotors() {
  motorSet(leftFront, 0);
  motorSet(rightFront, 0);
  motorSet(leftRear, 0);
  motorSet(rightRear, 0);
}

void brakeAllMotors() {
  motorBrake(leftFront);
  motorBrake(rightFront);
  motorBrake(leftRear);
  motorBrake(rightRear);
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
    brakeAllMotors();
    return;
  }

  int leftSpeed  = axisToSpeed(ctl->axisY());   // left stick  Y
  int rightSpeed = axisToSpeed(ctl->axisRY());  // right stick Y

  int leftRearSpeed  = leftSpeed  * REAR_SPEED_PERCENT / 100;
  int rightRearSpeed = rightSpeed * REAR_SPEED_PERCENT / 100;

  motorSet(leftFront,  leftSpeed);
  motorSet(leftRear,   leftRearSpeed);
  motorSet(rightFront, rightSpeed);
  motorSet(rightRear,  rightRearSpeed);

  if (ctl->a()) {
    ctl->playDualRumble(0, 100, 0x40, 0x20);
  }

  // Uncomment to debug:
  // Serial.printf("L:%4d  R:%4d\n", leftSpeed, rightSpeed);
}

// ---------------- Arduino entry points ----------------

void setup() {
  Serial.begin(115200);
  Serial.printf("Bluepad32 firmware: %s\n", BP32.firmwareVersion());

  motorBegin(leftFront);
  motorBegin(rightFront);
  motorBegin(leftRear);
  motorBegin(rightRear);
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
