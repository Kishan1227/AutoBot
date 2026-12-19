
#include <Arduino.h>
#include <esp_arduino_version.h>

// Motor driver pins
#define IN1 12
#define IN2 13
#define IN3 14
#define IN4 15

const int pins[] = {IN1, IN2, IN3, IN4};

// PWM settings
const int freq = 1000;
const int res = 8;

// Corrected motor directions
const int LEFT_DIRECTION = -1;
const int RIGHT_DIRECTION = 1;

// Motor speed calibration
const float LEFT_GAIN = 1.0;
const float RIGHT_GAIN = 1.0;

// Safety timeout
const unsigned long TIMEOUT = 500;
unsigned long lastCommand = 0;

char buffer[40];
int pos = 0;
bool overflow = false;

// PWM control
void pwmWrite(int channel, int speed) {

  speed = constrain(speed, 0, 255);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pins[channel], speed);
#else
  ledcWrite(channel, speed);
#endif
}

// Motor control
void setMotors(int left, int right) {

  left = constrain(
    int(left * LEFT_GAIN), -255, 255
  );

  right = constrain(
    int(right * RIGHT_GAIN), -255, 255
  );

  left *= LEFT_DIRECTION;
  right *= RIGHT_DIRECTION;

  // LEFT MOTOR
  if (left >= 0) {
    pwmWrite(1, 0);
    pwmWrite(0, left);
  } else {
    pwmWrite(0, 0);
    pwmWrite(1, abs(left));
  }

  // RIGHT MOTOR
  if (right >= 0) {
    pwmWrite(3, 0);
    pwmWrite(2, right);
  } else {
    pwmWrite(2, 0);
    pwmWrite(3, abs(right));
  }
}

// Stop both motors
void stopMotors() {
  setMotors(0, 0);
}

void setup() {

  // Raspberry Pi UART communication
  // RX = GPIO3, TX = GPIO1
  Serial.begin(9600, SERIAL_8N1, 3, 1);

  for (int i = 0; i < 4; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
  }

  // Initialize PWM
  for (int i = 0; i < 4; i++) {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

    if (!ledcAttach(pins[i], freq, res)) {

      while (true) {
        delay(1000);
      }
    }

#else

    ledcSetup(i, freq, res);
    ledcAttachPin(pins[i], i);

#endif

    pwmWrite(i, 0);
  }

  stopMotors();

  lastCommand = millis();

  Serial.println("READY");
}

void loop() {

  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\n') {

      buffer[pos] = '\0';

      int left, right;
      char extra;

      // Receive left and right motor speeds
      if (!overflow &&
          sscanf(buffer, "%d,%d%c",
                 &left, &right, &extra) == 2 &&
          left >= -255 && left <= 255 &&
          right >= -255 && right <= 255) {

        setMotors(left, right);

        lastCommand = millis();

        Serial.println("OK");
      }

      pos = 0;
      overflow = false;

    } else if (c != '\r') {

      if (pos < sizeof(buffer) - 1) {
        buffer[pos++] = c;
      } else {
        overflow = true;
      }
    }

    if (millis() - lastCommand > TIMEOUT) {
      stopMotors();
    }
  }

  // Automatically stop if communication is lost
  if (millis() - lastCommand > TIMEOUT) {
    stopMotors();
  }

  delay(1);
}
