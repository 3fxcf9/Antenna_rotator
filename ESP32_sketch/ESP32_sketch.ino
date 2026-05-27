// WARNING: This is a WIP, only the AZ axis is working for now, and the code definitely needs cleanup
#include <Arduino.h>
#include "BluetoothSerial.h"
#include "FastAccelStepper.h"
#include "PIDController.h"
#include <Wire.h>
#include <AS5600.h>

// Multi-core
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

PIDController pidAZ(0.1f, 0.2f, 0.1f);

// Hardware config
const int FULL_STEPS_PER_REV = 200;
const int MICROSTEPPING = 16;
const int STEPS_PER_REV = FULL_STEPS_PER_REV * MICROSTEPPING;
const float GEAR_RATIO = 135.0;

// AZ pin setup
const int AZ_STEP = 12;
const int AZ_DIR = 14;
const int AZ_ENABLE = 27;

// Motion params
const float MAX_SPEED_HZ = 10.0f * STEPS_PER_REV;
const float ACCELERATION = 500.0;

AS5600 AZencoder;
BluetoothSerial SerialBT;
FastAccelStepperEngine engine;
FastAccelStepper *stepperAZ = nullptr;

float targetAZ = 0;
float targetEL = 0;
unsigned long previousPrint = 0;

float continuousAngleAZ = 0.0;
float prevRawAngleAZ = 0.0;

QueueHandle_t bluetoothQueue;

// Bluetooth Task (core 0)
void bluetoothTask(void *pvParameters) {
  char buffer[64];
  while (1) {
    if (SerialBT.available()) {
      size_t len = SerialBT.readBytesUntil('\n', buffer, sizeof(buffer) - 1);
      if (len > 0) {
        buffer[len] = '\0';  // Null-terminate
        xQueueSend(bluetoothQueue, buffer, portMAX_DELAY);
      }
    }
    vTaskDelay(1 / portTICK_PERIOD_MS);  // Yield to other tasks
  }
}

// Prevent angle reading jumps at 0deg
float getContinuousAngle(AS5600& encoder) {
  float rawAngle = encoder.readAngle() * (360.0f / 4096.0f);
  float delta = rawAngle - prevRawAngleAZ;

  if (delta > 180.0f) delta -= 360.0f;
  else if (delta < -180.0f) delta += 360.0f;

  continuousAngleAZ += delta;
  prevRawAngleAZ = rawAngle;
  return continuousAngleAZ / GEAR_RATIO;
}

unsigned long lastTargetChange = 0;
const unsigned long TARGET_CHANGE_INTERVAL = 30000;
const float TARGET_RANGE = 60.0;

void setup() {
  Serial.begin(115200);
  SerialBT.begin("ESP32_Rotator");

  // --- Create Queue for Bluetooth ---
  bluetoothQueue = xQueueCreate(10, 64);  // 10 messages, 64 bytes each

  // --- Start Bluetooth Task on Core 0 ---
  xTaskCreatePinnedToCore(
    bluetoothTask,   // function
    "BluetoothTask", // name
    2048,            // stack size
    NULL,            // parameters
    1,               // priority
    NULL,            // task handle
    0                // core nb
  );

  // AS5600
  Wire.begin();
  if (AZencoder.begin()) {
    float initialAngle = AZencoder.readAngle() * (360.0f / 4096.0f);
    targetAZ = initialAngle;
    Serial.print("Initial AZ angle: ");
    Serial.println(initialAngle);
    prevRawAngleAZ = initialAngle;
    continuousAngleAZ = initialAngle;
  } else {
    Serial.println("AZ AS5600 not detected. Check connections.");
    while (1);
  }

  // Steppers
  engine.init();
  stepperAZ = engine.stepperConnectToPin(AZ_STEP);
  if (stepperAZ) {
    stepperAZ->setDirectionPin(AZ_DIR, true, 20);
    stepperAZ->setEnablePin(AZ_ENABLE);
    stepperAZ->setAutoEnable(true);
    stepperAZ->setSpeedInHz(MAX_SPEED_HZ);
    stepperAZ->setAcceleration(ACCELERATION);
    stepperAZ->setCurrentPosition(0);
  } else {
    Serial.println("ERROR: Failed to initialize AZ stepper!");
  }
  lastTargetChange = millis();
}

void loop() {
  // Handle bluetooth
  char buffer[64];
  if (xQueueReceive(bluetoothQueue, buffer, 0) == pdTRUE) {
    parseAndSetTarget(String(buffer));
  }

  // Motor tracking
  updateTracking();
}

long angleToSteps(float angle) {
  return (long)((angle / 360.0f) * STEPS_PER_REV * GEAR_RATIO);
}

void parseAndSetTarget(String data) {
  if (data.startsWith("P")) {
    int firstSpace = data.indexOf(' ');
    int secondSpace = data.indexOf(' ', firstSpace + 1);
    if (firstSpace != -1 && secondSpace != -1) {
      float newTargetAZ = data.substring(firstSpace + 1, secondSpace).toFloat();
      float newTargetEL = data.substring(secondSpace + 1).toFloat();
      targetAZ = newTargetAZ;
      targetEL = newTargetEL;
    }
  }
}

void updateTracking() {
  unsigned long currentTime = millis();

  if (stepperAZ) {
    long targetStepsAZ = angleToSteps(targetAZ);
    float actualAngleAZ = getContinuousAngle(AZencoder);
    long actualStepsAZ = angleToSteps(actualAngleAZ);
    long errorStepsAZ = targetStepsAZ - actualStepsAZ;

    float speedAZ = pidAZ.compute(errorStepsAZ, currentTime);
    speedAZ = constrain(speedAZ, -MAX_SPEED_HZ, MAX_SPEED_HZ);

    if (currentTime - previousPrint > 100) {
      previousPrint = currentTime;
      Serial.print("(");
      Serial.print(currentTime);
      Serial.print(",");
      Serial.print(targetAZ);
      Serial.print(",");
      Serial.print(actualAngleAZ);
      Serial.print(",");
      Serial.print(speedAZ);
      Serial.println("),");
    }

    stepperAZ->setSpeedInHz(abs(speedAZ));
    if (speedAZ > 0) {
      stepperAZ->runBackward();
    } else if (speedAZ < 0) {
      stepperAZ->runForward();
    } else {
      stepperAZ->stopMove();
    }
  }
}
