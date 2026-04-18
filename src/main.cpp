#include <Arduino.h>

#include "stepperMotor.h"

namespace {
MotorInterface motor_interface;

constexpr MotorConfig kMotorConfigs[MotorInterface::kMaxMotors] = {
    {6, 7, 8, MotorInterface::kDefaultStepsPerRevolution},
    {3, 4, 5, MotorInterface::kDefaultStepsPerRevolution},
};

constexpr float kStartSpeedStepsPerSec = 50.0f;
constexpr float kAccelerationStepsPerSec = 150.0f;
constexpr float kMoveSpeedStepsPerSec = 700.0f;
constexpr MotionCurveParams kMoveCurve = {
    20.0f,   // start_speed_steps_per_sec
    20.0f,   // end_speed_steps_per_sec
    2000.0f, // accel_steps_per_sec2
    500.0f, // decel_steps_per_sec2
    0.5f,    // accel_shape_power
    2.0f,    // decel_shape_power
    -1.0f,   // accel_fraction_override (disabled)
    -1.0f,   // decel_fraction_override (disabled)
    0.20f,   // min_accel_fraction
    0.20f,   // min_decel_fraction
};

void WaitForMotionDone() {
    while (motor_interface.AnyBusy()) {
        delay(1);
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);

    if (!motor_interface.Begin(kMotorConfigs)) {
        Serial.println("MotorInterface init failed");
        while (true) {
            delay(1000);
        }
    }
    delay(1000);

    motor_interface.SetDebugLoggingEnabled(true);

    // Units:
    // SetAccelerationProfile(start_speed_steps_per_sec, acceleration_steps_per_sec)
    // Move(..., speed_steps_per_sec)
    motor_interface.SetAccelerationProfile(
        kMotor1, kStartSpeedStepsPerSec, kAccelerationStepsPerSec);
    motor_interface.SetAccelerationProfile(
        kMotor2, kStartSpeedStepsPerSec, kAccelerationStepsPerSec);

    // Relative test moves: -400 and +600 steps.
    delay(2000);

    motor_interface.MoveDegrees(kMotor1, -90, 45, kMoveCurve);
    motor_interface.MoveDegrees(kMotor2, 135, 135.0/2, kMoveCurve);
    WaitForMotionDone();
}

void loop() {
    delay(1000);
    motor_interface.MoveLinear(250, 0, 50, kMoveCurve);
    // delay(2000);
    // motor_interface.MoveDegrees(kMotor1, 90, 45, kMoveCurve);
    // motor_interface.MoveDegrees(kMotor2, -135, 100, kMoveCurve);
    // WaitForMotionDone();
    delay(1000);
    motor_interface.MoveLinear(125, 85, 50, kMoveCurve);
    // delay(2000);
}
