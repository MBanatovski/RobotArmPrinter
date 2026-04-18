#ifndef STEPPER_MOTOR_H
#define STEPPER_MOTOR_H

#include <Arduino.h>
#include <FspTimer.h>

enum MotorId : uint8_t {
    kMotor1 = 0,
    kMotor2 = 1,
    kNumberOfMotors = 2
};

struct MotorConfig {
    uint8_t dir_pin;
    uint8_t step_pin;
    uint8_t enable_pin;
    uint16_t steps_per_revolution;
};

struct MotorState {
    int32_t current_position_steps;
    uint32_t step_target;
    uint32_t current_step_in_move;
    int8_t direction_sign;
    bool step_pin_level;
    bool is_idle;
    float cruise_speed_steps_per_sec;
    float start_speed_steps_per_sec;
    float end_speed_steps_per_sec;
    float accel_steps_per_sec2;
    float decel_steps_per_sec2;
    uint32_t accel_steps;
    uint32_t decel_steps;
    float accel_shape_power;
    float decel_shape_power;
};

struct MotionCurveParams {
    float start_speed_steps_per_sec;
    float end_speed_steps_per_sec;
    float accel_steps_per_sec2;
    float decel_steps_per_sec2;
    float accel_shape_power;
    float decel_shape_power;
    float accel_fraction_override;
    float decel_fraction_override;
    float min_accel_fraction;
    float min_decel_fraction;
};

struct CartesianPoint {
    float x_mm;
    float y_mm;
    bool reachable;
};

class MotorInterface {
public:
    static constexpr uint8_t kMaxMotors = kNumberOfMotors;
    static constexpr uint16_t kDefaultStepsPerRevolution = 1600;
    static constexpr float kLink1LengthMm = 250.0f;
    static constexpr float kLink2LengthMm = 245.0f;
    static MotionCurveParams DefaultMotionCurve();

    MotorInterface();
    bool Begin(const MotorConfig (&configs)[kMaxMotors]);
    void SetDebugLoggingEnabled(bool enabled);

    void SetAccelerationProfile(uint8_t motor_id,
                                float start_speed_steps_per_sec,
                                float acceleration_steps_per_sec);

    bool Move(uint8_t motor_id,
              int32_t delta_steps,
              float speed_degrees_per_sec,
              const MotionCurveParams &curve);
    bool MoveDegrees(uint8_t motor_id,
                     float delta_degrees,
                     float speed_degrees_per_sec,
                     const MotionCurveParams &curve);

    bool MoveTo(uint8_t motor_id,
                int32_t absolute_steps,
                float speed_degrees_per_sec,
                const MotionCurveParams &curve);
    bool MoveToDegrees(uint8_t motor_id,
                       float absolute_degrees,
                       float speed_degrees_per_sec,
                       const MotionCurveParams &curve);

    bool MoveLinear(float x_target_mm,
                    float y_target_mm,
                    float base_speed_degrees_per_sec,
                    const MotionCurveParams &curve,
                    uint16_t segments = 40,
                    bool elbow_up = true);

    void Stop(uint8_t motor_id);
    bool IsBusy(uint8_t motor_id) const;
    bool AnyBusy() const;

    int32_t CurrentStepPosition(uint8_t motor_id) const;
    float CurrentAngleDegrees(uint8_t motor_id) const;
    CartesianPoint GetCartesianCoordinates() const;

    MotorState GetMotorState(uint8_t motor_id) const;

private:
    struct MotorRuntime {
        MotorConfig config;
        FspTimer timer;
        MotorState state;
        MotionCurveParams default_curve;
        uint32_t commanded_steps;
        int32_t commanded_delta_steps;
        float move_start_x_mm;
        float move_start_y_mm;
        bool move_log_pending;
        bool initialized;
    };

    static MotorInterface *active_instance_;

    static void TimerCallback0(timer_callback_args_t *args);
    static void TimerCallback1(timer_callback_args_t *args);

    void OnTimerTick(uint8_t motor_id);

    bool IsMotorIdValid(uint8_t motor_id) const;
    void StopInternal(uint8_t motor_id, bool completed);
    bool StartMotion(uint8_t motor_id,
                     int32_t delta_steps,
                     float speed_degrees_per_sec,
                     const MotionCurveParams &curve);
    uint32_t IntervalForStep(const MotorRuntime &motor, uint32_t step_index) const;
    MotionCurveParams NormalizeCurve(const MotionCurveParams &curve, float cruise_speed_steps_per_sec) const;
    uint32_t RampStepsFromKinematics(float v_start, float v_target, float accel_steps_per_sec2) const;
    static float ComputeBlend(float t, float shape_power);
    int32_t NormalizeSteps(uint8_t motor_id, int32_t steps) const;
    static float NormalizeAngle(float angle_degrees);

    bool InverseKinematics(float x_mm,
                           float y_mm,
                           float &theta1_deg,
                           float &theta2_deg,
                           bool elbow_up) const;
    void ForwardKinematics(float theta1_deg, float theta2_deg, float &x_mm, float &y_mm) const;
    void LogMoveStart(uint8_t motor_id, float speed_degrees_per_sec);
    void LogMoveEnd(uint8_t motor_id, bool completed);

    MotorRuntime motors_[kMaxMotors];
    bool debug_logging_enabled_;
};

#endif
