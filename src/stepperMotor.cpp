#include "stepperMotor.h"

#include <math.h>

namespace {
constexpr uint32_t kMinIntervalUs = 40U;
constexpr float kPi = 3.14159265359f;
constexpr float kRadToDeg = 180.0f / kPi;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kMinSpeedStepsPerSec = 1.0f;
constexpr float kMaxSpeedStepsPerSec = 1000000.0f / static_cast<float>(kMinIntervalUs);
constexpr float kMinShapePower = 0.2f;
constexpr float kMaxShapePower = 6.0f;
constexpr float kLinearSampleSpacingMm = 0.10f;
constexpr uint32_t kMinLinearSamples = 64U;
constexpr uint32_t kMaxLinearSamples = 8000U;
constexpr uint32_t kLinearPoseLogStride = 40U;

float ClampSpeed(float speed_steps_per_sec) {
    if (speed_steps_per_sec < kMinSpeedStepsPerSec) {
        return kMinSpeedStepsPerSec;
    }
    if (speed_steps_per_sec > kMaxSpeedStepsPerSec) {
        return kMaxSpeedStepsPerSec;
    }
    return speed_steps_per_sec;
}

float ClampFraction(float value) {
    if (value < 0.0f) {
        return 0.0f;
    }
    if (value > 0.5f) {
        return 0.5f;
    }
    return value;
}

float ClampShapePower(float value) {
    if (value < kMinShapePower) {
        return kMinShapePower;
    }
    if (value > kMaxShapePower) {
        return kMaxShapePower;
    }
    return value;
}

float Wrap360(float angle_degrees) {
    float wrapped = fmodf(angle_degrees, 360.0f);
    if (wrapped < 0.0f) {
        wrapped += 360.0f;
    }
    return wrapped;
}

float WrapSigned180(float angle_degrees) {
    float wrapped = Wrap360(angle_degrees);
    if (wrapped > 180.0f) {
        wrapped -= 360.0f;
    }
    return wrapped;
}

float UnwrapAngleNear(float previous_unwrapped_deg, float current_wrapped_deg) {
    const float previous_wrapped_deg = fmodf(previous_unwrapped_deg, 360.0f);
    float delta = current_wrapped_deg - previous_wrapped_deg;
    if (delta > 180.0f) {
        delta -= 360.0f;
    } else if (delta < -180.0f) {
        delta += 360.0f;
    }
    return previous_unwrapped_deg + delta;
}

uint32_t AbsToU32(int32_t value) {
    if (value >= 0) {
        return static_cast<uint32_t>(value);
    }
    return static_cast<uint32_t>(-static_cast<int64_t>(value));
}

uint32_t SpeedToIntervalUs(float speed_steps_per_sec) {
    const float clamped_speed = ClampSpeed(speed_steps_per_sec);
    uint32_t interval_us = static_cast<uint32_t>(lroundf(1000000.0f / clamped_speed));
    if (interval_us < kMinIntervalUs) {
        interval_us = kMinIntervalUs;
    }
    return interval_us;
}

int32_t ShortestDeltaSteps(int32_t from_step, int32_t to_step, int32_t steps_per_rev) {
    int32_t delta = to_step - from_step;
    const int32_t half_turn = steps_per_rev / 2;
    if (delta > half_turn) {
        delta -= steps_per_rev;
    } else if (delta < -half_turn) {
        delta += steps_per_rev;
    }
    return delta;
}

float DegreesPerSecToStepsPerSec(float speed_degrees_per_sec, uint16_t steps_per_revolution) {
    const float steps_per_degree = static_cast<float>(steps_per_revolution) / 360.0f;
    return fabsf(speed_degrees_per_sec) * steps_per_degree;
}
}  // namespace

MotorInterface *MotorInterface::active_instance_ = nullptr;

MotionCurveParams MotorInterface::DefaultMotionCurve() {
    MotionCurveParams curve = {};
    curve.start_speed_steps_per_sec = 20.0f;
    curve.end_speed_steps_per_sec = 20.0f;
    curve.accel_steps_per_sec2 = 800.0f;
    curve.decel_steps_per_sec2 = 800.0f;
    curve.accel_shape_power = 1.0f;
    curve.decel_shape_power = 1.0f;
    curve.accel_fraction_override = -1.0f;  // Disabled.
    curve.decel_fraction_override = -1.0f;  // Disabled.
    curve.min_accel_fraction = 0.35f;
    curve.min_decel_fraction = 0.35f;
    return curve;
}

MotorInterface::MotorInterface() {
    debug_logging_enabled_ = true;
    const MotionCurveParams default_curve = DefaultMotionCurve();
    for (uint8_t i = 0; i < kMaxMotors; ++i) {
        motors_[i].config = {0U, 0U, 0U, kDefaultStepsPerRevolution};
        motors_[i].state = {
            0,
            0U,
            0U,
            1,
            false,
            true,
            100.0f,
            default_curve.start_speed_steps_per_sec,
            default_curve.end_speed_steps_per_sec,
            default_curve.accel_steps_per_sec2,
            default_curve.decel_steps_per_sec2,
            0U,
            0U,
            default_curve.accel_shape_power,
            default_curve.decel_shape_power,
        };
        motors_[i].default_curve = default_curve;
        motors_[i].commanded_steps = 0U;
        motors_[i].commanded_delta_steps = 0;
        motors_[i].move_start_x_mm = 0.0f;
        motors_[i].move_start_y_mm = 0.0f;
        motors_[i].move_log_pending = false;
        motors_[i].initialized = false;
    }
}

bool MotorInterface::Begin(const MotorConfig (&configs)[kMaxMotors]) {
    active_instance_ = this;

    for (uint8_t i = 0; i < kMaxMotors; ++i) {
        motors_[i].config = configs[i];
        if (motors_[i].config.steps_per_revolution == 0U) {
            motors_[i].config.steps_per_revolution = kDefaultStepsPerRevolution;
        }

        const MotionCurveParams default_curve = DefaultMotionCurve();
        motors_[i].default_curve = default_curve;
        motors_[i].state.current_position_steps = 0;
        motors_[i].state.step_target = 0U;
        motors_[i].state.current_step_in_move = 0U;
        motors_[i].state.direction_sign = 1;
        motors_[i].state.step_pin_level = false;
        motors_[i].state.is_idle = true;
        motors_[i].state.cruise_speed_steps_per_sec = 100.0f;
        motors_[i].state.start_speed_steps_per_sec = default_curve.start_speed_steps_per_sec;
        motors_[i].state.end_speed_steps_per_sec = default_curve.end_speed_steps_per_sec;
        motors_[i].state.accel_steps_per_sec2 = default_curve.accel_steps_per_sec2;
        motors_[i].state.decel_steps_per_sec2 = default_curve.decel_steps_per_sec2;
        motors_[i].state.accel_steps = 0U;
        motors_[i].state.decel_steps = 0U;
        motors_[i].state.accel_shape_power = default_curve.accel_shape_power;
        motors_[i].state.decel_shape_power = default_curve.decel_shape_power;
        motors_[i].commanded_steps = 0U;
        motors_[i].commanded_delta_steps = 0;
        motors_[i].move_start_x_mm = 0.0f;
        motors_[i].move_start_y_mm = 0.0f;
        motors_[i].move_log_pending = false;

        pinMode(motors_[i].config.dir_pin, OUTPUT);
        pinMode(motors_[i].config.step_pin, OUTPUT);
        pinMode(motors_[i].config.enable_pin, OUTPUT);

        digitalWrite(motors_[i].config.step_pin, LOW);
        digitalWrite(motors_[i].config.enable_pin, HIGH);

        uint8_t type = GPT_TIMER;
        const int8_t channel = FspTimer::get_available_timer(type);
        if (channel < 0) {
            return false;
        }

        GPTimerCbk_f callback = nullptr;
        if (i == kMotor1) {
            callback = TimerCallback0;
        } else if (i == kMotor2) {
            callback = TimerCallback1;
        } else {
            return false;
        }

        motors_[i].timer.begin(TIMER_MODE_PERIODIC, type, channel, 1000.0f, 1.0f, callback, nullptr);
        motors_[i].timer.setup_overflow_irq();
        motors_[i].timer.open();
        motors_[i].initialized = true;
    }

    return true;
}

void MotorInterface::SetDebugLoggingEnabled(bool enabled) {
    debug_logging_enabled_ = enabled;
}

void MotorInterface::SetAccelerationProfile(uint8_t motor_id,
                                            float start_speed_steps_per_sec,
                                            float acceleration_steps_per_sec) {
    if (!IsMotorIdValid(motor_id)) {
        return;
    }

    MotionCurveParams curve = motors_[motor_id].default_curve;
    curve.start_speed_steps_per_sec = ClampSpeed(fabsf(start_speed_steps_per_sec));
    curve.end_speed_steps_per_sec = curve.start_speed_steps_per_sec;

    const float accel = acceleration_steps_per_sec < 0.0f ? 0.0f : acceleration_steps_per_sec;
    curve.accel_steps_per_sec2 = accel;
    curve.decel_steps_per_sec2 = accel;
    motors_[motor_id].default_curve = curve;
}

bool MotorInterface::Move(uint8_t motor_id,
                          int32_t delta_steps,
                          float speed_degrees_per_sec,
                          const MotionCurveParams &curve) {
    return StartMotion(motor_id, delta_steps, speed_degrees_per_sec, curve);
}

bool MotorInterface::MoveDegrees(uint8_t motor_id,
                                 float delta_degrees,
                                 float speed_degrees_per_sec,
                                 const MotionCurveParams &curve) {
    if (!IsMotorIdValid(motor_id)) {
        return false;
    }
    const uint16_t spr = motors_[motor_id].config.steps_per_revolution;
    const int32_t delta_steps = static_cast<int32_t>(lroundf((delta_degrees * static_cast<float>(spr)) / 360.0f));
    return StartMotion(motor_id, delta_steps, speed_degrees_per_sec, curve);
}

bool MotorInterface::MoveTo(uint8_t motor_id,
                            int32_t absolute_steps,
                            float speed_degrees_per_sec,
                            const MotionCurveParams &curve) {
    if (!IsMotorIdValid(motor_id)) {
        return false;
    }

    const int32_t target = NormalizeSteps(motor_id, absolute_steps);
    const int32_t current = CurrentStepPosition(motor_id);
    const int32_t spr = static_cast<int32_t>(motors_[motor_id].config.steps_per_revolution);
    const int32_t delta = ShortestDeltaSteps(current, target, spr);

    return StartMotion(motor_id, delta, speed_degrees_per_sec, curve);
}

bool MotorInterface::MoveToDegrees(uint8_t motor_id,
                                   float absolute_degrees,
                                   float speed_degrees_per_sec,
                                   const MotionCurveParams &curve) {
    if (!IsMotorIdValid(motor_id)) {
        return false;
    }
    const float angle = NormalizeAngle(absolute_degrees);
    const uint16_t spr = motors_[motor_id].config.steps_per_revolution;
    int32_t absolute_steps = static_cast<int32_t>(lroundf((angle * static_cast<float>(spr)) / 360.0f));
    if (absolute_steps >= static_cast<int32_t>(spr)) {
        absolute_steps = 0;
    }
    return MoveTo(motor_id, absolute_steps, speed_degrees_per_sec, curve);
}

bool MotorInterface::MoveLinear(float x_target_mm,
                                float y_target_mm,
                                float base_speed_degrees_per_sec,
                                const MotionCurveParams &curve,
                                uint16_t segments,
                                bool elbow_up) {
    if (!motors_[kMotor1].initialized || !motors_[kMotor2].initialized) {
        return false;
    }
    if (AnyBusy()) {
        return false;
    }
    if (segments == 0U) {
        segments = 1U;
    }

    base_speed_degrees_per_sec = fabsf(base_speed_degrees_per_sec);
    if (base_speed_degrees_per_sec <= 0.0f) {
        return false;
    }

    const uint16_t spr1 = motors_[kMotor1].config.steps_per_revolution;
    const uint16_t spr2 = motors_[kMotor2].config.steps_per_revolution;
    const int32_t start_raw1 = motors_[kMotor1].state.current_position_steps;
    const int32_t start_raw2 = motors_[kMotor2].state.current_position_steps;

    const float start_theta1_deg = (static_cast<float>(start_raw1) * 360.0f) / static_cast<float>(spr1);
    const float start_theta2_deg = (static_cast<float>(start_raw2) * 360.0f) / static_cast<float>(spr2);

    CartesianPoint start_point = {0.0f, 0.0f, true};
    ForwardKinematics(start_theta1_deg, WrapSigned180(start_theta2_deg), start_point.x_mm, start_point.y_mm);

    const float dx = x_target_mm - start_point.x_mm;
    const float dy = y_target_mm - start_point.y_mm;
    const float distance_mm = sqrtf((dx * dx) + (dy * dy));
    if (distance_mm < 0.0001f) {
        return true;
    }

    uint32_t sample_count = static_cast<uint32_t>(ceilf(distance_mm / kLinearSampleSpacingMm));
    if (sample_count < static_cast<uint32_t>(segments)) {
        sample_count = static_cast<uint32_t>(segments);
    }
    if (sample_count < kMinLinearSamples) {
        sample_count = kMinLinearSamples;
    }
    if (sample_count > kMaxLinearSamples) {
        sample_count = kMaxLinearSamples;
    }

    auto sample_target_steps = [&](uint32_t sample_index,
                                   float &previous_unwrapped1_deg,
                                   float &previous_unwrapped2_deg,
                                   int32_t &target_raw1,
                                   int32_t &target_raw2) -> bool {
        const float t = static_cast<float>(sample_index) / static_cast<float>(sample_count);
        const float x = start_point.x_mm + (dx * t);
        const float y = start_point.y_mm + (dy * t);

        float theta1_wrapped_deg = 0.0f;
        float theta2_wrapped_deg = 0.0f;
        if (!InverseKinematics(x, y, theta1_wrapped_deg, theta2_wrapped_deg, elbow_up)) {
            return false;
        }

        const float theta1_unwrapped_deg = UnwrapAngleNear(previous_unwrapped1_deg, theta1_wrapped_deg);
        const float theta2_unwrapped_deg = UnwrapAngleNear(previous_unwrapped2_deg, theta2_wrapped_deg);

        target_raw1 = static_cast<int32_t>(
            lroundf((theta1_unwrapped_deg * static_cast<float>(spr1)) / 360.0f));
        target_raw2 = static_cast<int32_t>(
            lroundf((theta2_unwrapped_deg * static_cast<float>(spr2)) / 360.0f));

        previous_unwrapped1_deg = theta1_unwrapped_deg;
        previous_unwrapped2_deg = theta2_unwrapped_deg;
        return true;
    };

    // Preview pass: validate full IK path and compute step-domain budget.
    float preview_unwrapped1_deg = start_theta1_deg;
    float preview_unwrapped2_deg = start_theta2_deg;
    int32_t preview_prev_raw1 = start_raw1;
    int32_t preview_prev_raw2 = start_raw2;
    uint32_t total_major_steps = 0U;
    uint32_t total_axis1_steps = 0U;
    uint32_t total_axis2_steps = 0U;

    for (uint32_t sample = 1U; sample <= sample_count; ++sample) {
        int32_t target_raw1 = 0;
        int32_t target_raw2 = 0;
        if (!sample_target_steps(sample,
                                 preview_unwrapped1_deg,
                                 preview_unwrapped2_deg,
                                 target_raw1,
                                 target_raw2)) {
            return false;
        }

        const int32_t delta1 = target_raw1 - preview_prev_raw1;
        const int32_t delta2 = target_raw2 - preview_prev_raw2;
        const uint32_t s1 = AbsToU32(delta1);
        const uint32_t s2 = AbsToU32(delta2);
        const uint32_t major = s1 > s2 ? s1 : s2;

        total_axis1_steps += s1;
        total_axis2_steps += s2;
        total_major_steps += major;

        preview_prev_raw1 = target_raw1;
        preview_prev_raw2 = target_raw2;
    }

    if (total_major_steps == 0U) {
        return true;
    }

    const uint16_t fastest_axis_spr = spr1 > spr2 ? spr1 : spr2;
    float cruise_steps_per_sec = DegreesPerSecToStepsPerSec(base_speed_degrees_per_sec, fastest_axis_spr);
    cruise_steps_per_sec = ClampSpeed(cruise_steps_per_sec);

    MotionCurveParams use_curve = NormalizeCurve(curve, cruise_steps_per_sec);
    uint32_t accel_steps = RampStepsFromKinematics(
        use_curve.start_speed_steps_per_sec, cruise_steps_per_sec, use_curve.accel_steps_per_sec2);
    uint32_t decel_steps = RampStepsFromKinematics(
        use_curve.end_speed_steps_per_sec, cruise_steps_per_sec, use_curve.decel_steps_per_sec2);

    if (use_curve.accel_fraction_override >= 0.0f) {
        accel_steps = static_cast<uint32_t>(
            lroundf(static_cast<float>(total_major_steps) * use_curve.accel_fraction_override));
    }
    if (use_curve.decel_fraction_override >= 0.0f) {
        decel_steps = static_cast<uint32_t>(
            lroundf(static_cast<float>(total_major_steps) * use_curve.decel_fraction_override));
    }

    const uint32_t min_accel_steps = static_cast<uint32_t>(
        lroundf(static_cast<float>(total_major_steps) * use_curve.min_accel_fraction));
    const uint32_t min_decel_steps = static_cast<uint32_t>(
        lroundf(static_cast<float>(total_major_steps) * use_curve.min_decel_fraction));
    if (accel_steps < min_accel_steps) {
        accel_steps = min_accel_steps;
    }
    if (decel_steps < min_decel_steps) {
        decel_steps = min_decel_steps;
    }
    if (accel_steps > total_major_steps) {
        accel_steps = total_major_steps;
    }
    if (decel_steps > total_major_steps) {
        decel_steps = total_major_steps;
    }

    if (accel_steps + decel_steps > total_major_steps) {
        const float scale = static_cast<float>(total_major_steps) /
                            static_cast<float>(accel_steps + decel_steps);
        accel_steps = static_cast<uint32_t>(lroundf(static_cast<float>(accel_steps) * scale));
        decel_steps = static_cast<uint32_t>(lroundf(static_cast<float>(decel_steps) * scale));
        while (accel_steps + decel_steps > total_major_steps) {
            if (accel_steps >= decel_steps && accel_steps > 0U) {
                --accel_steps;
            } else if (decel_steps > 0U) {
                --decel_steps;
            } else {
                break;
            }
        }
    }

    auto speed_for_global_step = [&](uint32_t global_step_idx) -> float {
        if (total_major_steps <= 1U) {
            return cruise_steps_per_sec;
        }
        if (accel_steps >= 2U && global_step_idx < accel_steps) {
            const float t = static_cast<float>(global_step_idx) / static_cast<float>(accel_steps - 1U);
            const float b = ComputeBlend(t, use_curve.accel_shape_power);
            return (use_curve.start_speed_steps_per_sec * (1.0f - b)) + (cruise_steps_per_sec * b);
        }
        if (decel_steps >= 2U) {
            const uint32_t decel_start = total_major_steps - decel_steps;
            if (global_step_idx >= decel_start) {
                const uint32_t decel_idx = global_step_idx - decel_start;
                const float t = static_cast<float>(decel_idx) / static_cast<float>(decel_steps - 1U);
                const float b = ComputeBlend(t, use_curve.decel_shape_power);
                return (cruise_steps_per_sec * (1.0f - b)) + (use_curve.end_speed_steps_per_sec * b);
            }
        }
        return cruise_steps_per_sec;
    };

    motors_[kMotor1].state.step_target = total_axis1_steps;
    motors_[kMotor2].state.step_target = total_axis2_steps;
    motors_[kMotor1].state.current_step_in_move = 0U;
    motors_[kMotor2].state.current_step_in_move = 0U;
    motors_[kMotor1].state.cruise_speed_steps_per_sec = cruise_steps_per_sec;
    motors_[kMotor2].state.cruise_speed_steps_per_sec = cruise_steps_per_sec;
    motors_[kMotor1].state.start_speed_steps_per_sec = use_curve.start_speed_steps_per_sec;
    motors_[kMotor2].state.start_speed_steps_per_sec = use_curve.start_speed_steps_per_sec;
    motors_[kMotor1].state.end_speed_steps_per_sec = use_curve.end_speed_steps_per_sec;
    motors_[kMotor2].state.end_speed_steps_per_sec = use_curve.end_speed_steps_per_sec;
    motors_[kMotor1].state.accel_steps_per_sec2 = use_curve.accel_steps_per_sec2;
    motors_[kMotor2].state.accel_steps_per_sec2 = use_curve.accel_steps_per_sec2;
    motors_[kMotor1].state.decel_steps_per_sec2 = use_curve.decel_steps_per_sec2;
    motors_[kMotor2].state.decel_steps_per_sec2 = use_curve.decel_steps_per_sec2;
    motors_[kMotor1].state.accel_shape_power = use_curve.accel_shape_power;
    motors_[kMotor2].state.accel_shape_power = use_curve.accel_shape_power;
    motors_[kMotor1].state.decel_shape_power = use_curve.decel_shape_power;
    motors_[kMotor2].state.decel_shape_power = use_curve.decel_shape_power;

    digitalWrite(motors_[kMotor1].config.enable_pin, LOW);
    digitalWrite(motors_[kMotor2].config.enable_pin, LOW);
    digitalWrite(motors_[kMotor1].config.step_pin, LOW);
    digitalWrite(motors_[kMotor2].config.step_pin, LOW);
    motors_[kMotor1].state.step_pin_level = false;
    motors_[kMotor2].state.step_pin_level = false;
    motors_[kMotor1].state.is_idle = false;
    motors_[kMotor2].state.is_idle = false;

    if (debug_logging_enabled_) {
        Serial.print("[LINEAR START] from=(");
        Serial.print(start_point.x_mm, 3);
        Serial.print(", ");
        Serial.print(start_point.y_mm, 3);
        Serial.print(") to=(");
        Serial.print(x_target_mm, 3);
        Serial.print(", ");
        Serial.print(y_target_mm, 3);
        Serial.print(") samples=");
        Serial.print(sample_count);
        Serial.print(" major_steps=");
        Serial.println(total_major_steps);
    }

    auto linear_cleanup = [&]() {
        digitalWrite(motors_[kMotor1].config.step_pin, LOW);
        digitalWrite(motors_[kMotor2].config.step_pin, LOW);
        digitalWrite(motors_[kMotor1].config.enable_pin, HIGH);
        digitalWrite(motors_[kMotor2].config.enable_pin, HIGH);
        motors_[kMotor1].state.step_pin_level = false;
        motors_[kMotor2].state.step_pin_level = false;
        motors_[kMotor1].state.is_idle = true;
        motors_[kMotor2].state.is_idle = true;
    };

    // Execution pass: same sampling as preview, coordinated in step domain.
    float exec_unwrapped1_deg = start_theta1_deg;
    float exec_unwrapped2_deg = start_theta2_deg;
    int32_t exec_prev_raw1 = start_raw1;
    int32_t exec_prev_raw2 = start_raw2;
    uint32_t global_step_idx = 0U;

    for (uint32_t sample = 1U; sample <= sample_count; ++sample) {
        int32_t target_raw1 = 0;
        int32_t target_raw2 = 0;
        if (!sample_target_steps(sample, exec_unwrapped1_deg, exec_unwrapped2_deg, target_raw1, target_raw2)) {
            linear_cleanup();
            return false;
        }

        const int32_t delta1 = target_raw1 - exec_prev_raw1;
        const int32_t delta2 = target_raw2 - exec_prev_raw2;
        const uint32_t s1 = AbsToU32(delta1);
        const uint32_t s2 = AbsToU32(delta2);
        const uint32_t major = s1 > s2 ? s1 : s2;
        if (major == 0U) {
            exec_prev_raw1 = target_raw1;
            exec_prev_raw2 = target_raw2;
            continue;
        }

        const int8_t dir1 = delta1 >= 0 ? 1 : -1;
        const int8_t dir2 = delta2 >= 0 ? 1 : -1;
        if (s1 > 0U) {
            digitalWrite(motors_[kMotor1].config.dir_pin, dir1 > 0 ? HIGH : LOW);
        }
        if (s2 > 0U) {
            digitalWrite(motors_[kMotor2].config.dir_pin, dir2 > 0 ? HIGH : LOW);
        }

        uint32_t acc1 = 0U;
        uint32_t acc2 = 0U;
        for (uint32_t i = 0U; i < major; ++i) {
            bool step1 = false;
            bool step2 = false;

            acc1 += s1;
            if (acc1 >= major) {
                acc1 -= major;
                step1 = (s1 > 0U);
            }

            acc2 += s2;
            if (acc2 >= major) {
                acc2 -= major;
                step2 = (s2 > 0U);
            }

            const float speed = speed_for_global_step(global_step_idx);
            const uint32_t interval_us = SpeedToIntervalUs(speed);
            const uint32_t high_us = interval_us / 2U;
            const uint32_t low_us = interval_us - high_us;

            if (step1) {
                digitalWrite(motors_[kMotor1].config.step_pin, HIGH);
            }
            if (step2) {
                digitalWrite(motors_[kMotor2].config.step_pin, HIGH);
            }
            if (high_us > 0U) {
                delayMicroseconds(high_us);
            }

            if (step1) {
                digitalWrite(motors_[kMotor1].config.step_pin, LOW);
                motors_[kMotor1].state.current_position_steps += dir1;
                ++motors_[kMotor1].state.current_step_in_move;
            }
            if (step2) {
                digitalWrite(motors_[kMotor2].config.step_pin, LOW);
                motors_[kMotor2].state.current_position_steps += dir2;
                ++motors_[kMotor2].state.current_step_in_move;
            }
            if (low_us > 0U) {
                delayMicroseconds(low_us);
            }

            if (debug_logging_enabled_ && (global_step_idx % kLinearPoseLogStride == 0U)) {
                const CartesianPoint pose = GetCartesianCoordinates();
                float j1 = CurrentAngleDegrees(kMotor1);
                float j2 = CurrentAngleDegrees(kMotor2);
                if (j2 > 180.0f) {
                    j2 -= 360.0f;
                }
                Serial.print("[POSE] cart=(");
                Serial.print(pose.x_mm, 3);
                Serial.print(", ");
                Serial.print(pose.y_mm, 3);
                Serial.print(") joints_deg=(");
                Serial.print(j1, 3);
                Serial.print(", ");
                Serial.print(j2, 3);
                Serial.println(")");
            }

            ++global_step_idx;
        }

        exec_prev_raw1 = target_raw1;
        exec_prev_raw2 = target_raw2;
    }

    linear_cleanup();

    if (debug_logging_enabled_) {
        const CartesianPoint end_point = GetCartesianCoordinates();
        Serial.print("[LINEAR END] at=(");
        Serial.print(end_point.x_mm, 3);
        Serial.print(", ");
        Serial.print(end_point.y_mm, 3);
        Serial.print(") major_steps=");
        Serial.println(global_step_idx);
    }

    return true;
}

void MotorInterface::Stop(uint8_t motor_id) {
    StopInternal(motor_id, false);
}

void MotorInterface::StopInternal(uint8_t motor_id, bool completed) {
    if (!IsMotorIdValid(motor_id)) {
        return;
    }

    motors_[motor_id].timer.stop();
    motors_[motor_id].state.is_idle = true;
    motors_[motor_id].state.step_pin_level = false;
    digitalWrite(motors_[motor_id].config.step_pin, LOW);
    digitalWrite(motors_[motor_id].config.enable_pin, HIGH);
    LogMoveEnd(motor_id, completed);
}

bool MotorInterface::IsBusy(uint8_t motor_id) const {
    if (!IsMotorIdValid(motor_id)) {
        return false;
    }
    return !motors_[motor_id].state.is_idle;
}

bool MotorInterface::AnyBusy() const {
    for (uint8_t i = 0; i < kMaxMotors; ++i) {
        if (!motors_[i].state.is_idle) {
            return true;
        }
    }
    return false;
}

int32_t MotorInterface::CurrentStepPosition(uint8_t motor_id) const {
    if (!IsMotorIdValid(motor_id)) {
        return 0;
    }
    noInterrupts();
    const int32_t position = motors_[motor_id].state.current_position_steps;
    interrupts();
    return NormalizeSteps(motor_id, position);
}

float MotorInterface::CurrentAngleDegrees(uint8_t motor_id) const {
    if (!IsMotorIdValid(motor_id)) {
        return 0.0f;
    }
    const int32_t steps = CurrentStepPosition(motor_id);
    const uint16_t spr = motors_[motor_id].config.steps_per_revolution;
    return (static_cast<float>(steps) * 360.0f) / static_cast<float>(spr);
}

CartesianPoint MotorInterface::GetCartesianCoordinates() const {
    CartesianPoint point = {0.0f, 0.0f, false};

    const float theta1_deg = CurrentAngleDegrees(kMotor1);
    float theta2_deg = CurrentAngleDegrees(kMotor2);
    if (theta2_deg > 180.0f) {
        theta2_deg -= 360.0f;
    }

    ForwardKinematics(theta1_deg, theta2_deg, point.x_mm, point.y_mm);
    point.reachable = true;
    return point;
}

MotorState MotorInterface::GetMotorState(uint8_t motor_id) const {
    MotorState out = {};
    if (!IsMotorIdValid(motor_id)) {
        return out;
    }
    noInterrupts();
    out = motors_[motor_id].state;
    interrupts();
    return out;
}

void MotorInterface::TimerCallback0(timer_callback_args_t *args) {
    (void)args;
    if (active_instance_ != nullptr) {
        active_instance_->OnTimerTick(kMotor1);
    }
}

void MotorInterface::TimerCallback1(timer_callback_args_t *args) {
    (void)args;
    if (active_instance_ != nullptr) {
        active_instance_->OnTimerTick(kMotor2);
    }
}

void MotorInterface::OnTimerTick(uint8_t motor_id) {
    if (!IsMotorIdValid(motor_id)) {
        return;
    }

    MotorRuntime &motor = motors_[motor_id];
    motor.state.step_pin_level = !motor.state.step_pin_level;
    digitalWrite(motor.config.step_pin, motor.state.step_pin_level ? HIGH : LOW);

    if (!motor.state.step_pin_level) {
        return;
    }

    ++motor.state.current_step_in_move;
    motor.state.current_position_steps += motor.state.direction_sign;

    if (motor.state.current_step_in_move >= motor.state.step_target) {
        StopInternal(motor_id, true);
        return;
    }

    const uint32_t next_interval_us = IntervalForStep(motor, motor.state.current_step_in_move);
    motor.timer.set_period_us(next_interval_us / 2U);
}

bool MotorInterface::IsMotorIdValid(uint8_t motor_id) const {
    return motor_id < kMaxMotors;
}

bool MotorInterface::StartMotion(uint8_t motor_id,
                                 int32_t delta_steps,
                                 float speed_degrees_per_sec,
                                 const MotionCurveParams &curve) {
    if (!IsMotorIdValid(motor_id)) {
        return false;
    }

    MotorRuntime &motor = motors_[motor_id];
    if (!motor.initialized) {
        return false;
    }

    if (!motor.state.is_idle) {
        return false;
    }

    if (delta_steps == 0) {
        return true;
    }

    float speed_steps_per_sec =
        DegreesPerSecToStepsPerSec(speed_degrees_per_sec, motor.config.steps_per_revolution);
    speed_steps_per_sec = fabsf(speed_steps_per_sec);
    if (speed_steps_per_sec < kMinSpeedStepsPerSec) {
        return false;
    }

    uint32_t magnitude_steps = 0U;
    if (delta_steps > 0) {
        motor.state.direction_sign = 1;
        magnitude_steps = static_cast<uint32_t>(delta_steps);
    } else {
        motor.state.direction_sign = -1;
        magnitude_steps = static_cast<uint32_t>(-static_cast<int64_t>(delta_steps));
    }

    digitalWrite(motor.config.dir_pin, motor.state.direction_sign > 0 ? HIGH : LOW);
    digitalWrite(motor.config.enable_pin, LOW);
    digitalWrite(motor.config.step_pin, LOW);
    motor.state.step_pin_level = false;

    motor.state.cruise_speed_steps_per_sec = ClampSpeed(speed_steps_per_sec);
    motor.state.step_target = magnitude_steps;
    motor.state.current_step_in_move = 0U;
    motor.commanded_steps = magnitude_steps;
    motor.commanded_delta_steps = delta_steps;

    const CartesianPoint start_point = GetCartesianCoordinates();
    motor.move_start_x_mm = start_point.x_mm;
    motor.move_start_y_mm = start_point.y_mm;
    motor.move_log_pending = true;

    MotionCurveParams use_curve = NormalizeCurve(curve, motor.state.cruise_speed_steps_per_sec);
    motor.state.start_speed_steps_per_sec = use_curve.start_speed_steps_per_sec;
    motor.state.end_speed_steps_per_sec = use_curve.end_speed_steps_per_sec;
    motor.state.accel_steps_per_sec2 = use_curve.accel_steps_per_sec2;
    motor.state.decel_steps_per_sec2 = use_curve.decel_steps_per_sec2;
    motor.state.accel_shape_power = use_curve.accel_shape_power;
    motor.state.decel_shape_power = use_curve.decel_shape_power;

    uint32_t accel_steps = RampStepsFromKinematics(
        motor.state.start_speed_steps_per_sec,
        motor.state.cruise_speed_steps_per_sec,
        motor.state.accel_steps_per_sec2);
    uint32_t decel_steps = RampStepsFromKinematics(
        motor.state.end_speed_steps_per_sec,
        motor.state.cruise_speed_steps_per_sec,
        motor.state.decel_steps_per_sec2);

    if (use_curve.accel_fraction_override >= 0.0f) {
        accel_steps = static_cast<uint32_t>(
            lroundf(static_cast<float>(motor.state.step_target) * use_curve.accel_fraction_override));
    }
    if (use_curve.decel_fraction_override >= 0.0f) {
        decel_steps = static_cast<uint32_t>(
            lroundf(static_cast<float>(motor.state.step_target) * use_curve.decel_fraction_override));
    }

    const uint32_t min_accel_steps = static_cast<uint32_t>(
        lroundf(static_cast<float>(motor.state.step_target) * use_curve.min_accel_fraction));
    const uint32_t min_decel_steps = static_cast<uint32_t>(
        lroundf(static_cast<float>(motor.state.step_target) * use_curve.min_decel_fraction));

    if (accel_steps < min_accel_steps) {
        accel_steps = min_accel_steps;
    }
    if (decel_steps < min_decel_steps) {
        decel_steps = min_decel_steps;
    }
    if (accel_steps > motor.state.step_target) {
        accel_steps = motor.state.step_target;
    }
    if (decel_steps > motor.state.step_target) {
        decel_steps = motor.state.step_target;
    }

    if (accel_steps + decel_steps > motor.state.step_target) {
        const float scale =
            static_cast<float>(motor.state.step_target) / static_cast<float>(accel_steps + decel_steps);
        accel_steps = static_cast<uint32_t>(lroundf(static_cast<float>(accel_steps) * scale));
        decel_steps = static_cast<uint32_t>(lroundf(static_cast<float>(decel_steps) * scale));
        while (accel_steps + decel_steps > motor.state.step_target) {
            if (accel_steps >= decel_steps && accel_steps > 0U) {
                --accel_steps;
            } else if (decel_steps > 0U) {
                --decel_steps;
            } else {
                break;
            }
        }
    }

    motor.state.accel_steps = accel_steps;
    motor.state.decel_steps = decel_steps;
    motor.state.is_idle = false;

    const uint32_t initial_interval_us = IntervalForStep(motor, 0U);
    motor.timer.set_period_us(initial_interval_us / 2U);
    motor.timer.start();
    LogMoveStart(motor_id, speed_degrees_per_sec);
    return true;
}

uint32_t MotorInterface::IntervalForStep(const MotorRuntime &motor, uint32_t step_index) const {
    const float cruise_speed = ClampSpeed(motor.state.cruise_speed_steps_per_sec);
    const float start_speed = ClampSpeed(motor.state.start_speed_steps_per_sec);
    const float end_speed = ClampSpeed(motor.state.end_speed_steps_per_sec);

    if (motor.state.step_target <= 1U) {
        return SpeedToIntervalUs(cruise_speed);
    }

    float speed_steps_per_sec = cruise_speed;
    if (motor.state.accel_steps >= 2U && step_index < motor.state.accel_steps) {
        const float t = static_cast<float>(step_index) / static_cast<float>(motor.state.accel_steps - 1U);
        const float blend = ComputeBlend(t, motor.state.accel_shape_power);
        speed_steps_per_sec = (start_speed * (1.0f - blend)) + (cruise_speed * blend);
    } else if (motor.state.decel_steps >= 2U) {
        const uint32_t decel_start_step = motor.state.step_target - motor.state.decel_steps;
        if (step_index >= decel_start_step) {
            const uint32_t decel_index = step_index - decel_start_step;
            const float t = static_cast<float>(decel_index) / static_cast<float>(motor.state.decel_steps - 1U);
            const float blend = ComputeBlend(t, motor.state.decel_shape_power);
            speed_steps_per_sec = (cruise_speed * (1.0f - blend)) + (end_speed * blend);
        }
    }

    return SpeedToIntervalUs(speed_steps_per_sec);
}

MotionCurveParams MotorInterface::NormalizeCurve(const MotionCurveParams &curve,
                                                 float cruise_speed_steps_per_sec) const {
    MotionCurveParams out = curve;

    out.start_speed_steps_per_sec = ClampSpeed(fabsf(out.start_speed_steps_per_sec));
    out.end_speed_steps_per_sec = ClampSpeed(fabsf(out.end_speed_steps_per_sec));
    const float cruise = ClampSpeed(cruise_speed_steps_per_sec);
    if (out.start_speed_steps_per_sec > cruise) {
        out.start_speed_steps_per_sec = cruise;
    }
    if (out.end_speed_steps_per_sec > cruise) {
        out.end_speed_steps_per_sec = cruise;
    }

    if (out.accel_steps_per_sec2 < 0.0f) {
        out.accel_steps_per_sec2 = 0.0f;
    }
    if (out.decel_steps_per_sec2 < 0.0f) {
        out.decel_steps_per_sec2 = 0.0f;
    }

    out.accel_shape_power = ClampShapePower(out.accel_shape_power);
    out.decel_shape_power = ClampShapePower(out.decel_shape_power);

    if (out.accel_fraction_override >= 0.0f) {
        out.accel_fraction_override = ClampFraction(out.accel_fraction_override);
    }
    if (out.decel_fraction_override >= 0.0f) {
        out.decel_fraction_override = ClampFraction(out.decel_fraction_override);
    }

    out.min_accel_fraction = ClampFraction(out.min_accel_fraction);
    out.min_decel_fraction = ClampFraction(out.min_decel_fraction);
    return out;
}

uint32_t MotorInterface::RampStepsFromKinematics(float v_start,
                                                 float v_target,
                                                 float accel_steps_per_sec2) const {
    if (accel_steps_per_sec2 <= 0.0f) {
        return 0U;
    }
    if (v_target <= v_start) {
        return 0U;
    }
    const float dist_steps = ((v_target * v_target) - (v_start * v_start)) / (2.0f * accel_steps_per_sec2);
    if (dist_steps <= 0.0f) {
        return 0U;
    }
    return static_cast<uint32_t>(lroundf(dist_steps));
}

float MotorInterface::ComputeBlend(float t, float shape_power) {
    float clamped_t = t;
    if (clamped_t < 0.0f) {
        clamped_t = 0.0f;
    }
    if (clamped_t > 1.0f) {
        clamped_t = 1.0f;
    }

    const float base = 0.5f - (0.5f * cosf(kPi * clamped_t));
    const float power = ClampShapePower(shape_power);
    return powf(base, power);
}

int32_t MotorInterface::NormalizeSteps(uint8_t motor_id, int32_t steps) const {
    if (!IsMotorIdValid(motor_id)) {
        return 0;
    }
    const int32_t spr = static_cast<int32_t>(motors_[motor_id].config.steps_per_revolution);
    int32_t normalized = steps % spr;
    if (normalized < 0) {
        normalized += spr;
    }
    return normalized;
}

float MotorInterface::NormalizeAngle(float angle_degrees) {
    return Wrap360(angle_degrees);
}

bool MotorInterface::InverseKinematics(float x_mm,
                                       float y_mm,
                                       float &theta1_deg,
                                       float &theta2_deg,
                                       bool elbow_up) const {
    const float l1 = kLink1LengthMm;
    const float l2 = kLink2LengthMm;

    const float r2 = (x_mm * x_mm) + (y_mm * y_mm);
    float cos_theta2 = (r2 - (l1 * l1) - (l2 * l2)) / (2.0f * l1 * l2);
    if (cos_theta2 < -1.0f || cos_theta2 > 1.0f) {
        return false;
    }
    if (cos_theta2 > 1.0f) {
        cos_theta2 = 1.0f;
    }
    if (cos_theta2 < -1.0f) {
        cos_theta2 = -1.0f;
    }

    float sin_theta2 = sqrtf(1.0f - (cos_theta2 * cos_theta2));
    if (!elbow_up) {
        sin_theta2 = -sin_theta2;
    }

    const float theta2 = atan2f(sin_theta2, cos_theta2);
    const float k1 = l1 + (l2 * cos_theta2);
    const float k2 = l2 * sin_theta2;
    const float theta1 = atan2f(y_mm, x_mm) - atan2f(k2, k1);

    theta1_deg = NormalizeAngle(theta1 * kRadToDeg);
    theta2_deg = NormalizeAngle(theta2 * kRadToDeg);
    return true;
}

void MotorInterface::ForwardKinematics(float theta1_deg, float theta2_deg, float &x_mm, float &y_mm) const {
    const float t1 = theta1_deg * kDegToRad;
    const float t2 = theta2_deg * kDegToRad;
    const float t12 = t1 + t2;

    x_mm = (kLink1LengthMm * cosf(t1)) + (kLink2LengthMm * cosf(t12));
    y_mm = (kLink1LengthMm * sinf(t1)) + (kLink2LengthMm * sinf(t12));
}

void MotorInterface::LogMoveStart(uint8_t motor_id, float speed_degrees_per_sec) {
    if (!debug_logging_enabled_ || !IsMotorIdValid(motor_id)) {
        return;
    }
    const MotorRuntime &motor = motors_[motor_id];
    Serial.print("[MOVE START] motor=");
    Serial.print(static_cast<int>(motor_id));
    Serial.print(" delta_steps=");
    Serial.print(motor.commanded_delta_steps);
    Serial.print(" target_steps=");
    Serial.print(motor.commanded_steps);
    Serial.print(" cruise_deg_s=");
    Serial.print(speed_degrees_per_sec, 3);
    Serial.print(" cart_before=(");
    Serial.print(motor.move_start_x_mm, 3);
    Serial.print(", ");
    Serial.print(motor.move_start_y_mm, 3);
    Serial.println(")");
}

void MotorInterface::LogMoveEnd(uint8_t motor_id, bool completed) {
    if (!IsMotorIdValid(motor_id)) {
        return;
    }

    MotorRuntime &motor = motors_[motor_id];
    if (!motor.move_log_pending) {
        return;
    }
    motor.move_log_pending = false;

    if (!debug_logging_enabled_) {
        return;
    }

    const CartesianPoint end_point = GetCartesianCoordinates();
    float joint1_deg = CurrentAngleDegrees(kMotor1);
    float joint2_deg = CurrentAngleDegrees(kMotor2);
    if (joint2_deg > 180.0f) {
        joint2_deg -= 360.0f;
    }
    Serial.print("[MOVE END] motor=");
    Serial.print(static_cast<int>(motor_id));
    Serial.print(" status=");
    Serial.print(completed ? "completed" : "stopped");
    Serial.print(" commanded_steps=");
    Serial.print(motor.commanded_steps);
    Serial.print(" counted_steps=");
    Serial.print(motor.state.current_step_in_move);
    Serial.print(" cart_before=(");
    Serial.print(motor.move_start_x_mm, 3);
    Serial.print(", ");
    Serial.print(motor.move_start_y_mm, 3);
    Serial.print(") cart_after=(");
    Serial.print(end_point.x_mm, 3);
    Serial.print(", ");
    Serial.print(end_point.y_mm, 3);
    Serial.print(") joints_deg=(");
    Serial.print(joint1_deg, 3);
    Serial.print(", ");
    Serial.print(joint2_deg, 3);
    Serial.println(")");
}
