#pragma once

#include "etl/numeric.h"

/* Motion motors: motor 1 of the DRV8838 shield (J1/J3) is the left one */
#define MOTOR_LEFT 0
#define MOTOR_RIGHT 1

/* Quadrature decoding polarity, measured with the wheels off the ground */
constexpr float default_qdec_left_polarity = -1.0;
constexpr float default_qdec_right_polarity = -1.0;

/// Motors properties: Faulhaber 2619S006SR 8:1 IE2-16 at 5 V
constexpr float motor_wheels_diameter_mm = 50.0;
constexpr float motor_wheels_distance_mm = 100.3;
// Gearbox ratio: 8:1 rounded in the datasheet, 7.87 measured (to calibrate)
constexpr float motor_gear_ratio = 7.87;
// motor_constant = 6000 / output RPM: 1130 RPM/V x 5 V / 7.87 = ~718 RPM no-load, corrected
// by cogip-pid-autotune: under load the robot only reaches 0.666 of that speed
constexpr float motor_constant_correction = 1.502;
constexpr float motor_constant =
    motor_constant_correction * 6000.0 / (1130.0 * 5.0 / motor_gear_ratio);
constexpr float left_motor_constant = motor_constant;
constexpr float right_motor_constant = motor_constant;

constexpr float min_motor_speed_percent = 0;
constexpr float max_motor_speed_percent = 100;

/// Encoders properties: on the motor shaft, 16 pulses/turn per channel, X4
constexpr float default_left_encoder_wheels_diameter_mm = motor_wheels_diameter_mm;
constexpr float default_right_encoder_wheels_diameter_mm = motor_wheels_diameter_mm;
constexpr float default_encoder_wheels_distance_mm = motor_wheels_distance_mm;
constexpr float default_encoder_wheels_resolution_pulses = 16 * 4 * motor_gear_ratio;

// Linear pose PID
constexpr float default_linear_pose_pid_kp = 1;
constexpr float default_linear_pose_pid_ki = 0.0;
constexpr float default_linear_pose_pid_kd = 0.0;
// Angular pose PID
constexpr float default_angular_pose_pid_kp = 1;
constexpr float default_angular_pose_pid_ki = 0.0;
constexpr float default_angular_pose_pid_kd = 0.0;
// Linear speed PID
constexpr float default_linear_speed_pid_kp = 10;
constexpr float default_linear_speed_pid_ki = 1;
constexpr float default_linear_speed_pid_kd = 0.0;
// Angular speed PID
constexpr float default_angular_speed_pid_kp = 10;
constexpr float default_angular_speed_pid_ki = 1;
constexpr float default_angular_speed_pid_kd = 0.0;

// ============================================================================
// Tracker pose PID gains (QUADPID_TRACKER - tracker branch)
// Used to track the motion profile in real-time (closed-loop tracking)
// ============================================================================

// Tracker linear pose PID (tracker during MOVE_TO_POSITION)
constexpr float default_tracker_linear_pose_pid_kp = 0.2;
constexpr float default_tracker_linear_pose_pid_ki = 0.0;
constexpr float default_tracker_linear_pose_pid_kd = 0;
// Tracker angular pose PID (tracker during ROTATE states)
constexpr float default_tracker_angular_pose_pid_kp = 0.15;
constexpr float default_tracker_angular_pose_pid_ki = 0;
constexpr float default_tracker_angular_pose_pid_kd = 0;
// Tracker linear speed PID
constexpr float default_tracker_linear_speed_pid_kp = 8;
constexpr float default_tracker_linear_speed_pid_ki = 1;
constexpr float default_tracker_linear_speed_pid_kd = 0;
// Tracker angular speed PID
constexpr float default_tracker_angular_speed_pid_kp = 9;
constexpr float default_tracker_angular_speed_pid_ki = 5;
constexpr float default_tracker_angular_speed_pid_kd = 0;

// ============================================================================
// Brake chain PID gains (dedicated, runs while engine.brake_ is latched).
// Initialised to the tracking values so behaviour is unchanged out of the
// box; tuneable independently to fight static disturbances on hold.
// ============================================================================

// Linear speed PID (brake chain)
constexpr float default_brake_linear_speed_pid_kp = 8;
constexpr float default_brake_linear_speed_pid_ki = 1;
constexpr float default_brake_linear_speed_pid_kd = 0;
// Angular speed PID (brake chain)
constexpr float default_brake_angular_speed_pid_kp = 9;
constexpr float default_brake_angular_speed_pid_ki = 5;
constexpr float default_brake_angular_speed_pid_kd = 0;

// Linear threshold
constexpr float linear_threshold = 5;
// Angular threshold
constexpr float angular_threshold = 5;
// Angular intermediate threshold (when the robot turns on itself to go straight
// to its destination)
constexpr float angular_intermediate_threshold = 5;

constexpr double platform_linear_anti_blocking_speed_threshold_mm_per_s = 12.5;
constexpr double platform_linear_anti_blocking_error_threshold_mm_per_s = 50;
constexpr double platform_linear_anti_blocking_blocked_cycles_nb_threshold = 10;

constexpr float min_speed_mm_per_s = 0;     ///< Minimum speed (mm/s)
constexpr float max_speed_mm_per_s = 300.0; ///< Maximum speed (mm/s)
constexpr float max_acc_mm_per_s2 = 300.0;  ///< Maximum acceleration (mm/s²)
constexpr float max_dec_mm_per_s2 = 300.0;  ///< Maximum deceleration (mm/s²)

constexpr float min_speed_deg_per_s = 0;   ///< Maximum speed (deg/s)
constexpr float max_speed_deg_per_s = 180; ///< Maximum speed (deg/s)
constexpr float max_acc_deg_per_s2 = 270;  ///< Maximum acceleration (deg/s²)
constexpr float max_dec_deg_per_s2 = 270;  ///< Maximum deceleration (deg/s²)

/// Safety clamp ratio for speed/acceleration filters
/// The filters clamp at ratio × nominal max to catch runaway values
/// while allowing normal operation with some margin
constexpr float speed_clamp_ratio = 1.2f;
constexpr float acceleration_clamp_ratio = 1.2f;

// Linear antiblocking
constexpr bool platform_linear_antiblocking = false;
// Angular antiblocking
constexpr bool angular_antiblocking = false;

// PID integral limits (use float max when ki == 0 to avoid constexpr div-by-zero)
constexpr float default_linear_pose_pid_integral_limit = etl::numeric_limits<uint16_t>::max();
constexpr float default_angular_pose_pid_integral_limit = etl::numeric_limits<uint16_t>::max();
constexpr float default_linear_speed_pid_integral_limit =
    (default_linear_speed_pid_ki != 0) ? (max_speed_mm_per_s / default_linear_speed_pid_ki)
                                       : (etl::numeric_limits<float>::max());
constexpr float default_angular_speed_pid_integral_limit =
    (default_angular_speed_pid_ki != 0) ? (max_speed_deg_per_s / default_angular_speed_pid_ki)
                                        : (etl::numeric_limits<float>::max());

// Tracker PID integral limits
constexpr float default_tracker_linear_pose_pid_integral_limit =
    etl::numeric_limits<uint16_t>::max();
constexpr float default_tracker_angular_pose_pid_integral_limit =
    etl::numeric_limits<uint16_t>::max();
constexpr float default_tracker_linear_speed_pid_integral_limit = 17.5;
constexpr float default_tracker_angular_speed_pid_integral_limit = 8;

// Brake speed PID integral limits
constexpr float default_brake_linear_speed_pid_integral_limit = 17.5;
constexpr float default_brake_angular_speed_pid_integral_limit = 8;

// ============================================================================
// Localization (OTOS optical tracking sensor, behind the wheel axis)
// ============================================================================

// OTOS I2C address
constexpr uint8_t otos_i2c_addr = 0x17;

// OTOS calibration scalar defaults (range [0.872, 1.127]), from cogip-otos-calibration
constexpr float default_otos_linear_scalar = 0.963f;
constexpr float default_otos_angular_scalar = 1.0f;

// OTOS mounting offset relative to robot center, the wheel axis middle (mm, degrees),
// X forward, Y left, from cogip-otos-calibration: the sensor is near the wheel axis middle
constexpr float default_otos_offset_x_mm = 1.1f;
constexpr float default_otos_offset_y_mm = 1.5f;
constexpr float default_otos_offset_h_deg = 0.19f;
// Speed fusion time constant (ms) between the pose difference and the chip velocity,
// 0 for the pose difference only
constexpr float default_otos_velocity_fusion_tau_ms = 0;
// 1 feeds the OTOS accelerometer to its tracking filters (chip default), 0 leaves it out
constexpr float default_otos_accelerometer_fusion = 1;
// Scale of the motion along the heading per direction, on top of the chip linear scalar, 1 for none
constexpr float default_otos_forward_linear_scale = 1.000941f;
constexpr float default_otos_backward_linear_scale = 0.998357f;
