// Copyright (C) 2026 COGIP Robotics association <cogip35@gmail.com>
// This file is subject to the terms and conditions of the GNU Lesser
// General Public License v2.1. See the file LICENSE in the top level
// directory for more details.

/// @file
/// @brief   Motion motors and encoders test application
/// @details Shell to run the two motion motors in open loop and to read their
///          encoders, with the motors parameters of the motion control
///          platform. Motor 0 and its encoder are the first of the motor
///          board, motor 1 the second.
/// @author  Mathis Lécrivain <lecrivain.mathis@gmail.com>

// System includes
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>

// RIOT includes
#include "periph/qdec.h"
#include "shell.h"
#include "ztimer.h"

// Project includes
#include "motion_motors_params.hpp"
#include "motor/MotorDriverDRV8873.hpp"
#include "motor/MotorRIOT.hpp"

using cogip::pf::motion_control::motion_motors_params;

/// Number of motion motors
static constexpr int motors_count = 2;

/// Period of the encoders display while a motor runs
static constexpr uint32_t run_display_period_ms = 100;

/// Time left to the motors to stop before disabling them
static constexpr uint32_t stop_delay_ms = 200;

#ifdef CPU_NATIVE
/// QDEC on native architecture only supports X1 mode
static constexpr qdec_mode_t encoder_mode = QDEC_X1;
#else
static constexpr qdec_mode_t encoder_mode = QDEC_X4;
#endif

#ifdef MOTION_MOTOR_DRIVER_PER_MOTOR
/// Motor drivers, one per motor
static cogip::motor::MotorDriverRIOT motor_drivers[] = {
    cogip::motor::MotorDriverRIOT(motion_motors_params[0]),
    cogip::motor::MotorDriverRIOT(motion_motors_params[1]),
};

/// Motors
static cogip::motor::MotorRIOT motors[] = {
    cogip::motor::MotorRIOT(motor_drivers[0], 0),
    cogip::motor::MotorRIOT(motor_drivers[1], 0),
};
#else
/// Motor driver
static cogip::motor::MotorDriverDRV8873 motor_driver(motion_motors_params);

/// Motors
static cogip::motor::MotorRIOT motors[] = {
    cogip::motor::MotorRIOT(motor_driver, 0),
    cogip::motor::MotorRIOT(motor_driver, 1),
};
#endif

#ifdef CPU_NATIVE
namespace cogip {
namespace pf {
namespace motion_control {

/// The simulated board expects this callback, nothing to simulate here
void cogip_native_motor_driver_qdec_simulation(const motor_driver_t* motor_driver, uint8_t motor_id,
                                               int32_t pwm_duty_cycle)
{
    (void)motor_driver;
    (void)motor_id;
    (void)pwm_duty_cycle;
}

} // namespace motion_control
} // namespace pf
} // namespace cogip
#endif

/// Encoders counts since the last reset, qdec_read() being cumulative
static void print_encoders()
{
    printf("enc0=%" PRId32 " enc1=%" PRId32 "\n", qdec_read(QDEC_DEV(0)), qdec_read(QDEC_DEV(1)));
}

/// Parse a motor index, -1 if invalid
static int parse_motor(const char* arg)
{
    char* end = nullptr;
    long id = strtol(arg, &end, 10);
    if ((*end != '\0') || (id < 0) || (id >= motors_count)) {
        printf("Invalid motor '%s', expected 0..%d\n", arg, motors_count - 1);
        return -1;
    }
    return static_cast<int>(id);
}

/// Parse a speed in percent, false if invalid
static bool parse_speed(const char* arg, float& speed)
{
    char* end = nullptr;
    long value = strtol(arg, &end, 10);
    if ((*end != '\0') || (value < -100) || (value > 100)) {
        printf("Invalid speed '%s', expected -100..100\n", arg);
        return false;
    }
    speed = static_cast<float>(value);
    return true;
}

/// Stop all motors
static void stop_motors()
{
    // A null speed brakes an enabled motor, while disabling it lets it coast:
    // wait for the motors to stop before disabling them
    for (auto& motor : motors) {
        motor.set_speed(0);
    }
    ztimer_sleep(ZTIMER_MSEC, stop_delay_ms);
    for (auto& motor : motors) {
        motor.disable();
    }
}

static int cmd_enc(int argc, char** argv)
{
    if ((argc == 2) && (strcmp(argv[1], "reset") == 0)) {
        qdec_read_and_reset(QDEC_DEV(0));
        qdec_read_and_reset(QDEC_DEV(1));
    } else if (argc != 1) {
        printf("Usage: %s [reset]\n", argv[0]);
        return 1;
    }

    print_encoders();
    return 0;
}

static int cmd_motor(int argc, char** argv)
{
    float speed = 0;
    if ((argc != 3) && (argc != 4)) {
        printf("Usage: %s <motor> <speed %%> [duration ms]\n", argv[0]);
        puts("Without duration the motor runs until the 'stop' command");
        return 1;
    }

    int id = parse_motor(argv[1]);
    if ((id < 0) || !parse_speed(argv[2], speed)) {
        return 1;
    }

    motors[id].enable();
    motors[id].set_speed(speed);

    if (argc == 4) {
        // Run for the given duration, displaying the encoders meanwhile
        uint32_t duration_ms = strtoul(argv[3], nullptr, 10);
        for (uint32_t elapsed_ms = 0; elapsed_ms < duration_ms;
             elapsed_ms += run_display_period_ms) {
            ztimer_sleep(ZTIMER_MSEC, run_display_period_ms);
            print_encoders();
        }
        stop_motors();
        print_encoders();
    }

    return 0;
}

static int cmd_stop(int argc, char** argv)
{
    (void)argc;
    (void)argv;

    stop_motors();
    print_encoders();
    return 0;
}

static const shell_command_t shell_commands[] = {
    {"enc", "Read the encoders counts: enc [reset]", cmd_enc},
    {"motor", "Run a motor: motor <motor> <speed %> [duration ms]", cmd_motor},
    {"stop", "Stop all motors", cmd_stop},
    {NULL, NULL, NULL},
};

int main(void)
{
    puts("Motion motors and encoders test");

    for (int id = 0; id < motors_count; id++) {
        if (motors[id].init() != 0) {
            printf("Motor %d init failed\n", id);
        }
        if (qdec_init(QDEC_DEV(id), encoder_mode, nullptr, nullptr) != 0) {
            printf("Encoder %d init failed\n", id);
        }
    }
    stop_motors();

    char line_buf[SHELL_DEFAULT_BUFSIZE];
    shell_run(shell_commands, line_buf, SHELL_DEFAULT_BUFSIZE);

    return 0;
}
