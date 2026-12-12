#include "main.h"
#include "globals.h"
#include "claw_toggle.hpp"
#include "robot/auton.h"
#include "pros/apix.h"
#include "display.hpp"
#include "lift_calibration.hpp"
#include "lemlib/asset.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/misc.h"
#include "pros/rtos.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>

using namespace lemlib;

std::string team_number = "6079B";

namespace {
std::atomic<pros::MotorBrake> driveBrakeBeforeHold{pros::MotorBrake::invalid};

void releaseDriveHold() {
    const auto mode = driveBrakeBeforeHold.exchange(pros::MotorBrake::invalid);
    if (mode == pros::MotorBrake::invalid) return;

    leftMotors.set_brake_mode_all(mode);
    rightMotors.set_brake_mode_all(mode);
}
}

void initialize() {
// Initialize the Brain screen.
     // Keep the robot stationary while this runs.
    chassis.calibrate();
    rollerMotors.set_brake_mode_all(pros::MotorBrake::brake);
    rollerMotors.brake();

    clawMotors.set_brake_mode_all(pros::MotorBrake::brake);
    clawMotors.brake();
    liftMotors.set_brake_mode_all(pros::MotorBrake::hold);

    robot_ui::initialize({
        {"DO NOTHING", nullptr},
        {"RIGHT", right_auton},
        {"LEFT", left_auton},
        {"AUTON TEST", auto_starter_test},
        {"LEFT PRELOAD", left_Preload},
        {"CURRENT AUTON", current_auton},
        {"PID FORWARD 24 IN", auto_forward_pid_test},
        {"PID TURN 90 DEG", auto_turn_pid_test},
    });
}
/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
    releaseDriveHold();
    liftMotors.brake();
    rollerMotors.brake();
    clawMotors.brake();
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {

}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */

ASSET(test_txt);

void autonomous() {
    
    releaseDriveHold();
    clawMotors.brake();
    robot_ui::runSelectedAutonomous();
}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
// Give the driver a one-time warning 73 seconds into driver control.
static void updateDriverTimer(std::uint32_t startTime, bool& warningSent) {
    if (!warningSent && pros::millis() - startTime >= 73000) {
        warningSent = true;
        controller.rumble("---");
    }
}

void opcontrol() {
    const std::uint32_t driverStartTime = pros::millis();
    bool driverWarningSent = false;
    releaseDriveHold();
    rollerMotors.brake();
    clawMotors.brake();
    ClawToggle clawToggle;
    bool clawControlsArmed = false;
    bool clawMotorErrorReported = false;
    bool autonTestPaused = false;
    bool driveHoldButtonReady = false;
    bool slowDriveEnabled = false;
    bool speedToggleReady = false;
    std::optional<double> liftTarget;
    bool liftHoming = false;
    std::optional<std::uint32_t> liftHomeProbeStarted;
    std::optional<std::uint32_t> liftBrakedAt;
    bool liftAscending = false;
    std::uint32_t liftMoveStarted = 0;
    std::uint32_t liftLastProgress = 0;
    double liftProgressHeight = 0.0;
    bool liftPresetButtonsReady = false;
    bool liftZeroButtonReady = false;

    constexpr double LIFT_TOLERANCE_INCHES = 0.4;
    constexpr std::uint32_t LIFT_MOVE_TIMEOUT_MS = 5000;
    constexpr std::uint32_t LIFT_BOOST_INTERVAL_MS = 300;
    constexpr double LIFT_PROGRESS_INCHES = 0.10;
    constexpr int LIFT_MAX_UP_POWER = 127;
    constexpr int LIFT_MAX_DOWN_POWER = 75;
    constexpr double LIFT_SCORING_MARGIN_INCHES = 0.5;
    constexpr std::uint32_t LIFT_SETTLE_MS = 150;
    constexpr int LIFT_MAX_STALL_BOOST = 55;
    constexpr double LIFT_POWER_PER_INCH = 36.0;
    constexpr double HOME_PROBE_HEIGHT = 1.5;
    constexpr double HOME_MAX_ZERO_HEIGHT = 0.25;
    constexpr double HOME_MIN_HEIGHT = -2.0;
    constexpr int HOME_PROBE_POWER = 24;
    constexpr std::uint32_t HOME_STILL_MS = 300;
    constexpr std::uint32_t HOME_PROBE_TIMEOUT_MS = 1200;
    constexpr double AUTO_LIFT_CEILING = std::min(
        lift_calibration::MAX_CALIBRATED_HEIGHT_INCHES,
        lift_calibration::MAX_SAFE_HEIGHT_INCHES);

    chassis.setPose(0, 0,0);

    while (true) {
        updateDriverTimer(driverStartTime, driverWarningSent);
        const auto connection = controller.is_connected();
        const auto forward = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
        const auto reverse = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
        // PROS passes through the VEX connection status, including tethered mode.
        const bool inputsValid = connection > 0 && connection != PROS_ERR &&
                                 forward >= 0 && forward != PROS_ERR &&
                                 reverse >= 0 && reverse != PROS_ERR;
        const bool forwardHeld = inputsValid && forward > 0;
        const bool reverseHeld = inputsValid && reverse > 0;
        if (!inputsValid) clawControlsArmed = false;
        else if (!forwardHeld && !reverseHeld) clawControlsArmed = true;
        const int clawPower = clawToggle.update(forwardHeld, reverseHeld);
        // get joystick positions
        if (robot_ui::isAutonTestRunning()) {
            clawToggle.stop();
            liftTarget.reset();
            liftHoming = false;
            liftPresetButtonsReady = false;
            liftZeroButtonReady = false;
            driveHoldButtonReady = false;
            speedToggleReady = false;
            if (!autonTestPaused) {
                // The Brain test manages drivetrain braking independently.
                driveBrakeBeforeHold.store(pros::MotorBrake::invalid);
                rollerMotors.brake();
                clawMotors.brake();
                autonTestPaused = true;
            }
            pros::delay(20);
            continue;
        }
        autonTestPaused = false;

        const bool controllerConnected = connection > 0 && connection != PROS_ERR;
        const int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        const bool driveSticksValid = controllerConnected &&
                                     leftY >= -127 && leftY <= 127 &&
                                     rightX >= -127 && rightX <= 127;
        // Require a release before accepting another R1 press.
        const auto speedToggle = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        if (controllerConnected && speedToggleReady && speedToggle == 1) {
            slowDriveEnabled = !slowDriveEnabled;
        }
        speedToggleReady = controllerConnected && speedToggle == 0;

        const auto holdButton = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
        const bool holdInputValid = controllerConnected &&
                                    (holdButton == 0 || holdButton == 1);
        const bool holdButtonPressed = holdInputValid && driveHoldButtonReady && holdButton == 1;
        driveHoldButtonReady = holdInputValid && holdButton == 0;

        const bool driveHoldActive = driveBrakeBeforeHold.load() != pros::MotorBrake::invalid;
        // Use the same deadbands as arcade drive so stick noise cannot release HOLD.
        const bool driveRequested = (driveHoldActive || holdButtonPressed) && driveSticksValid &&
                                    (throttleCurve.curve(leftY) != 0.0f ||
                                     steerCurve.curve(rightX) != 0.0f);
        if (driveHoldActive && (driveRequested || holdButtonPressed)) {
            releaseDriveHold();
        } else if (!driveHoldActive && holdButtonPressed && !driveRequested) {
            const auto mode = leftMotors.get_brake_mode();
            driveBrakeBeforeHold.store(mode == pros::MotorBrake::invalid
                                           ? pros::MotorBrake::coast
                                           : mode);
            leftMotors.set_brake_mode_all(pros::MotorBrake::hold);
            rightMotors.set_brake_mode_all(pros::MotorBrake::hold);
            leftMotors.brake();
            rightMotors.brake();
        }

        if (driveBrakeBeforeHold.load() == pros::MotorBrake::invalid) {
            const int throttle = driveSticksValid ? leftY : 0;
            const int turn = driveSticksValid ? rightX : 0;
            if (slowDriveEnabled) {
                const float curvedThrottle = throttleCurve.curve(throttle);
                const float curvedTurn = steerCurve.curve(turn);
                // Limit the combined command so either side stays at half power or less.
                const float scale = 63.5f / std::max(127.0f, std::abs(curvedThrottle) + std::abs(curvedTurn));
                chassis.arcade(static_cast<int>(curvedThrottle * scale),
                               static_cast<int>(curvedTurn * scale), true);
            } else {
                chassis.arcade(throttle, turn, false, 0.65f);
            }
        }

        // The optical sensor has been removed. Keep manual roller control.
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            rollerMotors.move(-127);
        } else {
            rollerMotors.brake();
        }
        // delay to save resources
        pros::delay(10); //this is super important, never delete this line

        if (!clawControlsArmed || clawPower == 0) {
            clawToggle.stop();
            clawMotors.brake();
            clawMotorErrorReported = false;
        } else {
            const bool motorError = clawMotors.move(clawPower) == PROS_ERR;
            if (motorError && !clawMotorErrorReported) {
                std::puts("Claw motor command failed. Check Smart Port 12.");
            }
            clawMotorErrorReported = motorError;
        }


        const auto manualUp = controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
        const auto manualDown = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        const auto stepUp = controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
        const auto stepDown = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
        const auto resetZero = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
        const bool liftInputsValid = connection > 0 && connection != PROS_ERR &&
            (manualUp == 0 || manualUp == 1) && (manualDown == 0 || manualDown == 1) &&
            (stepUp == 0 || stepUp == 1) && (stepDown == 0 || stepDown == 1) &&
            (resetZero == 0 || resetZero == 1);
        const bool liftIdle = liftInputsValid && !manualUp && !manualDown &&
                              !stepUp && !stepDown && !liftHoming && !liftTarget;
        if (liftIdle && liftZeroButtonReady && resetZero) {
            // The driver verifies the carriage is fully down before pressing Left.
            liftMotors.brake();
            if (!robot_ui::zeroLiftHeight()) std::puts("Manual lift zero failed: encoder unavailable.");
        }
        liftZeroButtonReady = liftIdle && !resetZero;

        if (!liftInputsValid || manualUp || manualDown) {
            liftTarget.reset();
            liftHoming = false;
            liftPresetButtonsReady = false;
            if (liftInputsValid && manualUp != manualDown) {
                liftMotors.move(manualUp ? 127 : -100);
            } else {
                liftMotors.brake();
            }
        } else {
            const auto height = robot_ui::readLiftHeightInches();
            const bool heightValid = height && *height >= -LIFT_TOLERANCE_INCHES &&
                                     *height <= AUTO_LIFT_CEILING;
            const auto now = pros::millis();
            const bool homeHeightValid = height && *height >= HOME_MIN_HEIGHT &&
                                         *height <= lift_calibration::MAX_SAFE_HEIGHT_INCHES;
            if (homeHeightValid && liftPresetButtonsReady && stepDown && !stepUp && !liftHoming) {
                liftTarget.reset();
                liftHoming = true;
                liftMoveStarted = now;
                liftHomeProbeStarted.reset();
            }
            if (heightValid && liftPresetButtonsReady && stepUp && !stepDown && !liftHoming) {
                const double from = liftTarget.value_or(*height);
                std::optional<double> next;
                for (double preset : lift_calibration::SCORING_HEIGHTS_INCHES) {
                    if (preset > AUTO_LIFT_CEILING) break;
                    if (preset > from + LIFT_TOLERANCE_INCHES) {
                        next = preset;
                        break;
                    }
                }
                if (next) {
                    liftTarget = next;
                    liftBrakedAt.reset();
                    liftAscending = *height < *next;
                    liftMoveStarted = pros::millis();
                    liftLastProgress = liftMoveStarted;
                    liftProgressHeight = *height;
                }
            }
            liftPresetButtonsReady = homeHeightValid && !stepUp && !stepDown;

            if (liftHoming) {
                if (!homeHeightValid || now - liftMoveStarted >= LIFT_MOVE_TIMEOUT_MS) {
                    liftHoming = false;
                    if (height) {
                        const char* reason = homeHeightValid ? "travel timeout" : "outside homing range";
                        std::printf("Lift home: %s at %.2f in. Zero kept.\n", reason, *height);
                    } else {
                        std::puts("Lift home: encoder reading unavailable. Zero kept.");
                    }
                } else if (*height > HOME_PROBE_HEIGHT && !liftHomeProbeStarted) {
                    const int power = static_cast<int>(std::clamp(
                        *height * LIFT_POWER_PER_INCH, static_cast<double>(HOME_PROBE_POWER),
                        static_cast<double>(LIFT_MAX_DOWN_POWER)));
                    liftHoming = liftMotors.move(-power) != PROS_ERR;
                } else {
                    if (!liftHomeProbeStarted) {
                        liftHomeProbeStarted = now;
                        liftLastProgress = now;
                        liftProgressHeight = *height;
                    }
                    if (std::abs(*height - liftProgressHeight) >= LIFT_PROGRESS_INCHES / 2.0) {
                        liftProgressHeight = *height;
                        liftLastProgress = now;
                    }
                    // Without a bottom switch, infer contact only near the old zero.
                    if (*height <= HOME_MAX_ZERO_HEIGHT && now - liftLastProgress >= HOME_STILL_MS) {
                        liftMotors.brake();
                        if (robot_ui::zeroLiftHeight()) {
                            std::printf("Lift home: zero reset from %.2f in.\n", *height);
                        } else {
                            std::puts("Lift home: encoder reset failed. Zero kept.");
                        }
                        liftHoming = false;
                    } else if (now - *liftHomeProbeStarted >= HOME_PROBE_TIMEOUT_MS) {
                        liftHoming = false;
                        std::printf("Lift home: probe timed out at %.2f in, last motion %.2f in. Zero kept.\n",
                                    *height, *height - liftProgressHeight);
                    } else {
                        liftHoming = liftMotors.move(-HOME_PROBE_POWER) != PROS_ERR;
                    }
                }
                if (!liftHoming) liftMotors.brake();
                pros::delay(20);
                continue;
            }
            if (heightValid && liftTarget && now - liftMoveStarted >= LIFT_MOVE_TIMEOUT_MS) {
                std::printf("Lift preset timed out at %.2f in (target %.2f in)\n",
                            *height, *liftTarget);
                liftTarget.reset();
            }
            if (!heightValid) {
                liftTarget.reset();
            }
            if (liftTarget) {
                const double stopHeight =
                    std::min(*liftTarget + LIFT_SCORING_MARGIN_INCHES, AUTO_LIFT_CEILING);
                const bool reachedStopHeight = liftAscending ? *height >= stopHeight : *height <= stopHeight;

                if (liftBrakedAt || reachedStopHeight) {
                    liftMotors.brake();
                    if (!liftBrakedAt) liftBrakedAt = now;
                    if (now - *liftBrakedAt >= LIFT_SETTLE_MS) {
                        liftBrakedAt.reset();
                        if (*height < *liftTarget) {
                            liftAscending = true;
                            liftProgressHeight = *height;
                            liftLastProgress = now;
                        } else {
                            liftTarget.reset();
                        }
                    }
                } else {
                    const int maxPower = liftAscending ? LIFT_MAX_UP_POWER : LIFT_MAX_DOWN_POWER;
                    const double minPower = liftAscending ? 30.0 : 12.0;
                    int power = static_cast<int>(std::clamp(
                        std::abs(stopHeight - *height) * LIFT_POWER_PER_INCH,
                        minPower, static_cast<double>(maxPower)));
                    if (liftAscending) {
                        // Restore low approach power as soon as the lift moves again.
                        if (*height >= liftProgressHeight + LIFT_PROGRESS_INCHES) {
                            liftProgressHeight = *height;
                            liftLastProgress = now;
                        }
                        const auto stalledIntervals = (now - liftLastProgress) / LIFT_BOOST_INTERVAL_MS;
                        if (stalledIntervals > 0) {
                            const int boostFloor = 20 + 10 * static_cast<int>(std::min(stalledIntervals, std::uint32_t{4}));
                            power = std::max(power, std::min(boostFloor, LIFT_MAX_STALL_BOOST));
                        }
                    }
                    if (liftMotors.move(liftAscending ? power : -power) == PROS_ERR) {
                        liftTarget.reset();
                        liftMotors.brake();
                    }
                }
            } else {
                liftMotors.brake();
            }
        }

    pros::delay(20);
    }
}
