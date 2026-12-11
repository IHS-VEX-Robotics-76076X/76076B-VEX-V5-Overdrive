/**
 * Driver control: reads the controller, and nothing else.
 *
 * Sticks become drive power here (the mixing IS the stick reading - which
 * axis means what is a control decision, not a hardware one). Every other
 * button turns into a plain number or a press and goes to mechanisms.hpp,
 * which owns the lift, its limiter, the intake and the pistons.
 *
 * So the rule for this file: if it reads the controller, it belongs here; if
 * it commands a motor or a piston, it belongs in mechanisms.cpp.
 */

#include "main.h"
#include "chassis.hpp"
#include "config.hpp"
#include "mechanisms.hpp"
#include "util.hpp"
#include "menu.hpp"

// The drivetrain lives in main.cpp - this is how we reach it from here. The
// lift, intake and piston hardware is reached from mechanisms.cpp instead.
extern Chassis myRobot;

// Menu plumbing, defined in main.cpp.
void menu_service();                 // reads the buttons, then redraws
void render_menu();                  // redraw only (used mid-routine)
MenuState menu_snapshot();           // consistent read of the menu state
void menu_clear_test_request();      // call once a requested route has run
void run_auton_routine(AutonRoutine routine);

// The old centre-button "show_status" toggle is gone. The menu replaced it:
// HOME shows the battery, and the port check (RIGHT) lists what is actually
// plugged in - which is what that toggle was really being used to find out.

// Runs a routine the driver asked for from the test menu.
//
// This happens HERE, in opcontrol's task, rather than in the button callback
// that requested it. opcontrol owns the motors - if the callback task drove
// them itself, two tasks would be commanding the same motors every 20ms and
// the robot would judder between them.
//
// The routine blocks, so the sticks are dead until it finishes. That is why
// the screen says "RUNNING - sticks off" while it does.
//
// Returns true if a routine ran, so the caller knows the lift may have moved.
static bool service_test_request(const MenuState &state) {
    if (!state.runTestNow) return false;

    myRobot.stop();                  // don't inherit this loop's stick input
    render_menu();                   // show "RUNNING" before we block
    run_auton_routine(state.selected);
    myRobot.stop();                  // and don't leave it coasting
    menu_clear_test_request();
    return true;
}

void opcontrol() {
    pros::Controller master(pros::E_CONTROLLER_MASTER);
    int prevLeft = 0;
    int prevRight = 0;

    // The lift keeps state between loops (it stops both sides together,
    // then holds a shared point), so it is an object. Built here rather than
    // globally so each run of driver control latches its hold point from
    // wherever the lift is right now. See mechanisms.hpp.
    mechanisms::Cascade cascade;

    while (true) {
        // Reads one joystick axis and cleans it up:
        //   deadband - a released stick rarely sits at exactly 0, so ignore
        //              tiny readings or the robot creeps on its own
        //   expo     - softens the middle of the stick travel for fine
        //              control, while full push still gives full power
        //
        // Generic parameter because the real PROS API takes a strongly typed
        // enum here while the host mock takes an int - `auto` accepts both.
        auto axis = [&master](auto channel) {
            return util::expo(util::deadband(static_cast<int>(master.get_analog(channel))),
                              OPCONTROL_EXPO_GAIN);
        };

        int targetLeft = 0;
        int targetRight = 0;

        // Every DriveMode gets its own branch. There used to be only an
        // ARCADE test and an else, so SPLIT_ARCADE - the configured default -
        // fell through to the else and quietly drove as TANK. It compiled
        // clean and no test covered it; the only symptom was the sticks
        // behaving wrong. The static_assert at the bottom means adding a
        // fourth mode without handling it is now a build error rather than
        // another silent fallthrough.
        if constexpr (DEFAULT_DRIVE_MODE == DriveMode::SPLIT_ARCADE) {
            // Drive with the LEFT stick, steer with the RIGHT stick.
            //
            // Adding the turn to one side and subtracting it from the other
            // is what rotates the robot: pushing the right stick left makes
            // the left wheels slower (or reverse) and the right wheels
            // faster, so the robot swings left.
            int forward = axis(ANALOG_LEFT_Y);
            int turn = axis(ANALOG_RIGHT_X);
            targetLeft = forward + turn;
            targetRight = forward - turn;
        } else if constexpr (DEFAULT_DRIVE_MODE == DriveMode::ARCADE) {
            // Same mixing, but both axes come off the left stick.
            int forward = axis(ANALOG_LEFT_Y);
            int turn = axis(ANALOG_LEFT_X);
            targetLeft = forward + turn;
            targetRight = forward - turn;
        } else {
            // Tank: one stick per side, no mixing.
            targetLeft = axis(ANALOG_LEFT_Y);
            targetRight = axis(ANALOG_RIGHT_Y);
        }
        // Ramp the power up gradually so a tall stack doesn't tip when the
        // base jerks to full voltage - but let it come DOWN instantly, so
        // releasing the stick or slamming into reverse stops the robot now
        // rather than coasting through a ramp. util::slew limits both
        // directions; util::accelLimit limits only speeding up, which is
        // what OPCONTROL_SLEW_PER_LOOP's comment already describes.
        prevLeft = util::accelLimit(prevLeft, targetLeft, OPCONTROL_SLEW_PER_LOOP);
        prevRight = util::accelLimit(prevRight, targetRight, OPCONTROL_SLEW_PER_LOOP);
        myRobot.drive(prevLeft, prevRight);

        // cascade lift: R1 up / R2 down. Holding both cancels out to 0,
        // which is what we want. The limiter, the two-motor sync and the
        // brain readout all happen inside Cascade::run.
        int cascadeSpeed = 0;
        if (master.get_digital(E_CONTROLLER_DIGITAL_R1)) cascadeSpeed += 127;
        if (master.get_digital(E_CONTROLLER_DIGITAL_R2)) cascadeSpeed -= 127;
        cascade.run(cascadeSpeed);

        // intake: X in / B out (reverse clears jams and fixes cup orientation
        // for SC3 - opaque vs transparent matters for yellow scoring).
        int intakeSpeed = 0;
        if (master.get_digital(E_CONTROLLER_DIGITAL_X)) intakeSpeed = 127;
        else if (master.get_digital(E_CONTROLLER_DIGITAL_B)) intakeSpeed = -127;
        mechanisms::run_intake(intakeSpeed);

        // Draw the menu and run anything it asked for. After the drive and
        // mechanism commands, so a test routine starts from a stopped robot
        // rather than inheriting this loop's stick values.
        if (service_test_request(menu_snapshot())) {
            // The routine may have moved the lift. Re-latch the hold point
            // from where it is now instead of dragging it back.
            cascade.reset();
        }
        menu_service();

        // A toggles the claw, Y the flip piston. new_press, not get_digital:
        // a held button would re-toggle every 20ms.
        if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_A)) mechanisms::toggle_claw();
        if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_Y)) mechanisms::toggle_flip();

        pros::delay(OPCONTROL_LOOP_MS);
    }
}
