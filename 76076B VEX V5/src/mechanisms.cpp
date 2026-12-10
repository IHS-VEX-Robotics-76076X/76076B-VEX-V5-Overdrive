#include "mechanisms.hpp"

// These live in main.cpp - this is how we reach them from here.
extern pros::adi::DigitalOut claw_piston;
extern pros::adi::DigitalOut flip_piston;

void run_claw(pros::Controller &master) {
    // claw: A toggles open/closed. new_press (not get_digital) so holding
    // the button doesn't flip it back and forth every 20ms loop.
    static bool clawOpen = false;
    if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_A)) {
        clawOpen = !clawOpen;
        claw_piston.set_value(clawOpen);
    }

    // Y toggles the flip piston, same edge-triggered reasoning as above.
    static bool flipOut = false;
    if (master.get_digital_new_press(E_CONTROLLER_DIGITAL_Y)) {
        flipOut = !flipOut;
        flip_piston.set_value(flipOut);
    }
}
