#include "mechanisms.hpp"

#include "config.hpp"
#include "util.hpp"

#include <cmath>
#include <cstdint>

// The hardware lives in main.cpp - this is how we reach it from here.
extern pros::MotorGroup cascade_motors;
extern pros::Motor cascade_motor_a; // CASCADE_MOTOR_PORTS[0]
extern pros::Motor cascade_motor_b; // CASCADE_MOTOR_PORTS[1]
extern pros::MotorGroup intake_motors;
extern pros::adi::DigitalOut claw_piston;
extern pros::adi::DigitalOut flip_piston;

// Defined in main.cpp: hands the live lift position and the gap between the
// two sides to the menu, which draws them on the home screen. Published
// rather than printed here because the home screen owns that line - writing
// to it directly meant the two fought over it.
void set_lift_readout(double degrees, double gap);

namespace mechanisms {
namespace {

// Sends one loop's lift decision (lift.hpp) to the two motors.
void apply_lift(const lift::Command &cmd) {
    switch (cmd.mode) {
        case lift::Command::Mode::DRIVE:
            // A speed each, not a shared voltage. Each motor's own speed
            // controller then works as hard as its side needs to hold that
            // speed, and the two targets carry the sync correction.
            cascade_motor_a.move_velocity(static_cast<std::int32_t>(std::lround(cmd.rpm[0])));
            cascade_motor_b.move_velocity(static_cast<std::int32_t>(std::lround(cmd.rpm[1])));
            break;
        case lift::Command::Mode::HOLD:
            // One target for both, so they stop at the same height. Sent
            // every loop, like the old top-of-travel hold: re-sending the
            // same target doesn't restart the move, and a motor whose cable
            // dropped out for a moment gets its target back.
            cascade_motors.move_absolute(cmd.holdDeg, CASCADE_HOLD_RPM);
            break;
        case lift::Command::Mode::BRAKE:
            // No encoder to hold a position with. brake() - unlike move(0) -
            // does use the HOLD brake mode set in initialize().
            cascade_motors.brake();
            break;
    }
}

} // namespace

Cascade::Cascade()
    : sync_(lift::Settings{
          .maxRpm = CASCADE_MAX_RPM,
          .syncKp = CASCADE_SYNC_KP,
          .syncMaxRpm = CASCADE_SYNC_MAX_RPM,
          .syncDeadbandDeg = CASCADE_SYNC_DEADBAND_DEG,
          .stopSettledRpm = CASCADE_STOP_SETTLED_RPM,
          .stopTimeoutSeconds = CASCADE_STOP_TIMEOUT_MS / 1000.0,
          .loopSeconds = OPCONTROL_LOOP_MS / 1000.0,
          .limitEnabled = CASCADE_LIMIT_ENABLED,
          .minDeg = CASCADE_MIN_DEG,
          .maxDeg = CASCADE_MAX_DEG,
      }) {}

void Cascade::reset() { sync_.reset(); }

void Cascade::run(int requestedSpeed) {
    // Both encoders, + = up for each (PROS flips the reversed one's
    // reading). The lift's height is their average.
    const double liftA = cascade_motors.get_position(0);
    const double liftB = cascade_motors.get_position(1);
    const double liftDeg = lift::position(liftA, liftB);

    // Live height and sync gap, for measuring the limits in config.hpp and
    // for checking the two sides agree.
    set_lift_readout(liftDeg, liftA - liftB);

    int allowed = requestedSpeed;
    if constexpr (CASCADE_LIMIT_ENABLED) {
        // limitTravel fails open: if liftDeg isn't a finite number the speed
        // passes straight through. Comparing directly used to let an
        // unplugged motor's PROS_ERR_F (infinity) count as "past the top"
        // and silently block raising for the rest of the match.
        //
        // A blocked direction comes back as 0, and only that direction - the
        // cut is re-decided every loop, so it never latches and the opposite
        // direction always moves. sync_ is told it was a limit (atLimit
        // below) so it holds at once, clamped to the limits.
        allowed = util::limitTravel(requestedSpeed, liftDeg,
                                    CASCADE_MIN_DEG, CASCADE_MAX_DEG);
    }
    const bool atLimit = requestedSpeed != 0 && allowed == 0;

    // Moving: each motor gets its own speed, nudged so the two sides stay
    // level. Released: both brake together, then hold one shared point, so
    // neither coasts on after the other. See lift.hpp.
    apply_lift(sync_.update(allowed, liftA, liftB, atLimit));
}

void run_intake(int speed) {
    intake_motors.move(speed); // both motors, same direction
}

void toggle_claw() {
    static bool open = false;
    open = !open;
    claw_piston.set_value(open);
}

void toggle_flip() {
    static bool out = false;
    out = !out;
    flip_piston.set_value(out);
}

} // namespace mechanisms
