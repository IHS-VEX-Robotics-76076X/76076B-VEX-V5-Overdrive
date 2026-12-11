#pragma once
#include "main.h"
#include "lift.hpp"

// Everything the robot does that isn't driving: the cascade lift (including
// its travel limiter and two-motor sync), the intake, and the two pistons.
//
// The split is deliberate. opcontrol.cpp reads the controller and nothing
// else - it turns sticks and buttons into plain numbers and booleans, then
// hands them here. This file owns the hardware: which motors move, how fast,
// what the limiter allows, how the two lift sides stay level.
//
// Nothing in here knows a controller exists. That is the point: these take
// an intent ("raise at this speed", "toggle the claw") rather than a button,
// so the same calls work from autonomous, from a test routine, or from a
// host test, and the limiter can be exercised without a V5 attached.
//
// The hardware itself lives in main.cpp, reached from mechanisms.cpp.
namespace mechanisms {

// The cascade lift.
//
// Holds the two-motor sync state (lift.hpp), so it is an object rather than
// a free function - a lift that "stops together then holds" has to remember
// what it was doing on the previous loop.
//
// Build one per run of driver control rather than one global, so each run
// starts fresh and latches its hold point from wherever the lift is now.
class Cascade {
public:
    Cascade();

    // One loop's worth of lift. `requestedSpeed` is -127..127, positive up,
    // straight off the buttons - the limiter and the sync are applied here.
    //
    // Also publishes the live height to the brain's home screen, which is
    // what CASCADE_MAX_DEG gets measured from.
    void run(int requestedSpeed);

    // Re-latch the hold point from the lift's current height. Call after
    // something else has moved it (an auton routine from the test menu),
    // or it will try to drag the lift back to where it used to be.
    void reset();

private:
    lift::Sync sync_;
};

// Intake: -127..127, positive pulls in. Both motors, same direction.
void run_intake(int speed);

// The two pistons. Each call flips that piston's state, so pass the
// edge-triggered press (get_digital_new_press), not the held button - or it
// toggles every 20ms for as long as the button is down.
void toggle_claw();
void toggle_flip();

} // namespace mechanisms
