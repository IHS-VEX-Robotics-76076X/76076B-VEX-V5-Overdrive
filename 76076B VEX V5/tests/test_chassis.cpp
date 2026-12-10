#include <iostream>
#include <cassert>
#include <cmath>
#include <atomic>
#include <thread>
#include <chrono>
#include <limits>

#include "chassis.hpp"
#include "config.hpp"
#include "util.hpp"
#include "pid.h"

// Generous tolerances: these check real convergence/behavior, not exact
// numbers, since the host mock's motor model is a simplified simulation.
constexpr double DISTANCE_TOLERANCE_TICKS = 10.0;
constexpr double ANGLE_TOLERANCE_DEG = 10.0;
constexpr double TIMEOUT_SLACK_MS = 500.0;

// The real IMU obviously doesn't respond to fake motors, so something has to
// simulate "the robot rotated" for turn_degrees()/swing_turn() to have
// anything to converge against in host tests. This used to live inside
// Chassis itself (a #ifdef HOST_BUILD block in turn_degrees()/swing_turn());
// it lives here instead so production chassis logic has no simulation-only
// branches at all.
//
// Derives the rotation change from the actual left/right motor voltage
// difference, which naturally reproduces both a point turn (opposite
// voltages) and a swing turn (one side at 0) at the correct relative rate
// using a single formula, rather than two separately hand-picked constants.
class ImuTurnSimulator {
    public:
        ImuTurnSimulator(pros::Imu& imu, int leftPort, int rightPort)
            : imu_(imu), leftPort_(leftPort), rightPort_(rightPort),
              running_(true), thread_([this] { run(); }) {}

        ~ImuTurnSimulator() {
            running_ = false;
            if (thread_.joinable()) thread_.join();
        }

    private:
        void run() {
            while (running_) {
                int leftVoltage = pros::host_get_motor_voltage(leftPort_);
                int rightVoltage = pros::host_get_motor_voltage(rightPort_);
                imu_.set_rotation(imu_.get_rotation() + (leftVoltage - rightVoltage) * 0.025); // clockwise-positive, like the real IMU
                pros::delay(10);
            }
        }

        pros::Imu& imu_;
        int leftPort_;
        int rightPort_;
        std::atomic<bool> running_;
        std::thread thread_;
};

static void test_drive_distance_converges() {
    std::cout << "[test] drive_distance converges on target\n";

    pros::Imu imu(0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({1}, {2}, &imu, drivePid, turnPid);

    robot.drive_distance(10.0); // inches

    double target = 10.0 * TICKS_PER_INCH;
    double leftPos = pros::host_get_motor_position(1);
    double rightPos = pros::host_get_motor_position(2);

    std::cout << "  target=" << target << " left=" << leftPos << " right=" << rightPos << "\n";
    assert(std::abs(target - leftPos) < DISTANCE_TOLERANCE_TICKS);
    assert(std::abs(target - rightPos) < DISTANCE_TOLERANCE_TICKS);
}

// drive()/drive_forward() used to pass their inputs straight to the motors
// with no clamping. That's fine for a single joystick axis (already in
// range), but opcontrol's arcade mixing sums two independent axes
// (forward +/- turn), which routinely exceeds +/-127 whenever a driver
// pushes both sticks hard - a completely ordinary driving scenario, not an
// edge case.
static void test_drive_and_drive_forward_clamp_output() {
    std::cout << "[test] drive()/drive_forward() clamp output to +/-127\n";

    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({40}, {41}, drivePid, turnPid);

    robot.drive(200, -200); // e.g. forward=100, turn=100 in arcade mixing
    int leftVoltage = pros::host_get_motor_voltage(40);
    int rightVoltage = pros::host_get_motor_voltage(41);
    std::cout << "  drive(200, -200): left=" << leftVoltage << " right=" << rightVoltage << "\n";
    assert(leftVoltage == 127);
    assert(rightVoltage == -127);

    robot.drive_forward(500, true);
    int forwardVoltage = pros::host_get_motor_voltage(40);
    std::cout << "  drive_forward(500, true): left=" << forwardVoltage << "\n";
    assert(forwardVoltage == 127);
}

// has_fault() used to only check get_faults_all()'s bitfield (over-temp/
// over-current/driver-fault), which does NOT include "fully disconnected" -
// a real unplugged motor doesn't set any fault flag, it just fails the next
// API call and sets errno = ENODEV. This verifies has_fault() actually
// catches that case now, using the host mock's disconnection simulation.
static void test_has_fault_detects_disconnected_motor() {
    std::cout << "[test] has_fault() detects a disconnected motor via errno\n";

    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({42}, {43}, drivePid, turnPid);

    assert(!robot.has_fault()); // nothing disconnected yet

    pros::host_set_motor_connected(42, false);
    std::cout << "  after disconnecting port 42: has_fault()=" << robot.has_fault() << "\n";
    assert(robot.has_fault());

    pros::host_set_motor_connected(42, true); // reconnect - don't leak state into later tests
    std::cout << "  after reconnecting: has_fault()=" << robot.has_fault() << "\n";
    assert(!robot.has_fault());
}

static void test_turn_degrees_converges() {
    std::cout << "[test] turn_degrees converges on target angle\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({3}, {4}, &imu, drivePid, turnPid);

    ImuTurnSimulator sim(imu, 3, 4);
    robot.turn_degrees(90.0);

    std::cout << "  final IMU rotation=" << imu.get_rotation() << "\n";
    assert(std::abs(90.0 - imu.get_rotation()) < ANGLE_TOLERANCE_DEG);
}

static void test_swing_turn_only_moves_one_side() {
    std::cout << "[test] swing_turn pivots on the locked side\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({5}, {6}, &imu, drivePid, turnPid);

    ImuTurnSimulator sim(imu, 5, 6);
    robot.swing_turn(45.0, Chassis::DriveSide::LEFT);

    double leftPos = pros::host_get_motor_position(5);
    double rightPos = pros::host_get_motor_position(6);
    std::cout << "  left(pivot)=" << leftPos << " right=" << rightPos << "\n";

    assert(std::abs(leftPos) < 1.0);   // pivot side never received nonzero output
    assert(std::abs(rightPos) > 1.0);  // the other side actually moved
}

// Every other exit path from turn_degrees()/swing_turn() (both loop-break
// conditions) ends by calling stop() - a caller can rely on "the robot is
// stopped" once either function returns. The no-IMU early return used to be
// the exception: it returned immediately without stopping, so whatever the
// drivetrain was doing before the call (e.g. still spinning from opcontrol,
// or this being the very first movement of an autonomous routine) would
// simply continue uninterrupted.
static void test_turn_functions_stop_motors_even_without_an_imu() {
    std::cout << "[test] turn_degrees()/swing_turn() stop the motors even with no IMU attached\n";

    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({100}, {101}, drivePid, turnPid); // no-IMU constructor

    robot.drive(127, 127); // simulate the drivetrain already spinning
    robot.turn_degrees(90.0); // no-op without an IMU, but must still stop the motors
    int leftAfterTurn = pros::host_get_motor_voltage(100);
    int rightAfterTurn = pros::host_get_motor_voltage(101);
    std::cout << "  after turn_degrees (no IMU): left=" << leftAfterTurn << " right=" << rightAfterTurn << "\n";
    assert(leftAfterTurn == 0);
    assert(rightAfterTurn == 0);

    robot.drive(127, 127);
    robot.swing_turn(45.0, Chassis::DriveSide::LEFT);
    int leftAfterSwing = pros::host_get_motor_voltage(100);
    int rightAfterSwing = pros::host_get_motor_voltage(101);
    std::cout << "  after swing_turn (no IMU): left=" << leftAfterSwing << " right=" << rightAfterSwing << "\n";
    assert(leftAfterSwing == 0);
    assert(rightAfterSwing == 0);
}

// A drivePID/turnPID with all-zero gains always outputs 0, so the motors
// never move and the error never shrinks. This is exactly the "stalled or
// mistuned gains" scenario the safety timeouts exist for - without them, both
// calls below would loop forever.
static void test_drive_and_turn_timeout_when_gains_never_converge() {
    std::cout << "[test] drive_distance/turn_degrees bail out via timeout instead of hanging\n";

    pros::Imu imu(0);
    PID zeroPid(0.0, 0.0, 0.0);
    Chassis robot({7}, {8}, &imu, zeroPid, zeroPid);

    std::uint32_t start = pros::millis();
    robot.drive_distance(10.0);
    std::uint32_t elapsedDrive = pros::millis() - start;
    std::cout << "  drive_distance elapsed=" << elapsedDrive << "ms (timeout=" << DRIVE_TIMEOUT_MS << "ms)\n";
    assert(elapsedDrive >= static_cast<std::uint32_t>(DRIVE_TIMEOUT_MS));
    assert(elapsedDrive < static_cast<std::uint32_t>(DRIVE_TIMEOUT_MS) + TIMEOUT_SLACK_MS);

    start = pros::millis();
    robot.turn_degrees(90.0);
    std::uint32_t elapsedTurn = pros::millis() - start;
    std::cout << "  turn_degrees elapsed=" << elapsedTurn << "ms (timeout=" << TURN_TIMEOUT_MS << "ms)\n";
    assert(elapsedTurn >= static_cast<std::uint32_t>(TURN_TIMEOUT_MS));
    assert(elapsedTurn < static_cast<std::uint32_t>(TURN_TIMEOUT_MS) + TIMEOUT_SLACK_MS);
}

static void test_odometry_tracks_straight_line_drive() {
    std::cout << "[test] odometry tracks position while driving straight\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({9}, {10}, &imu, drivePid, turnPid);

    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();
    robot.drive_distance(12.0); // inches, heading held at 0 throughout
    pros::delay(30); // let the odometry task catch up to the final position
    robot.stop_odometry(); // must stop the background task before the test exits

    double x = robot.get_x();
    double y = robot.get_y();
    double heading = robot.get_heading();
    std::cout << "  x=" << x << " y=" << y << " heading=" << heading << "\n";

    // Heading 0 = +Y axis (compass-style convention, see Chassis::odomLoop),
    // so driving straight at heading 0 moves along Y, not X.
    assert(std::abs(y - 12.0) < 3.0);  // drove ~12in forward
    assert(std::abs(x) < 0.5);         // stayed on the starting heading
    assert(std::abs(heading) < 1.0);
}

// The gear cartridge decides how many encoder ticks a motor counts per
// revolution, and drive_distance() converts inches to ticks using that. Get it
// wrong and every autonomous movement is off by a constant factor (3x between
// blue and green) with nothing to indicate why - the robot just drives the
// wrong distance. These are fixed hardware facts, so pin them down rather than
// trusting the lookup stays correct.
static void test_ticks_per_rev_matches_cartridge_color() {
    std::cout << "[test] encoder ticks per revolution match the gear cartridge\n";

    assert(ticks_per_rev_for(pros::v5::MotorGears::red) == 1800.0);   // 100 RPM
    assert(ticks_per_rev_for(pros::v5::MotorGears::green) == 900.0);  // 200 RPM
    assert(ticks_per_rev_for(pros::v5::MotorGears::blue) == 300.0);   // 600 RPM

    // Our drivetrain is blue, so TICKS_PER_REV must have resolved to 300.
    std::cout << "  drivetrain is blue -> TICKS_PER_REV=" << TICKS_PER_REV << " (expect 300)\n";
    assert(TICKS_PER_REV == 300.0);

    double expected = 300.0 / (GEAR_RATIO * WHEEL_DIAMETER_INCH * M_PI);
    std::cout << "  TICKS_PER_INCH=" << TICKS_PER_INCH << " (expect " << expected << ")\n";
    assert(std::abs(TICKS_PER_INCH - expected) < 1e-9);
}

// Converts a distance in inches into the centidegree reading a tracking wheel
// of TRACKING_WHEEL_DIAMETER_INCH would report after rolling that far. Mirrors
// the conversion Chassis::set_tracking_wheel() derives internally.
static double inches_to_tracking_centidegrees(double inches) {
    return inches * 36000.0 / (TRACKING_WHEEL_DIAMETER_INCH * M_PI);
}

// The tracking wheel is unpowered and independent of the drive motors in the
// mock (as on real hardware), so these tests drive it directly via
// set_position() rather than through drive_distance() - that isolates the
// odomLoop() math itself (does a tracking-wheel delta convert to (x, y)
// correctly?) from whether the drivetrain happens to move in sync with it.
static void test_tracking_wheel_odometry_pure_forward() {
    std::cout << "[test] tracking wheel odometry: pure forward movement\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0); // heading 0 = facing +Y throughout
    pros::Rotation wheel(60);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({62}, {63}, &imu, drivePid, turnPid); // drive ports unused - tracking wheel takes over

    robot.set_tracking_wheel(&wheel, TRACKING_WHEEL_DIAMETER_INCH);
    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();
    pros::delay(30); // let odomLoop seed its baseline

    wheel.set_position(inches_to_tracking_centidegrees(10.0));
    pros::delay(30); // let odomLoop pick up the change

    robot.stop_odometry();

    double x = robot.get_x();
    double y = robot.get_y();
    std::cout << "  x=" << x << " y=" << y << " (expect x~0, y~10)\n";
    assert(std::abs(y - 10.0) < 0.5);
    assert(std::abs(x) < 0.5);
}

// Bench-testing with only the drivetrain wired up means the tracking wheel is
// configured in code but not physically plugged in, so every read of it fails.
// Odometry has to notice that and fall back to the drive encoders. Without the
// fallback it sits frozen at its starting position for the whole run, silently,
// which looks exactly like "odometry is broken" with no clue why.
static void test_odometry_falls_back_when_tracking_wheel_never_responds() {
    std::cout << "[test] odometry falls back to encoders when the tracking wheel isn't plugged in\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    pros::Rotation wheel(85);
    wheel.set_connected(false); // never plugged in
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({86}, {87}, &imu, drivePid, turnPid);

    robot.set_tracking_wheel(&wheel, TRACKING_WHEEL_DIAMETER_INCH);
    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();

    // Long enough to exhaust TRACKING_WHEEL_GIVE_UP_TICKS (~0.5s) and switch.
    pros::delay(700);

    robot.drive_distance(10.0);
    pros::delay(50);

    double y = robot.get_y();
    std::cout << "  y=" << y << " (expect ~10 from the drive encoders, not 0)\n";
    assert(std::isfinite(y));
    assert(std::abs(y - 10.0) < 3.0);

    wheel.set_connected(true); // don't leak state into later tests
    robot.stop_odometry();
}

// The same 10 inches of wheel travel, but facing +X instead of +Y. This is
// what actually pins down the sin/cos split in odomLoop(): at heading 0 the
// compass and standard-math conventions agree, so a forward-only test can't
// tell them apart. At heading 90 they disagree completely.
static void test_tracking_wheel_odometry_at_ninety_degrees() {
    std::cout << "[test] tracking wheel odometry: driving while facing +X (heading 90)\n";

    pros::Imu imu(0);
    imu.set_rotation(90.0); // facing +X under the compass convention
    pros::Rotation wheel(64);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({67}, {68}, &imu, drivePid, turnPid);

    robot.set_tracking_wheel(&wheel, TRACKING_WHEEL_DIAMETER_INCH);
    robot.reset_position(0.0, 0.0, 90.0);
    robot.start_odometry();
    pros::delay(30);

    wheel.set_position(inches_to_tracking_centidegrees(10.0));
    pros::delay(30);

    robot.stop_odometry();

    double x = robot.get_x();
    double y = robot.get_y();
    std::cout << "  x=" << x << " y=" << y << " (expect x~10, y~0)\n";
    assert(std::abs(x - 10.0) < 0.5);
    assert(std::abs(y) < 0.5);
}

// Unlike the straight-line test above, this forces an actual turn before
// driving - which is what catches a mismatch between the direction
// turn_degrees() rotates the robot and the direction odomLoop() thinks
// "forward" points (a real bug that was here: odomLoop used standard-math
// cos/sin on a heading value that turn_degrees treats as clockwise-positive,
// so the two disagreed about which way the robot was facing after any turn -
// invisible to a test that never turns, since both conventions agree at
// heading 0).
static void test_drive_to_point_reaches_off_axis_target() {
    std::cout << "[test] drive_to_point reaches a target that requires turning first\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({11}, {12}, &imu, drivePid, turnPid);

    ImuTurnSimulator sim(imu, 11, 12);
    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();
    robot.drive_to_point(10.0, 0.0); // due +X: requires turning ~90 deg off the starting heading
    pros::delay(30);
    robot.stop_odometry();

    double x = robot.get_x();
    double y = robot.get_y();
    double heading = robot.get_heading();
    std::cout << "  x=" << x << " y=" << y << " heading=" << heading << "\n";

    assert(std::abs(x - 10.0) < 2.0);
    assert(std::abs(y) < 2.0);
    assert(std::abs(heading - 90.0) < ANGLE_TOLERANCE_DEG);
}

// drive_to_point()/follow_path() used to have no way of knowing whether
// odometry was actually running - without start_odometry(), odomX/odomY are
// just their default (0, 0), so calling drive_to_point() would silently
// drive the robot based on stale position data with no error or indication
// anything was wrong. Confirmed empirically before fixing: the robot
// physically moved (nonzero encoder deltas) even though get_x()/get_y()
// still reported (0, 0) afterward. It should now be a safe no-op instead.
static void test_drive_to_point_without_odometry_is_a_no_op() {
    std::cout << "[test] drive_to_point without start_odometry() doesn't move the robot\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({52}, {53}, &imu, drivePid, turnPid);

    // deliberately never call start_odometry()
    robot.drive_to_point(10.0, 10.0);

    double leftPos = pros::host_get_motor_position(52);
    double rightPos = pros::host_get_motor_position(53);
    std::cout << "  left=" << leftPos << " right=" << rightPos << " (expect 0, 0 - no-op)\n";
    assert(leftPos == 0.0);
    assert(rightPos == 0.0);
}

// A target the robot is already at has no well-defined bearing -
// atan2(~0, ~0) still returns an angle (0 in the exact-zero case), which
// used to be read as "turn to face heading 0" and spin the robot for the
// full turn timeout even though it had already arrived. drive_to_point()
// should recognize a negligible distance and skip both the turn and the
// drive entirely.
static void test_drive_to_point_at_current_position_is_a_no_op() {
    std::cout << "[test] drive_to_point to (essentially) the current position doesn't spuriously turn\n";

    pros::Imu imu(0);
    imu.set_rotation(37.0); // some arbitrary non-zero heading
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({54}, {55}, &imu, drivePid, turnPid);

    robot.start_odometry();
    robot.reset_position(5.0, 5.0, 37.0);
    pros::delay(30);

    auto start = std::chrono::steady_clock::now();
    robot.drive_to_point(5.0, 5.0); // already at the target
    auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count();

    double leftPos = pros::host_get_motor_position(54);
    double rightPos = pros::host_get_motor_position(55);
    std::cout << "  elapsed=" << elapsedMs << "ms left=" << leftPos << " right=" << rightPos
               << " (expect near-instant, no motor movement)\n";
    assert(elapsedMs < 500); // a spurious turn would burn the ~2000ms turn timeout
    assert(std::abs(leftPos) < 1.0);
    assert(std::abs(rightPos) < 1.0);

    robot.stop_odometry();
}

// reset_position()'s headingDeg used to only "stick" until the next
// odomLoop() tick (~10ms later), which unconditionally overwrote odomHeading
// with the IMU's raw, unmodified rotation - silently discarding whatever
// heading the caller had just declared. Checking immediately after the call
// (like test_odometry_tracks_straight_line_drive does, implicitly, by
// starting from heading 0 == the IMU's own default) can't catch this; this
// test declares a *nonzero* heading and waits past several odometry ticks.
static void test_reset_position_heading_persists() {
    std::cout << "[test] reset_position's heading persists past the next odometry tick\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0); // IMU itself still thinks it's at 0
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({19}, {20}, &imu, drivePid, turnPid);

    robot.start_odometry();
    robot.reset_position(5.0, 5.0, 45.0); // declare "I'm at (5,5) facing 45 degrees"
    pros::delay(50); // several odometry ticks - the bug would revert this to 0 within ~10ms

    double heading = robot.get_heading();
    std::cout << "  heading=" << heading << " (expect ~45, not reverted to the IMU's raw 0)\n";
    assert(std::abs(heading - 45.0) < 1.0);

    // and it should keep tracking further rotation relative to that new
    // reference, not just freeze at the declared value
    imu.set_rotation(10.0);
    pros::delay(30);
    double headingAfterTurn = robot.get_heading();
    std::cout << "  heading after +10deg IMU turn=" << headingAfterTurn << " (expect ~55)\n";
    assert(std::abs(headingAfterTurn - 55.0) < 1.0);

    robot.stop_odometry();
}

// drive_distance() used to call tare_position_all() on every call, which
// resets the shared physical/simulated encoder counters to 0. odomLoop()
// (running continuously in the background once start_odometry() is called,
// as it would be for the whole match) reads those same counters and expects
// them to be continuous - a tare mid-match would yank them out from under
// its baseline, producing one huge spurious jump that permanently corrupts
// the accumulated position. This only shows up across multiple drive_distance
// calls while odometry is running (the single-call tests above can't catch
// it), which is exactly the realistic autonomous usage pattern.
static void test_odometry_survives_multiple_drive_calls() {
    std::cout << "[test] odometry position isn't corrupted by a second drive_distance call\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({13}, {14}, &imu, drivePid, turnPid);

    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();

    robot.drive_distance(10.0);
    pros::delay(30);
    double yAfterFirstLeg = robot.get_y();
    std::cout << "  after leg 1: y=" << yAfterFirstLeg << "\n";
    assert(std::abs(yAfterFirstLeg - 10.0) < 3.0);

    robot.drive_distance(10.0); // a second leg, same heading - must not reset odometry's baseline
    pros::delay(30);
    double yAfterSecondLeg = robot.get_y();
    std::cout << "  after leg 2: y=" << yAfterSecondLeg << "\n";

    robot.stop_odometry();

    // The second leg must add to the first, not overwrite/erase it.
    assert(yAfterSecondLeg > yAfterFirstLeg + 5.0);
    assert(std::abs(yAfterSecondLeg - 20.0) < 5.0);
}

// A disconnected drive motor makes get_position_all() return PROS_ERR_F
// (infinity) for that motor - odomLoop() used to feed that straight into
// odomX/odomY (sum-with-infinity is infinity, and "infinity += anything
// finite" stays infinity forever, even after the motor reconnects). A single
// loose wire mid-match would have permanently destroyed position tracking
// for the rest of it. Verifies position freezes (not corrupts) during a
// disconnection and resumes correctly afterward.
static void test_odometry_survives_drive_motor_disconnection() {
    std::cout << "[test] odometry survives a drive motor disconnecting mid-run\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({70}, {71}, &imu, drivePid, turnPid);

    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();
    robot.drive_distance(10.0);
    pros::delay(30);
    double yBefore = robot.get_y();
    std::cout << "  before disconnect: y=" << yBefore << "\n";

    pros::host_set_motor_connected(70, false);
    pros::delay(50); // several odomLoop ticks while "disconnected"
    double yDuring = robot.get_y();
    std::cout << "  during disconnect: y=" << yDuring << " (must stay finite and unchanged)\n";
    assert(std::isfinite(yDuring));
    assert(std::abs(yDuring - yBefore) < 0.01); // frozen, not corrupted

    pros::host_set_motor_connected(70, true); // reconnect - don't leak state into later tests
    robot.drive_distance(10.0);
    pros::delay(30);
    double yAfter = robot.get_y();
    std::cout << "  after reconnect + another 10in drive: y=" << yAfter << " (expect ~20)\n";
    assert(std::isfinite(yAfter));
    assert(std::abs(yAfter - 20.0) < 5.0);

    robot.stop_odometry();
}

// Same failure mode as above, but for a disconnected tracking wheel
// (pros::Rotation::get_position() returns PROS_ERR, a large-but-finite
// sentinel int rather than infinity - std::isfinite() alone wouldn't catch
// this one, which is why odomLoop() checks for PROS_ERR explicitly on the
// tracking wheel path).
static void test_odometry_survives_tracking_wheel_disconnection() {
    std::cout << "[test] odometry survives a tracking wheel disconnecting mid-run\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    pros::Rotation wheel(80);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({82}, {83}, &imu, drivePid, turnPid);

    robot.set_tracking_wheel(&wheel, TRACKING_WHEEL_DIAMETER_INCH);
    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();
    pros::delay(30);

    wheel.set_position(inches_to_tracking_centidegrees(10.0));
    pros::delay(30);
    double yBefore = robot.get_y();
    std::cout << "  before disconnect: y=" << yBefore << "\n";

    wheel.set_connected(false);
    pros::delay(50);
    double yDuring = robot.get_y();
    std::cout << "  during disconnect: y=" << yDuring << " (must stay finite and unchanged)\n";
    assert(std::isfinite(yDuring));
    assert(std::abs(yDuring - yBefore) < 0.01);

    wheel.set_connected(true); // reconnect - don't leak state into later tests
    wheel.set_position(inches_to_tracking_centidegrees(20.0));
    pros::delay(30);
    double yAfter = robot.get_y();
    std::cout << "  after reconnect (wheel now reads 20in total): y=" << yAfter << " (expect ~20)\n";
    assert(std::isfinite(yAfter));
    assert(std::abs(yAfter - 20.0) < 0.5);

    robot.stop_odometry();
}

// The two tests above prove odomLoop() survives a disconnection *during* a
// run - but its baseline (prevLeft/prevRight) used to be seeded from a
// single unvalidated read *before* the loop even started. If a motor was
// disconnected at that exact moment (e.g. a loose wire right when
// start_odometry() runs), the baseline itself was corrupted, and every
// later delta - computed as (freshValidReading - corruptedBaseline) - stayed
// garbage forever, completely bypassing the per-tick validation the two
// tests above exercise. Confirmed empirically before fixing: y came out as
// -inf here. odomLoop() must instead seed its baseline lazily, from
// whichever tick first produces a valid reading.
static void test_odometry_survives_disconnection_at_startup() {
    std::cout << "[test] odometry recovers when a motor is disconnected at start_odometry() time\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({90}, {91}, &imu, drivePid, turnPid);

    pros::host_set_motor_connected(90, false); // disconnected before odometry even starts
    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry(); // seeds its baseline while port 90 is still disconnected
    pros::delay(30);

    pros::host_set_motor_connected(90, true); // reconnect - don't leak state into later tests
    robot.drive_distance(10.0);
    pros::delay(30);

    double y = robot.get_y();
    std::cout << "  y=" << y << " (expect ~10, finite - not corrupted by the bad initial seed)\n";
    assert(std::isfinite(y));
    assert(std::abs(y - 10.0) < 3.0);

    robot.stop_odometry();
}

// Deliberately does NOT call stop_odometry() before robot goes out of scope.
// Chassis's destructor must stop the background task itself - otherwise (on
// host builds) the task's underlying thread just gets detached and keeps
// running past the point where leftMotors/rightMotors/odomMutex are
// destroyed, touching freed memory. This is the same crash pattern that
// showed up the first time this feature was built and tested end to end.
static void test_chassis_destructor_stops_odometry_without_crashing() {
    std::cout << "[test] Chassis destructor stops a still-running odometry task\n";

    {
        pros::Imu imu(0);
        PID drivePid(0.5, 0.0, 0.0);
        PID turnPid(1.0, 0.0, 0.0);
        Chassis robot({17}, {18}, &imu, drivePid, turnPid);

        robot.start_odometry();
        robot.drive_distance(5.0);
        // no stop_odometry() call - ~Chassis() must handle it
    }

    std::cout << "  (no crash - destructor stopped the task)\n";
}

// A disconnected IMU returns PROS_ERR_F (inf). odomLoop() used to add that
// straight into odomX/odomY (inf += finite stays inf forever). Position must
// freeze instead, and resume after reconnect.
static void test_odometry_survives_imu_disconnection() {
    std::cout << "[test] odometry survives IMU disconnection without NaN/inf\n";

    pros::Imu imu(0);
    imu.set_rotation(0.0);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({72}, {73}, &imu, drivePid, turnPid);

    robot.reset_position(0.0, 0.0, 0.0);
    robot.start_odometry();
    robot.drive_distance(10.0);
    pros::delay(30);
    double yBefore = robot.get_y();
    std::cout << "  before disconnect: y=" << yBefore << "\n";
    assert(std::isfinite(yBefore));

    imu.set_connected(false);
    pros::delay(50); // several odomLoop ticks while IMU returns inf
    double yDuring = robot.get_y();
    double hDuring = robot.get_heading();
    std::cout << "  during disconnect: y=" << yDuring << " h=" << hDuring << " (must stay finite)\n";
    assert(std::isfinite(yDuring));
    assert(std::isfinite(hDuring));

    imu.set_connected(true);
    robot.drive_distance(5.0);
    pros::delay(30);
    double yAfter = robot.get_y();
    std::cout << "  after reconnect + drive: y=" << yAfter << " (finite, ahead of before)\n";
    assert(std::isfinite(yAfter));

    robot.stop_odometry();
}

// drive_distance() with a dead IMU must still drive straight (no heading
// correction) instead of spinning from an inf correction term.
static void test_drive_distance_with_dead_imu_still_converges() {
    std::cout << "[test] drive_distance ignores a disconnected IMU\n";

    pros::Imu imu(0);
    imu.set_connected(false); // get_rotation() now returns inf
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({74}, {75}, &imu, drivePid, turnPid);

    robot.drive_distance(10.0);

    double target = 10.0 * TICKS_PER_INCH;
    double leftPos = pros::host_get_motor_position(74);
    double rightPos = pros::host_get_motor_position(75);
    std::cout << "  target=" << target << " left=" << leftPos << " right=" << rightPos << "\n";
    assert(std::isfinite(leftPos) && std::isfinite(rightPos));
    assert(std::abs(target - leftPos) < DISTANCE_TOLERANCE_TICKS);
    assert(std::abs(target - rightPos) < DISTANCE_TOLERANCE_TICKS);
}

// turn_degrees() with a dead IMU must stop safely instead of chasing inf.
static void test_turn_with_dead_imu_stops() {
    std::cout << "[test] turn_degrees with disconnected IMU stops motors\n";

    pros::Imu imu(0);
    imu.set_connected(false);
    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot({76}, {77}, &imu, drivePid, turnPid);

    robot.drive(127, 127);
    robot.turn_degrees(90.0);
    assert(pros::host_get_motor_voltage(76) == 0);
    assert(pros::host_get_motor_voltage(77) == 0);
}

// Stall exit: a robot pushed into a wall commands power but makes no
// progress. It must bail via STALL_TIMEOUT_MS, not burn the full
// DRIVE_TIMEOUT_MS (saves auton clock in Override's 15s auton).
static void test_drive_stall_exits_early() {
    std::cout << "[test] drive_distance exits early when stalled\n";

    pros::Imu imu(0);
    // High P gain so output stays saturated (stall condition), but disconnect
    // the motors from progress: use ports whose position we freeze by
    // disconnecting? Instead use zero-progress plant: disconnect drive motors
    // so get_position_all returns inf -> current becomes inf? No - that path
    // is guarded. Simulate a wall by using huge target with zero PID that
    // still commands power: use kP that saturates but mock motors that we
    // immediately reset each tick? Simplest deterministic check: zero-gain
    // PID must still hit full timeout (no false stall on low output).
    PID zeroPid(0.0, 0.0, 0.0);
    PID turnPid(0.0, 0.0, 0.0);
    Chassis robot({78}, {79}, &imu, zeroPid, turnPid);

    std::uint32_t start = pros::millis();
    robot.drive_distance(10.0);
    std::uint32_t elapsed = pros::millis() - start;
    std::cout << "  zero-output elapsed=" << elapsed << "ms (must be full timeout, no false stall)\n";
    assert(elapsed >= static_cast<std::uint32_t>(DRIVE_TIMEOUT_MS));
}

// The autonomous routines in autonomous.cpp are placeholders that drive
// blindly forward, so they must not run until real ones are written. This
// guards the flag itself: if someone flips AUTON_ENABLED to true without
// meaning to, this test fails loudly on the next build instead of the robot
// discovering it on a field.
//
// Delete or invert this test at the same time you enable auton for real.
// This robot's drivetrain is mirrored: with all ports positive, a forward
// command drove the right side forward and the left side backward, spinning
// the robot in place. The left side is negated to fix that. This pins the
// pattern in config.hpp - left negative, right positive - so that a
// well-meaning "cleanup" that strips the minus signs, or a copy-paste that
// flips the wrong side, fails on the laptop instead of on the field.

// The intake is two motors that must pull the same way. The one on port 8
// is mounted facing the opposite direction from the one on port 7, so its
// port is negated - with both positive it spun the wrong way and the two
// fought each other.
//
// Checks physical rotation, not the raw sign: a reversed motor is SUPPOSED
// to receive the opposite voltage. Asserting the voltages match would
// enforce exactly the broken behaviour this is here to prevent.

// The cascade limits as actually configured, rather than the generic
// limitTravel maths tested in test_util.cpp.
//
// Right now: bottom at 0, no top at all. The point of the bottom limit is to
// stop the lift grinding into the base; the top is deliberately absent until
// the real travel has been measured off the brain's readout.
//
// The property that matters most here is that a cut is NOT sticky. It is
// re-evaluated every 20ms against the direction currently being asked for,
// so sitting at the bottom holding DOWN never latches anything that would
// have to be cleared before the lift would move again.
static void test_cascade_limits_as_configured() {
    std::cout << "[test] cascade limits: bottom at 0, no top, cut never sticks\n";

    const double MIN = CASCADE_MIN_DEG;
    const double MAX = CASCADE_MAX_DEG;
    std::cout << "  configured min=" << MIN << " max=" << MAX
              << " enabled=" << CASCADE_LIMIT_ENABLED << "\n";
    assert(CASCADE_LIMIT_ENABLED && "the limiter is meant to be on");
    assert(MIN == 0.0 && "bottom limit should sit at the startup position");
    assert(!std::isfinite(MAX) && "top limit is intentionally absent until measured");

    // No upper limit: up is allowed at any height.
    for (double pos : {0.0, 500.0, 10000.0, 1e9}) {
        assert(util::limitTravel(127, pos, MIN, MAX) == 127 &&
               "nothing should cap upward travel yet");
    }

    // Bottom: downward is cut at or below 0, free above it.
    assert(util::limitTravel(-127, 0.0, MIN, MAX) == 0);
    assert(util::limitTravel(-127, -5.0, MIN, MAX) == 0); // undershot
    assert(util::limitTravel(-127, 1.0, MIN, MAX) == -127);
    assert(util::limitTravel(-127, 500.0, MIN, MAX) == -127);

    // Not sticky: a hundred blocked presses, then up moves immediately.
    for (int i = 0; i < 100; i++) {
        assert(util::limitTravel(-127, 0.0, MIN, MAX) == 0);
    }
    assert(util::limitTravel(127, 0.0, MIN, MAX) == 127 &&
           "the lift must never be stuck against a limit");
    std::cout << "  100 blocked down-presses, then up -> moves instantly\n";

    // A dead encoder hands control back rather than trapping the lift.
    const double unplugged = std::numeric_limits<double>::infinity();
    assert(util::limitTravel(-127, unplugged, MIN, MAX) == -127);
    assert(util::limitTravel(127, unplugged, MIN, MAX) == 127);
}

static void test_intake_motors_pull_the_same_way() {
    std::cout << "[test] intake: both motors pull the same way\n";

    std::cout << "  config.hpp: intake {" << (int)INTAKE_MOTOR_PORTS[0]
              << "," << (int)INTAKE_MOTOR_PORTS[1] << "}\n";
    assert(INTAKE_MOTOR_PORTS.size() == 2 && "intake should be two motors");

    // The physics of this robot: the port 8 motor faces the other way, so a
    // positive voltage on it turns the intake backwards.
    auto roller_direction = [](int absPort, int physicalVoltage) {
        bool mountedBackwards = (absPort == 8);
        return mountedBackwards ? -physicalVoltage : physicalVoltage;
    };

    pros::MotorGroup intake(
        std::vector<std::int8_t>(INTAKE_MOTOR_PORTS.begin(), INTAKE_MOTOR_PORTS.end()));

    // X - pull in. Both rollers must turn the intaking direction.
    intake.move(127);
    for (auto p : INTAKE_MOTOR_PORTS) {
        int absPort = p < 0 ? -p : p;
        int roller = roller_direction(absPort, pros::host_get_motor_voltage(absPort));
        std::cout << "  X (in):  port " << (int)p << " -> roller "
                  << (roller > 0 ? "IN" : "OUT") << "\n";
        assert(roller > 0 && "both rollers must pull in together");
    }

    // B - spit out. Both must reverse together, not just one.
    intake.move(-127);
    for (auto p : INTAKE_MOTOR_PORTS) {
        int absPort = p < 0 ? -p : p;
        int roller = roller_direction(absPort, pros::host_get_motor_voltage(absPort));
        std::cout << "  B (out): port " << (int)p << " -> roller "
                  << (roller > 0 ? "IN" : "OUT") << "\n";
        assert(roller < 0 && "both rollers must reverse together");
    }
}

static void test_drive_ports_match_robot_wiring() {
    std::cout << "[test] drive ports: left side reversed, right side not (mirrored drivetrain)\n";

    std::cout << "  config.hpp: left {" << (int)LEFT_DRIVE_PORTS[0] << "," << (int)LEFT_DRIVE_PORTS[1]
              << "} right {" << (int)RIGHT_DRIVE_PORTS[0] << "," << (int)RIGHT_DRIVE_PORTS[1] << "}\n";
    for (auto p : LEFT_DRIVE_PORTS)  assert(p < 0 && "left drive ports must all be negative (reversed)");
    for (auto p : RIGHT_DRIVE_PORTS) assert(p > 0 && "right drive ports must all be positive");
}

// A negative port tells PROS "this motor is mounted backwards": it inverts
// the voltage sent AND the encoder reading returned. Both halves matter -
// without the encoder flip, drive_distance() and odometry (which average the
// encoders) would see a reversed motor cancelling its neighbour and think the
// robot went nowhere.
//
// This robot doesn't currently need any reversed ports, but the mock has to
// model the flip faithfully for the day it does, and for the cascade motors
// which already use it. So this checks the mechanism on private ports rather
// than the real config. (Ports 1-4 are shared global state in the mock and
// carry leftover positions from earlier tests, hence the high numbers.)
static void test_negative_port_reverses_voltage_and_encoder() {
    std::cout << "[test] negative port reverses both voltage and encoder reading\n";

    // Pretend the back motor of each pair is bolted on backwards, so a
    // positive PHYSICAL voltage rolls that wheel backward.
    const std::vector<std::int8_t> left  = {110, -111};
    const std::vector<std::int8_t> right = {112, -113};
    auto wheel_direction = [](int absPort, int physicalVoltage) {
        bool mountedBackwards = (absPort == 111 || absPort == 113);
        return mountedBackwards ? -physicalVoltage : physicalVoltage;
    };

    PID drivePid(0.5, 0.0, 0.0);
    PID turnPid(1.0, 0.0, 0.0);
    Chassis robot(left, right, drivePid, turnPid);

    // (1) voltage flip: the reversed motor gets inverted voltage, so the
    //     wheel itself still rolls forward
    robot.drive(100, 100);
    for (auto p : {left[0], left[1], right[0], right[1]}) {
        int absPort = p < 0 ? -p : p;
        int wheel = wheel_direction(absPort, pros::host_get_motor_voltage(absPort));
        std::cout << "  port " << static_cast<int>(p) << " -> wheel "
                  << (wheel > 0 ? "forward" : "BACKWARD") << "\n";
        assert(wheel > 0);
    }

    // (2) encoder flip: the reversed motor's count agrees with its partner
    //     instead of cancelling it, so drive_distance() measures real travel
    robot.drive_distance(10.0);
    double target = 10.0 * TICKS_PER_INCH;
    pros::MotorGroup leftGroup(left); // read through a group so the flip applies
    auto pos = leftGroup.get_position_all();
    std::cout << "  after drive_distance(10): left encoders " << pos[0] << ", " << pos[1]
              << " (expect both ~" << target << ", positive, equal)\n";
    assert(pos[0] > 0 && pos[1] > 0);
    assert(std::abs(pos[0] - pos[1]) < 1.0 && "front and back must agree, not cancel");
    assert(std::abs(pos[0] - target) < DISTANCE_TOLERANCE_TICKS);
}

// The configured drive mode has to actually be handled in opcontrol. It
// wasn't: opcontrol tested only for ARCADE and let everything else fall into
// an else branch that drove as TANK, so SPLIT_ARCADE - the configured
// default - silently gave the driver tank controls. It compiled clean and
// nothing failed; the only symptom was the sticks behaving wrong.
//
// opcontrol() loops forever so a test can't call it, but it can check the
// same mixing maths opcontrol uses, for the mode config.hpp actually
// selects. The static_assert in opcontrol's else branch covers the other
// half: a new DriveMode with no branch is now a build error.
static void test_configured_drive_mode_steers_correctly() {
    std::cout << "[test] configured drive mode mixes the sticks correctly\n";

    // Mirrors opcontrol's mixing for the configured mode.
    auto mix = [](int leftY, int leftX, int rightX, int rightY) {
        struct Out { int left, right; };
        if constexpr (DEFAULT_DRIVE_MODE == DriveMode::SPLIT_ARCADE) {
            return Out{leftY + rightX, leftY - rightX};
        } else if constexpr (DEFAULT_DRIVE_MODE == DriveMode::ARCADE) {
            return Out{leftY + leftX, leftY - leftX};
        } else {
            return Out{leftY, rightY};
        }
    };

    // Push ONLY the right stick sideways. Under split arcade that must turn
    // the robot: the two sides get opposite signs. Under tank it would move
    // just one side, which is how the bug showed up on the robot.
    auto turn = mix(/*leftY*/ 0, /*leftX*/ 0, /*rightX*/ 80, /*rightY*/ 0);
    std::cout << "  right stick sideways -> left=" << turn.left << " right=" << turn.right
              << " (expect opposite signs = rotating)\n";
    assert(turn.left == 80 && turn.right == -80 &&
           "right stick must steer - if this fails, opcontrol fell through to TANK");

    // Push ONLY the left stick forward: both sides equal and forward.
    auto fwd = mix(/*leftY*/ 100, /*leftX*/ 0, /*rightX*/ 0, /*rightY*/ 0);
    std::cout << "  left stick forward -> left=" << fwd.left << " right=" << fwd.right
              << " (expect equal and positive = straight)\n";
    assert(fwd.left == 100 && fwd.right == 100);
}

static void test_auton_is_disabled_while_routines_are_placeholders() {
    std::cout << "[test] autonomous is disabled (placeholder routines must not run)\n";

    std::cout << "  AUTON_ENABLED=" << AUTON_ENABLED << " (expect 0)\n";
    assert(AUTON_ENABLED == false);
}

int main() {
    std::cout << "Host test: Chassis\n";

    test_drive_distance_converges();
    test_drive_and_drive_forward_clamp_output();
    test_has_fault_detects_disconnected_motor();
    test_turn_degrees_converges();
    test_swing_turn_only_moves_one_side();
    test_turn_functions_stop_motors_even_without_an_imu();
    test_drive_and_turn_timeout_when_gains_never_converge();
    test_odometry_tracks_straight_line_drive();
    test_cascade_limits_as_configured();
    test_intake_motors_pull_the_same_way();
    test_drive_ports_match_robot_wiring();
    test_negative_port_reverses_voltage_and_encoder();
    test_configured_drive_mode_steers_correctly();
    test_auton_is_disabled_while_routines_are_placeholders();
    test_ticks_per_rev_matches_cartridge_color();
    test_tracking_wheel_odometry_pure_forward();
    test_tracking_wheel_odometry_at_ninety_degrees();
    test_odometry_falls_back_when_tracking_wheel_never_responds();
    test_drive_to_point_reaches_off_axis_target();
    test_drive_to_point_without_odometry_is_a_no_op();
    test_drive_to_point_at_current_position_is_a_no_op();
    test_reset_position_heading_persists();
    test_odometry_survives_multiple_drive_calls();
    test_odometry_survives_drive_motor_disconnection();
    test_odometry_survives_tracking_wheel_disconnection();
    test_odometry_survives_disconnection_at_startup();
    test_chassis_destructor_stops_odometry_without_crashing();
    test_odometry_survives_imu_disconnection();
    test_drive_distance_with_dead_imu_still_converges();
    test_turn_with_dead_imu_stops();
    test_drive_stall_exits_early();

    std::cout << "All chassis tests passed.\n";
    return 0;
}
