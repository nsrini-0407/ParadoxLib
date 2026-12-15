#pragma once
#include "81yOdom/odometry/Odom.hpp"
#include "81yOdom/pid/PID.hpp"
#include "81yOdom/sensors/WallSensor.hpp"
#include "81yOdom/utils/math.hpp"
#include "pros/motor_group.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cmath>
#include <functional>


struct DrivetrainConfig {
    pros::MotorGroup* leftMotors  = nullptr;
    pros::MotorGroup* rightMotors = nullptr;
    double trackWidth    = 12.0;   // inches, center-to-center of left/right drive wheels
    double wheelDiameter = 3.25;   // inches, drive wheel - used by the encoder fallback
    double gearRatio     = 1.0;    // drive-wheel revs per motor rev (external gearing only)
};

// Tuning for one axis (lateral = driving, angular = turning).
//
// Units: error in inches (lateral) or degrees (angular); output in percent.
//
// Exit conditions: the motion ends when |error| has stayed under smallError
// for smallErrorTimeout ms, OR under largeError for largeErrorTimeout ms,
// whichever comes first. The large pair is the safety net - a motion that
// stalls 1.5" short still exits promptly instead of burning its timeout.
struct ControllerSettings {
    double kP = 0.0;
    double kI = 0.0;
    double kD = 0.0;
    double windupRange = 0.0;          // integrate only within this error; 0 = always

    double smallError        = 1.0;    // in or deg
    double smallErrorTimeout = 100;    // ms
    double largeError        = 3.0;    // in or deg
    double largeErrorTimeout = 500;    // ms

    double slew = 0.0;                 // max output change per second; 0 = off

    // Separate limit for BRAKING (output shrinking toward zero), %/s.
    //   NAN (default)  braking is limited by `slew` too - the original
    //                  symmetric behaviour, unchanged.
    //   0              braking is not limited; `slew` only limits acceleration.
    //   e.g. 900       braking is limited, but 3x faster than a slew of 300.
    // With the symmetric limit the PID cannot stop the robot where it wants
    // to (see slewSplit in math.hpp). Turning this on changes how every motion
    // ends, so gains and timeouts tuned without it need re-tuning - try it per
    // motion first:  chassis.turnToAngle(90, 1500, {.turnTune = {.brakeSlew = 900}});
    double brakeSlew = NAN;

    double dFilter = 0.6;              // derivative low-pass 0..1

    PIDConfig toPID() const {
        PIDConfig c;
        c.kP = kP; c.kI = kI; c.kD = kD;
        c.windupRange = windupRange;
        c.dFilter = dFilter;
        return c;
    }
};

// Per-motion override of a ControllerSettings. Any field left as NAN keeps the
// chassis's configured value, so overriding only kP does not also reset the
// exit conditions to struct defaults. Applies to that one motion only.
//
//   chassis.turnToAngle(90, 1000, {.turnTune = {.kP = 3, .kD = 25}});
struct ControllerOverride {
    double kP = NAN;
    double kI = NAN;
    double kD = NAN;
    double windupRange = NAN;

    double smallError        = NAN;
    double smallErrorTimeout = NAN;
    double largeError        = NAN;
    double largeErrorTimeout = NAN;

    double slew      = NAN;
    double brakeSlew = NAN;
    double dFilter   = NAN;

    ControllerSettings applyTo(ControllerSettings base) const {
        auto pick = [](double over, double& field) { if (!std::isnan(over)) field = over; };
        pick(kP, base.kP);
        pick(kI, base.kI);
        pick(kD, base.kD);
        pick(windupRange, base.windupRange);
        pick(smallError, base.smallError);
        pick(smallErrorTimeout, base.smallErrorTimeout);
        pick(largeError, base.largeError);
        pick(largeErrorTimeout, base.largeErrorTimeout);
        pick(slew, base.slew);
        pick(brakeSlew, base.brakeSlew);
        pick(dFilter, base.dFilter);
        return base;
    }
};

// The output limiter every motion uses. brakeSlew unset = the original
// symmetric slew(), bit for bit.
inline double applySlew(double target, double current, const ControllerSettings& c, double dt) {
    if (std::isnan(c.brakeSlew)) return slew(target, current, c.slew, dt);
    return slewSplit(target, current, c.slew, c.brakeSlew, dt);
}

// Why a motion ended.
enum class MotionExit {
    NONE,           // no motion has finished yet
    SETTLED,        // inside smallError for smallErrorTimeout - a clean finish
    SETTLED_LOOSE,  // inside largeError for largeErrorTimeout
    HANDOFF,        // reached handoffRange; handed to the next motion without braking
    TIMEOUT,        // ran out of time - the robot was NOT where it was asked to be
    STALLED,        // far from target and not moving (hit something)
    CANCELLED,      // another motion or stopMotion() took over
    HEADING_LOST,   // no trusted heading source (IMU down, wheel fallback unverified)
};
const char* motionExitName(MotionExit e);

// What the last motion did. Read it after the motion has finished.
struct MotionResult {
    const char* motion    = "";               // "turnToAngle", "driveToPoint", ...
    MotionExit  exit      = MotionExit::NONE;
    uint32_t    elapsedMs = 0;
    uint32_t    timeoutMs = 0;
    double      error     = 0.0;              // what was left: inches for drives, degrees for turns
    double      linVel    = 0.0;              // in/s at the moment it ended
    double      angVel    = 0.0;              // deg/s at the moment it ended
    Pose        pose;                         // where odometry had the robot
};

// Stall detection. If the robot is far from target and not moving, the motion
// has hit something. Exiting promptly is nearly always better than waiting
// out the timeout in a match.
struct StallSettings {
    bool   enabled     = true;
    double linearVel   = 1.0;   // in/s  - below this counts as stopped
    double angularVel  = 5.0;   // deg/s
    double timeMs      = 300;   // stopped this long => exit
    double armAfterMs  = 400;   // ignore the first N ms while the drive spins up
};

// ─── Per-motion options. Everything has a sensible default; override only

struct DriveToPointOptions {
    bool   reverse        = false;  // true = drive to the point backwards
    double speedCap       = 100;    // percent
    double speedFloor     = 0;      // chaining: never drop below this, and hand off at handoffRange
    double handoffRange   = 0;      // inches; > 0 hands off early WITHOUT braking (momentum carries)
    ControllerOverride driveTune{}; // per-motion PID / exit overrides
    ControllerOverride turnTune{};
    bool   background     = false;  // true = start the move and return immediately
};

// Boomerang controller: arrives at (x, y) already pointing at `theta`. Best
// for heading changes under ~120 deg. For a full reversal (arrive facing back
// the way you came) it lands ~1 in / ~4 deg off - do turnToAngle first, or
// chain a turnToAngle after it.
struct DriveToPoseOptions {
    bool   reverse         = false;
    double speedCap        = 100;
    double speedFloor      = 0;
    double handoffRange    = 0;
    double carrot          = 0.6;   // boomerang carrot distance factor, 0..1. Higher = wider arc
    double cornerGrip      = 2.0;   // cornering aggressiveness: ~2 all-omni, ~8 with traction wheels
    ControllerOverride driveTune{}; // per-motion PID / exit overrides
    ControllerOverride turnTune{};
    bool   background      = false;
};

struct TurnToAngleOptions {
    double speedCap       = 100;
    double speedFloor     = 0;      // floor to beat static friction on the last few degrees
    double handoffRange   = 0;      // degrees
    ControllerOverride turnTune{};  // per-motion PID / exit overrides
    bool   background     = false;
};

enum class Pivot { LEFT, RIGHT };            // the side a swing turn pivots around
enum class Spin { SHORTEST, CW, CCW };

// Swing turn: one side of the drive is held in place and the other side drives,
// so the robot pivots about the locked wheel instead of its center. Which way
// the robot moves falls out of the geometry: pivot LEFT and turn CW and the
// right side drives backward; pivot LEFT and turn CCW and it drives forward.
// Use `spin` to force the long way round when you need a specific one.
struct SwingToAngleOptions {
    Spin   spin           = Spin::SHORTEST;
    double speedCap       = 100;
    double speedFloor     = 0;
    double handoffRange   = 0;      // degrees
    ControllerOverride turnTune{};  // per-motion PID / exit overrides
    bool   background     = false;
};

struct DriveDistanceOptions {
    double speedCap       = 100;
    double speedFloor     = 0;
    double handoffRange   = 0;
    double holdAngle      = NAN;    // hold this heading (deg). NAN = hold whatever we start at
    ControllerOverride driveTune{}; // per-motion PID / exit overrides
    ControllerOverride turnTune{};
    bool   background     = false;
};

class Chassis {
    public:
        Chassis(DrivetrainConfig drivetrain,
                ControllerSettings lateralSettings,
                ControllerSettings angularSettings,
                OdomSensors sensors);

        // Calibrates the IMU (with retry), zeroes every sensor, and starts the
        // 10ms odometry task. Call ONCE from initialize(). Returns false if the
        // IMU could not be calibrated - odometry then falls back to
        // wheel-derived heading if two vertical wheels exist.
        bool calibrate(bool calibrateImu = true);

        void setPose(double x, double y, double theta);
        void setPose(Pose p);
        Pose getPose() const { return odom.getPose(); }

        // Motions (blocking unless options.background)
        void turnToAngle(double theta, double timeoutMs, TurnToAngleOptions o = {});
        void swingToAngle(double theta, Pivot pivotSide, double timeoutMs, SwingToAngleOptions o = {});
        void driveToPoint(double x, double y, double timeoutMs, DriveToPointOptions o = {});
        void driveToPose(double x, double y, double theta, double timeoutMs, DriveToPoseOptions o = {});
        void driveDistance(double distance, double timeoutMs, DriveDistanceOptions o = {});

        // Background-motion control
        void waitForMotion();
        // Block until the running motion has travelled `dist` (inches for
        // drives, degrees for turns) or finished. Lets you fire an intake
        // partway through a move.
        void waitUntilTravelled(double dist);
        void stopMotion();
        bool isMoving() const { return motionRunning.load(); }

        // Motion report
        //
        // Every motion prints one line when it ends, e.g.
        //   [81y] turnToAngle(-90.0)  TIMEOUT 650/650 ms  left +7.31 deg  moving 0.4 in/s 85 deg/s  pose(-0.2,-12.4,-82.7)
        // TIMEOUT with the robot still moving means the motion was cut off
        // mid-swing: where it ends then depends on battery and timing, which
        // is run-to-run variance. Set logMotions = false to silence it.
        bool logMotions = true;
        MotionResult lastMotion() const { return lastResult; }
        // Tally of exits since the last resetMotionStats(), plus odometry
        // fault counters. Call at the end of a routine.
        void printMotionSummary() const;
        void resetMotionStats();
        uint32_t motionExitCount(MotionExit e) const { return exitCounts[(int)e].load(); }

        // Distance-sensor wall resets. See docs/DistanceSensors.md.
        //
        // resetFromWall: read `sensor`, work out where the robot must be for
        // that reading given the wall's position, and move the pose's x (or y)
        // there. Returns ok=false and changes nothing if the reading cannot be
        // trusted - `reason` says why.
        WallResetResult resetFromWall(const WallSensor& sensor, Wall wall, WallResetOptions o = {});
        // learnWall: the reverse. With the robot at a pose you trust, returns
        // (and prints) where the wall the sensor is looking at must be. Paste
        // that number into wallX()/wallY() in your routine.
        double learnWall(const WallSensor& sensor, Wall::Axis axis, WallResetOptions o = {});
        // Median distance in inches from `samples` readings, NAN if unreadable.
        double readWallSensor(const WallSensor& sensor, int samples = 5, int sampleGapMs = 35);

        // Manual drive (percent, -100..100) 
        void tank(double left, double right);
        void arcade(double throttle, double turn);
        bool setArcadeMaxSpeed(double maxSpeed);
        double getArcadeMaxSpeed() const { return arcadeMaxSpeed; }
        void brake();
        void setBrakeMode(pros::MotorBrake mode);

        // Diagnostics / tuning
        void checkWheelDirections(pros::Controller& controller);
        // Equal open-loop voltage to both sides; reports per-side travel and
        // heading drift. Nonzero => mechanical asymmetry.
        void tuneDriveBalance(int ms = 1500, double percent = 50);
        void measureTrackingOffsets(pros::Controller& controller, double degrees = 720);
        void measureImuScalar(pros::Controller& controller, int turns = 5);
        void measureWheelDiameter(pros::Controller& controller, double actualInches = 48);

        // Acess
        Odom& getOdom() { return odom; }
        PID&  getLateralPID() { return lateralPID; }
        PID&  getAngularPID() { return angularPID; }
        ControllerSettings& lateral() { return lateralSettings; }
        ControllerSettings& angular() { return angularSettings; }
        StallSettings stall;                       

        double turnAuthority = 0.4;

        static constexpr int    CONTROL_PERIOD_MS = 10;
        static constexpr double CLOSE_RANGE_IN    = 7.5;
        static constexpr double CLOSE_TURN_CAP    = 12.0;
        // A motion loop that has not ticked for this long is dead (its task was
        // killed mid-motion when the competition state changed).
        static constexpr uint32_t MOTION_DEAD_MS        = 250;
        // Heading untrusted for longer than this ends the running motion.
        static constexpr uint32_t HEADING_LOST_ABORT_MS = 60;

    private:
        // Motion framework
        void   requestMotionStart(bool background, std::function<void()> body);
        bool   cancelled() const { return cancelRequested.load(); }
        void   endMotion(bool keepMoving);
        // Ends a motion: brakes (unless handing off), records and prints the result.
        void   finishMotion(const char* name, const char* target, MotionExit why, uint32_t startMs,
                            double timeoutMs, double error, const char* unit, bool keepMoving);
        // Blocks until the odometry task has published a pose newer than
        // `seenSeq`, then updates it. This is the motion loops' clock: each
        // iteration runs on a pose that is at most ~1 ms old, instead of at a
        // random 0-9 ms offset from the odometry tick that differed per motion.
        void   waitForOdom(uint32_t& seenSeq);
        bool   headingLost() const { return odom.headingLostForMs() > HEADING_LOST_ABORT_MS; }
        // True if a motion is flagged as running but its loop stopped ticking.
        bool   motionIsDead() const;
        // Drive/turn mixer: clamps |turn| to turnCap, desaturates preserving the
        // left/right ratio, sends voltage.
        void   applyOutput(double drive, double turn, double maxSpeed, double turnCap);
        // Turn cap for this cycle. See turnAuthority.
        double turnCapFor(double driveOut, double driveRaw, double floorWhenCruising) const;
        // True once the robot has been stationary while still far from target.
        bool   stalled(double elapsedMs, double error, double largeErr);

        DrivetrainConfig   dt;
        ControllerSettings lateralSettings;
        ControllerSettings angularSettings;
        PID lateralPID;
        PID angularPID;
        Odom odom;
        double arcadeMaxSpeed = 100.0;

        std::atomic<bool>   motionRunning{false};
        std::atomic<bool>   cancelRequested{false};
        std::atomic<double> distTravelled{0.0};
        std::atomic<uint32_t> motionBeatMs{0};     // last time a motion loop ticked
        std::atomic<uint32_t> exitCounts[8] = {};
        MotionResult lastResult;
        bool odomTaskStarted = false;
        uint32_t stallSince = 0;
};
