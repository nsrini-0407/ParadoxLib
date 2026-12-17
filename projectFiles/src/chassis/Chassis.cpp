#include "81yOdom/chassis/Chassis.hpp"
#include "81yOdom/utils/math.hpp"
#include <algorithm>
#include <cstdio>

Chassis::Chassis(DrivetrainConfig drivetrain,
                 ControllerSettings lateralSettings,
                 ControllerSettings angularSettings,
                 OdomSensors sensors)
    : dt(drivetrain),
      lateralSettings(lateralSettings),
      angularSettings(angularSettings),
      lateralPID(lateralSettings.toPID()),
      angularPID(angularSettings.toPID()),
      odom(sensors) {}

// Setup 

bool Chassis::calibrate(bool calibrateImu) {
    bool ok = true;

    // Motions end with brake(); on coast the robot would roll past every target.
    setBrakeMode(pros::MotorBrake::brake);

    const OdomSensors& s = odom.sensors();
    if (calibrateImu && s.imu) {
        ok = s.imu->calibrate();
        if (!ok) {
            printf("[81yOdom] IMU calibration FAILED after retries. Heading is held and motions "
                   "will not run until it reads again (see HeadingFallback in Odom.hpp).\n");
        } else if (s.imu->isDrifting()) {
            printf("[81yOdom] IMU heading was still creeping at %+.2f deg/s after calibration - the "
                   "robot was moving while it calibrated. Hold it still and restart the program.\n",
                   s.imu->getDriftRate());
        }
    }

    TrackingWheel* wheels[] = {s.vertical1, s.vertical2, s.horizontal1, s.horizontal2};
    for (TrackingWheel* w : wheels) if (w) w->init();
    // Let every sensor report at least once with the new settings before the
    // baseline is taken, so it is not taken from a pre-init sample.
    pros::delay(50);
    for (TrackingWheel* w : wheels) if (w) w->reset();

    odom.setPose(0.0, 0.0, 0.0);
    odom.reset();

    if (!odomTaskStarted) {
        odomTaskStarted = true;
        // One step above default priority: user tasks (lift loops, printing,
        // the autonomous routine itself) can no longer make an odometry cycle
        // late, and a motion loop woken on the same tick always runs after it.
        pros::Task([this] {
            uint32_t wake = pros::millis();
            while (true) {
                odom.update();
                pros::Task::delay_until(&wake, CONTROL_PERIOD_MS);
            }
        }, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "81y_odom");
    }
    return ok;
}

void Chassis::setPose(double x, double y, double theta) { odom.setPose(x, y, theta); }
void Chassis::setPose(Pose p) { odom.setPose(p); }

//  Motion framework 

void Chassis::requestMotionStart(bool background, std::function<void()> body) {
    // Only one motion may own the drivetrain. Starting a new one while another
    // runs cancels the old one and waits for its loop to unwind, so two tasks
    // never command the motors at once.
    if (motionRunning.load()) {
        cancelRequested.store(true);
        while (motionRunning.load()) {
            // A motion running inline dies with its task when the competition
            // state changes (autonomous cut off mid-move). It can then never
            // clear the flag itself, and this loop used to wait on it forever -
            // the next autonomous run hung at its first motion.
            if (motionIsDead()) { motionRunning.store(false); break; }
            pros::delay(5);
        }
    }
    cancelRequested.store(false);
    distTravelled.store(0.0);
    lateralPID.reset();
    angularPID.reset();
    stallSince = 0;
    motionBeatMs.store(pros::millis());
    motionRunning.store(true);

    if (background) {
        // pros::Task heap-copies the callable and frees it when the body
        // returns, so nothing here has to outlive this call.
        pros::Task([this, body] {
            body();
            motionRunning.store(false);
        }, "81y_motion");
    } else {
        body();
        motionRunning.store(false);
    }
}

void Chassis::endMotion(bool keepMoving) {
    // Chained motions (speedFloor + handoffRange) hand the next motion a robot
    // that is still rolling; everything else comes to a stop.
    if (!keepMoving) brake();
}

bool Chassis::motionIsDead() const {
    return motionRunning.load() && pros::millis() - motionBeatMs.load() > MOTION_DEAD_MS;
}

void Chassis::waitForMotion() {
    while (motionRunning.load()) {
        if (motionIsDead()) { motionRunning.store(false); break; }
        pros::delay(5);
    }
}

void Chassis::waitUntilTravelled(double dist) {
    while (motionRunning.load() && !motionIsDead() && distTravelled.load() < dist) pros::delay(5);
}

void Chassis::waitForOdom(uint32_t& seenSeq) {
    motionBeatMs.store(pros::millis());
    if (!odomTaskStarted) {                 // calibrate() never ran: nothing to wait on
        pros::delay(CONTROL_PERIOD_MS);
        return;
    }
    // 1 ms polls: the odometry task runs first on its tick (it has priority),
    // so the motion loop picks the new pose up within a millisecond of it.
    // The cap keeps the loop alive if an update is ever late.
    const uint32_t t0 = pros::millis();
    while (odom.getUpdateCount() == seenSeq && pros::millis() - t0 < (uint32_t)(CONTROL_PERIOD_MS + 5)) {
        pros::delay(1);
    }
    seenSeq = odom.getUpdateCount();
}

//  Motion report 

const char* motionExitName(MotionExit e) {
    switch (e) {
        case MotionExit::SETTLED:       return "settled";
        case MotionExit::SETTLED_LOOSE: return "settled-loose";
        case MotionExit::HANDOFF:       return "handoff";
        case MotionExit::TIMEOUT:       return "TIMEOUT";
        case MotionExit::STALLED:       return "STALLED";
        case MotionExit::CANCELLED:     return "cancelled";
        case MotionExit::HEADING_LOST:  return "HEADING-LOST";
        default:                        return "none";
    }
}

void Chassis::finishMotion(const char* name, const char* target, MotionExit why, uint32_t startMs,
                           double timeoutMs, double error, const char* unit, bool keepMoving) {
    endMotion(keepMoving);

    MotionResult r;
    r.motion    = name;
    r.exit      = why;
    r.elapsedMs = pros::millis() - startMs;
    r.timeoutMs = (uint32_t)timeoutMs;
    r.error     = error;
    r.linVel    = odom.getLinearVelocity();
    r.angVel    = odom.getAngularVelocity();
    r.pose      = odom.getPose();
    lastResult  = r;
    exitCounts[(int)why].fetch_add(1);

    if (logMotions) {
        const bool moving = std::fabs(r.linVel) > 2.0 || std::fabs(r.angVel) > 10.0;
        printf("[81y] %s(%s)  %s %lu/%lu ms  left %+.2f %s  %s %.1f in/s %.0f deg/s  pose(%.1f, %.1f, %.1f)\n",
               name, target, motionExitName(why),
               (unsigned long)r.elapsedMs, (unsigned long)r.timeoutMs, error, unit,
               moving ? "MOVING" : "stopped", r.linVel, r.angVel,
               r.pose.x, r.pose.y, r.pose.theta);
    }
}

void Chassis::resetMotionStats() {
    for (auto& c : exitCounts) c.store(0);
}

void Chassis::printMotionSummary() const {
    uint32_t total = 0;
    for (const auto& c : exitCounts) total += c.load();
    auto n = [&](MotionExit e) { return (unsigned long)exitCounts[(int)e].load(); };
    printf("[81y] motions: %lu | settled %lu, settled-loose %lu, handoff %lu, TIMEOUT %lu, "
           "STALLED %lu, cancelled %lu, HEADING-LOST %lu\n",
           (unsigned long)total, n(MotionExit::SETTLED), n(MotionExit::SETTLED_LOOSE),
           n(MotionExit::HANDOFF), n(MotionExit::TIMEOUT), n(MotionExit::STALLED),
           n(MotionExit::CANCELLED), n(MotionExit::HEADING_LOST));

    const OdomHealth h = odom.health();
    printf("[81y] odometry: heading from %s | wheel fallback %s (%.0f%% agreement) | IMU gaps %lu, "
           "re-anchors %lu, cycles with heading held %lu | wheel jumps rejected %lu\n",
           h.headingLost ? "NOTHING (held)" : h.headingFromImu ? "IMU" : "WHEELS",
           h.wheelHeadingVerified ? "verified" : "NOT verified", h.wheelAgreement * 100.0,
           (unsigned long)h.imuGaps, (unsigned long)h.imuReanchors,
           (unsigned long)h.headingLostCycles, (unsigned long)h.rejectedSamples);
}

void Chassis::stopMotion() {
    if (!motionRunning.load()) return;
    cancelRequested.store(true);
    waitForMotion();
    cancelRequested.store(false);
}

bool Chassis::stalled(double elapsedMs, double error, double largeErr) {
    if (!stall.enabled)                 { stallSince = 0; return false; }
    if (elapsedMs < stall.armAfterMs)   { stallSince = 0; return false; }
    // Inside largeError the exit conditions own the decision, not this.
    if (std::fabs(error) < largeErr)    { stallSince = 0; return false; }

    const bool stopped = std::fabs(odom.getLinearVelocity())  < stall.linearVel
                      && std::fabs(odom.getAngularVelocity()) < stall.angularVel;
    if (!stopped)                       { stallSince = 0; return false; }

    const uint32_t now = pros::millis();
    if (stallSince == 0) stallSince = now;
    return (now - stallSince) >= (uint32_t)stall.timeMs;
}

//  Output 

double Chassis::turnCapFor(double driveOut, double driveRaw, double floorWhenCruising) const {
    // "Ramping up" = the slew limiter is holding the drive below what the PID
    // asked for. That is the only window where an uncapped turn term can win
    // the mix and pivot the chassis. Everywhere else, allow at least the floor
    // so heading can still be held when the drive term is legitimately small.
    const bool rampingUp = std::fabs(driveOut) < std::fabs(driveRaw) - 1e-9;
    if (rampingUp) return std::fabs(driveOut) * turnAuthority;
    return std::max(std::fabs(driveOut) * turnAuthority, floorWhenCruising);
}

void Chassis::applyOutput(double drive, double turn, double maxSpeed, double turnCap) {
    turn = clamp(turn, -turnCap, turnCap);

    double l = drive + turn;
    double r = drive - turn;

    // Desaturate preserving the left/right ratio, so steering intent survives
    // saturation instead of one side clipping and the other not.
    const double m = std::max(std::fabs(l), std::fabs(r));
    if (m > maxSpeed && m > 0.0) {
        l *= maxSpeed / m;
        r *= maxSpeed / m;
    }
    tank(l, r);
}

//  Manual drive 

void Chassis::tank(double left, double right) {
    left  = clamp(left,  -100.0, 100.0);
    right = clamp(right, -100.0, 100.0);
    if (dt.leftMotors)  dt.leftMotors->move_voltage((int)(left  * 120.0));
    if (dt.rightMotors) dt.rightMotors->move_voltage((int)(right * 120.0));
}

void Chassis::arcade(double throttle, double turn) {
    // CW-positive: positive turn = turn right = left side faster.
    double left = throttle + turn;
    double right = throttle - turn;
    const double largestOutput = std::max(std::fabs(left), std::fabs(right));

    if (largestOutput > arcadeMaxSpeed && largestOutput > 0.0) {
        const double scale = arcadeMaxSpeed / largestOutput;
        left *= scale;
        right *= scale;
    }

    tank(left, right);
}

bool Chassis::setArcadeMaxSpeed(double maxSpeed) {
    if (!std::isfinite(maxSpeed)) return false;
    arcadeMaxSpeed = std::max(0.0, std::min(100.0, maxSpeed));
    return true;
}

void Chassis::brake() {
    if (dt.leftMotors)  dt.leftMotors->brake();
    if (dt.rightMotors) dt.rightMotors->brake();
}

void Chassis::setBrakeMode(pros::MotorBrake mode) {
    if (dt.leftMotors)  dt.leftMotors->set_brake_mode_all(mode);
    if (dt.rightMotors) dt.rightMotors->set_brake_mode_all(mode);
}
