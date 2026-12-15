#include "81yOdom/odometry/Odom.hpp"
#include "81yOdom/utils/math.hpp"
#include "pros/rtos.hpp"
#include <cmath>


void Odom::setPose(Pose p) {
    // IMU re-zero and prevRotation must change together under the lock. If
    // update() read the IMU in the old frame and diffed it against the new
    // prevRotation, the whole setPose heading change was integrated as one
    // cycle of rotation.
    //
    // If the IMU is unreadable right now setRotation() is a no-op; prevRotation
    // still moves, and update() re-anchors the sensor to it when it returns.
    ScopedLock lock(mutex);
    if (s.imu) s.imu->setRotation(p.theta);
    pose = p;
    prevRotation = p.theta;
    havePrevRotation = true;
}

Pose Odom::getPose() const {
    ScopedLock lock(mutex);
    return pose;
}

OdomSample Odom::sample() const {
    ScopedLock lock(mutex);
    OdomSample out;
    out.pose = pose;
    out.stampMs = lastUpdateMs;
    out.seq = updateCount.load();
    return out;
}

void Odom::shift(double dx, double dy) {
    ScopedLock lock(mutex);
    pose.x += dx;
    pose.y += dy;
}

OdomHealth Odom::health() const {
    ScopedLock lock(mutex);
    OdomHealth h;
    h.headingFromImu       = headingFromImu;
    h.headingLost          = headingLost;
    h.wheelAgreement       = wheelAgreement;
    h.wheelHeadingVerified = wheelAgreement > AGREE_TRUST;
    h.imuGaps              = imuGaps;
    h.imuReanchors         = imuReanchors;
    h.headingLostCycles    = headingLostCycles;
    h.rejectedSamples      = rejectedSamples;
    return h;
}

uint32_t Odom::headingLostForMs() const {
    ScopedLock lock(mutex);
    if (!headingLost) return 0;
    const uint32_t d = pros::millis() - headingLostSinceMs;
    return d ? d : 1;
}

void Odom::reset() {
    ScopedLock lock(mutex);
    TrackingWheel* wheels[] = {s.vertical1, s.vertical2, s.horizontal1, s.horizontal2};
    for (TrackingWheel* w : wheels) if (w) w->recordPosition();
    if (s.imu) {
        const double r = s.imu->getRotation();
        if (std::isfinite(r)) { prevRotation = r; havePrevRotation = true; }
    }
    lastUpdateMs = pros::millis();
}

bool Odom::anyWheelFaulted() const {
    TrackingWheel* wheels[] = {s.vertical1, s.vertical2, s.horizontal1, s.horizontal2};
    for (TrackingWheel* w : wheels) if (w && w->isFaulted()) return true;
    return false;
}

double Odom::getLinearVelocity()  const { ScopedLock l(mutex); return linVel; }
double Odom::getAngularVelocity() const { ScopedLock l(mutex); return angVel; }

void Odom::update() {
    // Held for the whole cycle so setPose() can never land between the sensor
    // reads and the integration. Reads are cached values - this is microseconds.
    ScopedLock lock(mutex);

    //  Sample every sensor once, as close together as possible 
    const double dV1 = s.vertical1   ? s.vertical1->update()   : 0.0;
    const double dV2 = s.vertical2   ? s.vertical2->update()   : 0.0;
    const double dH1 = s.horizontal1 ? s.horizontal1->update() : 0.0;
    const double dH2 = s.horizontal2 ? s.horizontal2->update() : 0.0;
    const double imuRot = s.imu ? s.imu->getRotation() : NAN;

    const uint32_t now = pros::millis();
    double dt = (now - lastUpdateMs) / 1000.0;
    lastUpdateMs = now;
    if (dt <= 0.0 || dt > 0.5) dt = 0.01;   // first cycle / after a stall

    // A wheel cannot physically roll further than this in one cycle. A bigger
    // delta is a sensor glitch (a stale/late reset, a one-revolution count
    // jump) and is dropped instead of being integrated into the pose.
    const double maxStep = MAX_WHEEL_SPEED * dt + 0.5;
    auto usable = [&](TrackingWheel* w, double d) {
        if (!w || w->isFaulted()) return false;
        if (std::fabs(d) > maxStep) { rejectedSamples++; return false; }
        return true;
    };
    const bool v1ok = usable(s.vertical1,   dV1);
    const bool v2ok = usable(s.vertical2,   dV2);
    const bool h1ok = usable(s.horizontal1, dH1);
    const bool h2ok = usable(s.horizontal2, dH2);

    //  Heading change 
    //
    // The IMU is the heading source. Three things can go wrong with it, and
    // each used to end in a robot pointing the wrong way:
    //
    //  1. It becomes unreadable for a while (cable, port, static). The wheels
    //     carried the heading through the gap, but prevRotation stayed at the
    //     last good reading - so when the IMU returned, `imuRot - prevRotation`
    //     was the whole rotation during the gap and it was added a second time.
    //  2. It loses power and comes back counting from zero. That difference
    //     was integrated as one cycle of rotation: the heading jumped by
    //     however far the robot was from its starting heading.
    //  3. The wheel fallback itself can be inverted without anyone knowing
    //     (see HeadingFallback).
    //
    // So: prevRotation is carried through a gap, a sensor that returns (or
    // steps further than a robot can turn in one cycle) is re-anchored to the
    // carried heading instead of being believed, and the wheels are only used
    // for heading once they have agreed with the IMU.
    const double maxHeadingStep = MAX_TURN_RATE * dt + 2.0;

    double wheelStep = 0.0;
    bool   wheelStepOk = false;
    if (v1ok && v2ok) {
        const double span = s.vertical2->getOffset() - s.vertical1->getOffset();
        if (std::fabs(span) > 1e-6) {
            wheelStep = toDeg((dV1 - dV2) / span);
            wheelStepOk = std::fabs(wheelStep) <= maxHeadingStep;
        }
    }
    const bool trustWheels = wheelStepOk
        && (headingFallback == HeadingFallback::ALWAYS
            || (headingFallback == HeadingFallback::VERIFIED && wheelAgreement > AGREE_TRUST));

    double dThetaDeg = 0.0;
    if (std::isfinite(imuRot)) {
        if (!havePrevRotation) { prevRotation = imuRot; havePrevRotation = true; }
        double step = imuRot - prevRotation;

        if (imuWasBad || std::fabs(step) > maxHeadingStep) {
            // Its zero no longer lines up with the heading we carried. Slide
            // the zero so it reads the carried heading, and take this one
            // cycle's rotation from the wheels if they are trusted.
            imuReanchors++;
            step = trustWheels ? wheelStep : 0.0;
            const double carried = prevRotation + step;
            s.imu->shiftRotation(carried - imuRot);
            prevRotation = carried;
        } else {
            if (wheelStepOk && std::fabs(step) > AGREE_MIN_STEP) {
                // Healthy IMU and a real turn: score whether the wheels agree.
                const double ratio = wheelStep / step;
                const double agrees = (ratio > AGREE_RATIO_MIN && ratio < AGREE_RATIO_MAX) ? 1.0 : 0.0;
                wheelAgreement = lowPass(wheelAgreement, agrees, 0.98);
            }
            prevRotation = imuRot;
        }

        dThetaDeg = step;
        headingFromImu = true;
        imuWasBad = false;
        headingLost = false;
    } else {
        if (!imuWasBad) imuGaps++;
        imuWasBad = true;
        headingFromImu = false;
        if (trustWheels) {
            dThetaDeg = wheelStep;
            prevRotation += wheelStep;      // carry the heading through the gap
            havePrevRotation = true;
            headingLost = false;
        } else {
            // No trusted source: hold theta. Motions see headingLostForMs()
            // and stop rather than steer on a heading that is not updating.
            if (!headingLost) { headingLost = true; headingLostSinceMs = now; }
            headingLostCycles++;
        }
    }

    const double dTheta = toRad(dThetaDeg);

    //  Forward displacement of the tracking center
    double dY = 0.0; int nV = 0;
    if (v1ok) { dY += dV1 + s.vertical1->getOffset() * dTheta; nV++; }
    if (v2ok) { dY += dV2 + s.vertical2->getOffset() * dTheta; nV++; }
    if (nV) dY /= nV;

    // Lateral displacement of the tracking center 
    double dX = 0.0; int nH = 0;
    if (h1ok) { dX += dH1 - s.horizontal1->getOffset() * dTheta; nH++; }
    if (h2ok) { dX += dH2 - s.horizontal2->getOffset() * dTheta; nH++; }
    if (nH) dX /= nH;

    //  Arc -> chord, then rotate into the field frame 
    // The wheels measured arc lengths. The straight-line displacement over the
    // cycle is the chord, 2*R*sin(dθ/2), and it points along the heading the
    // robot held at the MIDPOINT of the arc. The same scale applies to both
    // components - scaling only one of them was the original lateral bug.
    const double k = chordScale(dTheta);
    const double localX = dX * k;
    const double localY = dY * k;

    const double newTheta = pose.theta + dThetaDeg;
    const double avg = toRad(newTheta) - dTheta / 2.0;
    const double fx = localY * std::sin(avg) + localX * std::cos(avg);
    const double fy = localY * std::cos(avg) - localX * std::sin(avg);

    pose.x += fx;
    pose.y += fy;
    pose.theta = normalizeAngle(newTheta);

    // Velocities. Forward speed is signed along the robot's own axis; heavy
    // filtering because these feed stall detection, not the control loop.
    linVel = lowPass(linVel, localY / dt, 0.7);
    angVel = lowPass(angVel, dThetaDeg / dt, 0.7);

    updateCount.fetch_add(1);
}
