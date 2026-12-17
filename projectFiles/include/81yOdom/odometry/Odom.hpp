#pragma once
#include "81yOdom/sensors/TrackingWheel.hpp"
#include "81yOdom/sensors/IMU.hpp"
#include "81yOdom/odometry/Pose.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cstdint>


struct OdomSensors {
    TrackingWheel* vertical1   = nullptr;
    TrackingWheel* vertical2   = nullptr;
    TrackingWheel* horizontal1 = nullptr;
    TrackingWheel* horizontal2 = nullptr;
    IMU*           imu         = nullptr;
};

// What supplies heading while the IMU is unreadable.
//
//   VERIFIED  the two vertical tracking wheels, but only once they have been
//             seen to agree with the IMU during real turns. With symmetric
//             offsets a left/right swap is invisible while the IMU works (the
//             two offset terms cancel), so an unchecked fallback can run with
//             its sign inverted - and an inverted heading is positive feedback:
//             the robot spins. Until verified, heading is HELD and motions stop.
//   ALWAYS    the wheels, unconditionally (the library's old behaviour).
//   NEVER     hold heading; motions stop until the IMU is back.
enum class HeadingFallback { VERIFIED, ALWAYS, NEVER };

// One odometry update: the pose, when it was computed, and its sequence number.
struct OdomSample {
    Pose     pose;
    uint32_t stampMs = 0;   // pros::millis() of the update that produced `pose`
    uint32_t seq     = 0;   // counts updates; changes exactly when a new pose is published
};

// Fault counters. All zero / true on a healthy robot.
struct OdomHealth {
    bool     headingFromImu       = true;   // false = running on the wheel fallback right now
    bool     headingLost          = false;  // true = no trusted heading source right now
    bool     wheelHeadingVerified = false;  // the wheel fallback has agreed with the IMU
    double   wheelAgreement       = 0.0;    // 0..1, share of recent turning cycles the wheels agreed
    uint32_t imuGaps              = 0;      // times the IMU became unreadable
    uint32_t imuReanchors         = 0;      // times the IMU came back / jumped and was re-zeroed
    uint32_t headingLostCycles    = 0;      // cycles integrated with heading held
    uint32_t rejectedSamples      = 0;      // tracking-wheel jumps thrown out
};

class Odom {
    public: 
        explicit Odom(OdomSensors sensors) : s(sensors) {}
        void setPose(Pose p);

        void setPose(double x, double y, double theta) { setPose(Pose{x, y, theta}); }

        Pose getPose() const;

        // Pose together with the time and sequence number of the update that
        // produced it. Control loops use the stamp for dt, so the derivative is
        // taken over the interval the pose change actually covers.
        OdomSample sample() const;

        // Number of updates so far. Lock-free; poll it to wait for a fresh pose.
        uint32_t getUpdateCount() const { return updateCount.load(); }

        // Move the pose by (dx, dy) inches without touching heading. One atomic
        // step, so a correction computed from an earlier pose still lands
        // correctly on a robot that has moved since (used by wall resets).
        void shift(double dx, double dy);

        void reset();

        void update();

        // Velocity estimates from the last few cycles, low-passed.
        double getLinearVelocity()  const;   // inches / second, signed along robot forward
        double getAngularVelocity() const;   // degrees / second, CW positive

        // Diagnostics
        bool isHeadingFromImu() const { return headingFromImu; }
        bool anyWheelFaulted() const;
        // Wheel samples thrown out as physically impossible jumps. Should stay
        // 0; if it climbs, a sensor or its cable is glitching.
        uint32_t getRejectedSamples() const { return rejectedSamples; }
        OdomHealth health() const;
        // How long there has been no trusted heading source, ms. 0 = heading is fine.
        uint32_t headingLostForMs() const;

        // See HeadingFallback. Set before or after calibrate(); takes effect next cycle.
        HeadingFallback headingFallback = HeadingFallback::VERIFIED;

        // in/s - comfortably above any V5 drivetrain's top speed.
        static constexpr double MAX_WHEEL_SPEED = 200.0;
        // deg/s - no V5 robot turns this fast. A bigger heading step in one
        // cycle is the sensor's zero moving, not the robot.
        static constexpr double MAX_TURN_RATE = 2000.0;
        // Wheel-derived and IMU heading steps must be within this ratio band
        // to count as agreeing, and the turn must be at least this fast to be
        // worth comparing (slower and the ratio is dominated by noise).
        static constexpr double AGREE_RATIO_MIN  = 0.6;
        static constexpr double AGREE_RATIO_MAX  = 1.6;
        static constexpr double AGREE_MIN_STEP   = 0.3;    // deg per cycle (~30 deg/s)
        static constexpr double AGREE_TRUST      = 0.5;    // agreement above this = verified

        const OdomSensors& sensors() const { return s; }

    private: 
        OdomSensors s;
        Pose pose;
        double prevRotation = 0.0;       // heading carried in the IMU's unbounded frame (deg)
        bool   havePrevRotation = false;
        uint32_t lastUpdateMs = 0;
        double linVel = 0.0, angVel = 0.0;
        bool headingFromImu = true;
        uint32_t rejectedSamples = 0;

        bool     imuWasBad = false;      // IMU was unreadable on the previous cycle
        bool     headingLost = false;
        uint32_t headingLostSinceMs = 0;
        uint32_t imuGaps = 0;
        uint32_t imuReanchors = 0;
        uint32_t headingLostCycles = 0;
        double   wheelAgreement = 0.0;

        std::atomic<uint32_t> updateCount{0};
        mutable pros::Mutex mutex;
};

class ScopedLock {
    public:
        explicit ScopedLock(pros::Mutex& m) : m(m), held(m.take(TIMEOUT_MAX)) {}
        ~ScopedLock() { if (held) m.give(); }
        ScopedLock(const ScopedLock&) = delete;
        ScopedLock& operator=(const ScopedLock&) = delete;
    private:
        pros::Mutex& m;
        bool held;
};
