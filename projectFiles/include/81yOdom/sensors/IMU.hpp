#pragma once
#include "pros/imu.hpp"
#include "pros/rtos.hpp"
#include "pros/error.h"
#include "81yOdom/utils/math.hpp"
#include <cmath>
#include <cstdint>

// V5 Inertial Sensor wrapper.
//
// Built on get_rotation(), which is continuous (no 0/360 wrap) and clockwise
// positive natively - exactly the library's heading convention, so no sign
// flip is needed. Working in unbounded rotation means the odometry can take a
// simple difference for dTheta and a drift scalar can be applied cleanly.
class IMU {
    public: 
        explicit IMU(int port) : imu(port) {}

        // Blocking calibration with retry.
        //
        // After the sensor reports done, the heading is watched for
        // DRIFT_CHECK_MS. A sensor calibrated while the robot was being carried
        // or bumped comes out with a gyro bias and its heading creeps for the
        // whole match (3 deg/s of bias is ~45 deg by the end of a 15 s routine).
        // If it creeps here, the calibration is thrown away and repeated. If it
        // still creeps on the last attempt the sensor is used anyway and
        // isDrifting() reports it, so the caller can warn the driver.
        bool calibrate(int maxAttempts = 3) {
            drifting = false;
            driftRate = 0.0;
            for (int attempt = 1; attempt <= maxAttempts; attempt++) {
                if (imu.reset(true) == PROS_ERR) {
                    pros::delay(250);
                    continue;
                }
                // reset(true) returns when the sensor says it is done; give it
                // a beat and confirm it actually produces numbers.
                pros::delay(50);
                if (imu.is_calibrating() || !std::isfinite(imu.get_rotation())) {
                    pros::delay(250);
                    continue;
                }

                // Fastest rate the sensor supports. At the 10 ms default the
                // heading is up to 10 ms older than the 5 ms tracking wheels it
                // is combined with, and that skew is fixed at boot - so the
                // odometry error it causes in curves differs run to run.
                imu.set_data_rate(DATA_RATE_MS);

                const double r0 = imu.get_rotation();
                pros::delay(DRIFT_CHECK_MS);
                const double r1 = imu.get_rotation();
                driftRate = (r1 - r0) / (DRIFT_CHECK_MS / 1000.0);
                drifting = !std::isfinite(driftRate) || std::fabs(driftRate) > MAX_DRIFT_DEG_PER_SEC;
                if (drifting && attempt < maxAttempts) continue;   // moved during calibration: redo it

                imu.tare_rotation();
                pros::delay(20);   // let smart-port tare packet apply before callers sample raw rotation
                offset = 0.0;
                calibrated = true;
                return true;
            }
            calibrated = false;
            return false;
        }

        bool isCalibrated() const { return calibrated; }
        // True if the heading was still creeping after the last calibration
        // attempt (robot moved while calibrating). getDriftRate() is deg/s.
        bool   isDrifting()   const { return drifting; }
        double getDriftRate() const { return driftRate; }
        bool isCalibrating() const { return imu.is_calibrating(); }

        // Continuous heading in degrees, CW positive, unbounded. Returns a
        // non-finite value if the sensor is faulted - callers guard with
        // std::isfinite().
        double getRotation() {
            const double raw = imu.get_rotation();
            if (!std::isfinite(raw) || raw == PROS_ERR_F) {
                faulted = true;
                return NAN;
            }
            faulted = false;
            return raw * scalar + offset;
        }

        // Heading normalized to (-180, 180]. Non-finite if faulted.
        double getHeading() { return normalizeAngle(getRotation()); }

        // Re-zero so that getRotation() reads `degrees` right now.
        void setRotation(double degrees) {
            const double raw = imu.get_rotation();
            if (!std::isfinite(raw) || raw == PROS_ERR_F) return;
            offset = degrees - raw * scalar;
        }
        void setHeading(double degrees) { setRotation(degrees); }

        // Slide the zero by `degrees` without reading the sensor. The odometry
        // uses this to re-anchor a sensor that came back from a dropout with a
        // different zero.
        void shiftRotation(double degrees) { offset += degrees; }

        // Drift correction: actual rotation / reported rotation. Measure with
        // Chassis::measureImuScalar(). 1.0 = trust the sensor as-is.
        void   setScalar(double s) { if (s > 0.5 && s < 2.0) scalar = s; }
        double getScalar() const { return scalar; }

        bool isFaulted() const { return faulted; }

        // Raw device access for anything not wrapped here.
        pros::IMU& raw() { return imu; }

        static constexpr int    DATA_RATE_MS          = 5;     // ms, sensor minimum
        static constexpr int    DRIFT_CHECK_MS        = 400;   // ms the heading is watched after calibrating
        static constexpr double MAX_DRIFT_DEG_PER_SEC = 0.5;   // a still, calibrated sensor creeps ~0.02

    private: 
        pros::IMU imu; 
        double offset = 0.0;
        double scalar = 1.0;
        bool calibrated = false;
        bool faulted = false;
        bool drifting = false;
        double driftRate = 0.0;
};
