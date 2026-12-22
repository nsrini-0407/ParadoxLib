#include "81yOdom/chassis/Chassis.hpp"
#include "81yOdom/utils/math.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

// Interactive measurement routines. Each prints exactly what to paste into
// your config. Run them from opcontrol on a controller button, with the PROS
// terminal open (`pros terminal`).

namespace {

void banner(const char* title) {
    printf("\n══════════════════════════════════════════════════\n  %s\n"
           "══════════════════════════════════════════════════\n", title);
}

void waitForA(pros::Controller& c, const char* instruction) {
    printf("%s\n  -> press A on the controller when ready\n", instruction);
    c.set_text(0, 0, "Press A        ");
    while (!c.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
    c.rumble(".");
}

double readOr(TrackingWheel* w, double fallback = NAN) {
    return w ? w->getDistance() : fallback;
}

const char* nm(int i) {
    static const char* names[] = {"vertical1  ", "vertical2  ", "horizontal1", "horizontal2"};
    return names[i];
}

} // namespace

//  1. Wheel directions 

void Chassis::checkWheelDirections(pros::Controller& c) {
    banner("CHECK WHEEL DIRECTIONS");
    const OdomSensors& s = odom.sensors();
    TrackingWheel* w[] = {s.vertical1, s.vertical2, s.horizontal1, s.horizontal2};

    waitForA(c, "Step 1/2: press A, then push the robot STRAIGHT FORWARD about 12 in, then press A again.");
    double before[4]; for (int i = 0; i < 4; i++) before[i] = readOr(w[i]);
    waitForA(c, "Pushed forward? Press A.");
    bool allOk = true;
    for (int i = 0; i < 2; i++) {
        if (!w[i]) continue;
        const double d = readOr(w[i]) - before[i];
        const bool ok = d > 1.0;
        allOk &= ok;
        printf("  %s  read %+7.2f in   %s\n", nm(i), d,
               ok ? "OK (forward reads +)" : d < -1.0 ? "<< FLIP `reversed` on this wheel" : "<< barely moved - is it touching the floor?");
    }

    waitForA(c, "Step 2/2: press A, then push the robot to ITS RIGHT about 12 in, then press A again.");
    for (int i = 0; i < 4; i++) before[i] = readOr(w[i]);
    waitForA(c, "Pushed right? Press A.");
    for (int i = 2; i < 4; i++) {
        if (!w[i]) continue;
        const double d = readOr(w[i]) - before[i];
        const bool ok = d > 1.0;
        allOk &= ok;
        printf("  %s  read %+7.2f in   %s\n", nm(i), d,
               ok ? "OK (right reads +)" : d < -1.0 ? "<< FLIP `reversed` on this wheel" : "<< barely moved - is it touching the floor?");
    }
    printf(allOk ? "\n  All wheel directions correct.\n"
                 : "\n  Fix the flagged `reversed` flags before running the other measurements.\n");
    c.set_text(0, 0, allOk ? "Dirs OK        " : "FIX reversed   ");
}

//  2. Wheel diameter ───────────────────────────────────────────────────────

void Chassis::measureWheelDiameter(pros::Controller& c, double actualInches) {
    banner("MEASURE WHEEL DIAMETER");
    const OdomSensors& s = odom.sensors();
    TrackingWheel* w[] = {s.vertical1, s.vertical2};

    char msg[160];
    snprintf(msg, sizeof(msg),
             "Mark the robot's start on a tape measure. Press A, push it STRAIGHT FORWARD exactly %.1f in, press A.",
             actualInches);
    waitForA(c, msg);
    double before[2]; for (int i = 0; i < 2; i++) before[i] = readOr(w[i]);
    waitForA(c, "Pushed? Press A.");

    for (int i = 0; i < 2; i++) {
        if (!w[i]) continue;
        const double measured = readOr(w[i]) - before[i];
        if (std::fabs(measured) < 1.0) { printf("  %s  barely moved - skipped\n", nm(i)); continue; }
        if (measured < 0) printf("  %s  read NEGATIVE - run checkWheelDirections first\n", nm(i));
        const double cfg = w[i]->getWheelDiameter();
        const double corrected = cfg * actualInches / std::fabs(measured);
        printf("  %s  read %7.2f in for %.1f actual  ->  diameter %.4f (was %.4f)  %+.2f%%\n",
               nm(i), measured, actualInches, corrected, cfg, (corrected / cfg - 1.0) * 100.0);
    }
    printf("  Paste the corrected diameters into your TrackingWheel constructors.\n");
}

//  3. Tracking wheel offsets 
//
// Spin in place. A wheel at offset o from the center of rotation rolls o*θ:
//   vertical   dV = -xo*θ   =>  xo = -dV/θ
//   horizontal dH =  yo*θ   =>  yo =  dH/θ
// Requires directions to be correct (checkWheelDirections) - a reversed wheel
// gives a sign-flipped offset and the odometry then doubles the error instead
// of cancelling it.

void Chassis::measureTrackingOffsets(pros::Controller& c, double degrees) {
    banner("MEASURE TRACKING WHEEL OFFSETS");
    const OdomSensors& s = odom.sensors();
    if (!s.imu || !s.imu->isCalibrated()) {
        printf("  Needs a calibrated IMU. Call chassis.calibrate() first.\n");
        return;
    }
    TrackingWheel* w[] = {s.vertical1, s.vertical2, s.horizontal1, s.horizontal2};

    char msg[120];
    snprintf(msg, sizeof(msg), "Clear ~2 ft around the robot. It will spin in place %.0f deg. Press A to start.", degrees);
    waitForA(c, msg);

    double before[4]; for (int i = 0; i < 4; i++) before[i] = readOr(w[i]);
    const double r0 = s.imu->getRotation();

    // Slow controlled spin: P on remaining angle, capped, with a floor.
    const uint32_t start = pros::millis();
    while (pros::millis() - start < 15000) {
        const double turned = s.imu->getRotation() - r0;
        const double remaining = degrees - turned;
        if (remaining <= 0.0) break;
        double v = clamp(remaining * 0.6, 12.0, 40.0);
        tank(v, -v);
        pros::delay(10);
    }
    brake();
    pros::delay(600);   // let it fully settle before sampling

    const double thetaDeg = s.imu->getRotation() - r0;
    const double theta = toRad(thetaDeg);
    if (std::fabs(thetaDeg) < 90.0) {
        printf("  Only turned %.1f deg - drivetrain not moving? Aborting.\n", thetaDeg);
        return;
    }
    printf("  IMU says it turned %.1f deg\n\n", thetaDeg);

    for (int i = 0; i < 4; i++) {
        if (!w[i]) continue;
        const double travel = readOr(w[i]) - before[i];
        const bool vertical = i < 2;
        const double offset = vertical ? -travel / theta : travel / theta;
        const double cfg = w[i]->getOffset();
        const bool signMismatch = (cfg != 0.0) && (sign(offset) != sign(cfg));
        printf("  %s  rolled %+7.2f in  ->  offset %+.3f in   (configured %+.3f)%s\n",
               nm(i), travel, offset, cfg,
               signMismatch ? "   << SIGN DIFFERS from your config" : "");
    }

    if (s.vertical1 && s.vertical2) {
        const double dV1 = readOr(s.vertical1) - before[0];
        const double dV2 = readOr(s.vertical2) - before[1];
        const double span = s.vertical2->getOffset() - s.vertical1->getOffset();
        if (std::fabs(span) > 1e-6) {
            const double wheelTheta = toDeg((dV1 - dV2) / span);
            printf("\n  Cross-check: wheels imply %.1f deg vs IMU %.1f deg (%.1f%%)."
                   " Large gaps mean the diameters or offsets are off.\n",
                   wheelTheta, thetaDeg, (wheelTheta / thetaDeg - 1.0) * 100.0);
        }
    }
    printf("\n  Paste the measured offsets into your TrackingWheel constructors.\n");
    c.set_text(0, 0, "Offsets done   ");
}

//  4. IMU scalar (supports BOTH hand-turned and joystick-driven tests + return-to-zero check)

void Chassis::measureImuScalar(pros::Controller& c, int turns) {
    banner("MEASURE IMU SCALAR (HAND OR DRIVEN)");
    const OdomSensors& s = odom.sensors();
    if (!s.imu) { printf("  No IMU configured.\n"); return; }

    const double actual = 360.0 * turns;
    char msg[240];
    snprintf(msg, sizeof(msg),
             "Keep robot FLAT on tiles. Put a flat side flush against a straight edge.\n"
             "Press A to zero, then rotate %d FULL turns (%.0f deg) BY HAND or WITH JOYSTICKS,\n"
             "put the SAME side flush against the edge, and press A again.",
             turns, actual);
    tank(0, 0);
    waitForA(c, msg);
    pros::delay(250);   // let any button-press shake settle before taking baseline

    const double raw0 = s.imu->raw().get_rotation();
    if (!std::isfinite(raw0) || raw0 == PROS_ERR_F) {
        printf("  IMU unreadable right now - check port/cable.\n");
        return;
    }

    auto spinLoop = [&](bool allowSkipWithB, double& peakRate, double& maxTilt, uint32_t& faults) -> bool {
        peakRate = 0.0;
        maxTilt  = 0.0;
        faults   = 0;
        double prevRaw   = s.imu->raw().get_rotation();
        uint32_t prevMs  = pros::millis();
        uint32_t lastLcd = 0;

        while (true) {
            if (c.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                tank(0, 0);
                c.rumble(".");
                return true;
            }
            if (allowSkipWithB && c.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
                tank(0, 0);
                return false;
            }

            // Allow driving with sticks OR spinning freely by hand (0 mV = pure coast).
            const double thr = c.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)  * (100.0 / 127.0);
            const double trn = c.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X) * (100.0 / 127.0);
            if (std::fabs(thr) > 6.0 || std::fabs(trn) > 6.0) arcade(thr, trn);
            else                                               tank(0, 0);

            const uint32_t now = pros::millis();
            const double raw = s.imu->raw().get_rotation();
            if (!std::isfinite(raw) || raw == PROS_ERR_F) {
                faults++;
            } else {
                const double dt = (now - prevMs) / 1000.0;
                if (dt >= 0.05) {
                    if (std::isfinite(prevRaw) && prevRaw != PROS_ERR_F) {
                        peakRate = std::max(peakRate, std::fabs(raw - prevRaw) / dt);
                    }
                    prevRaw = raw;
                    prevMs  = now;
                }
                const double pitch = s.imu->raw().get_pitch();
                const double roll  = s.imu->raw().get_roll();
                if (std::isfinite(pitch)) maxTilt = std::max(maxTilt, std::fabs(pitch));
                if (std::isfinite(roll))  maxTilt = std::max(maxTilt, std::fabs(roll));

                if (now - lastLcd >= 250) {
                    lastLcd = now;
                    char lcd[20];
                    snprintf(lcd, sizeof(lcd), "Raw:%+7.1f Aok", raw - raw0);
                    c.set_text(0, 0, lcd);
                }
            }
            pros::delay(10);
        }
    };

    printf("  Spinning... (joysticks active; leave sticks centered to turn by hand). Press A when aligned & still.\n");
    double peakRate1 = 0.0, maxTilt1 = 0.0;
    uint32_t faults1 = 0;
    spinLoop(false, peakRate1, maxTilt1, faults1);

    pros::delay(400);   // let robot & IMU filter settle completely
    const double raw1 = s.imu->raw().get_rotation();
    const double rawDelta1 = raw1 - raw0;
    const double absRaw1 = std::fabs(rawDelta1);

    if (!std::isfinite(absRaw1) || absRaw1 < 90.0) {
        printf("  Only %.1f raw deg reported - aborting.\n", rawDelta1);
        return;
    }

    const double scalar = actual / absRaw1;
    printf("\n  [Leg 1] RAW IMU delta : %+.2f deg  (expected %+.0f deg, diff %+.2f deg = %+.3f deg/turn)\n",
           rawDelta1, sign(rawDelta1) * actual, absRaw1 - actual, (absRaw1 - actual) / turns);
    printf("          Peak rate     : %.0f deg/s   |   Max tilt : %.1f deg   |   Dropouts : %lu\n",
           peakRate1, maxTilt1, (unsigned long)faults1);
    if (maxTilt1 > 8.0) {
        printf("          WARNING: robot tilted %.1f deg! Lifting/tilting makes the IMU under-read by cos(tilt).\n"
               "                   Re-run sliding the robot FLAT on the floor tiles.\n", maxTilt1);
    }
    if (faults1 > 0) {
        printf("          WARNING: IMU had %lu unreadable samples! Check cable / port 14.\n", (unsigned long)faults1);
    }
    if (scalar < 0.97 || scalar > 1.03) {
        printf("          WARNING: implied scalar %.5f is %.1f%% off 1.0 (healthy V5 IMUs are within ~1.5%%).\n"
               "                   Suspect vibration, loose/tilted mount, spinning too fast, or a bad sensor - NOT scalar.\n",
               scalar, (scalar - 1.0) * 100.0);
    }
    printf("          Candidate scalar:  imu.setScalar(%.5f);   (before chassis.calibrate())\n", scalar);

    printf("\n  [Optional Return-to-Zero Check]\n"
           "  Spin %d FULL turns the OPPOSITE direction back to the SAME straight edge and press A\n"
           "  (or press B on the controller to finish now).\n", turns);
    double peakRate2 = 0.0, maxTilt2 = 0.0;
    uint32_t faults2 = 0;
    if (spinLoop(true, peakRate2, maxTilt2, faults2)) {
        pros::delay(400);
        const double raw2 = s.imu->raw().get_rotation();
        const double rawDelta2 = raw2 - raw1;
        const double residual  = raw2 - raw0;
        const double avgRaw    = (absRaw1 + std::fabs(rawDelta2)) / 2.0;
        const double avgScalar = actual / avgRaw;

        printf("\n  [Leg 2] Reverse RAW delta    : %+.2f deg  (peak %.0f deg/s, max tilt %.1f deg, dropouts %lu)\n",
               rawDelta2, peakRate2, maxTilt2, (unsigned long)faults2);
        printf("          Return-to-zero error : %+.2f deg  (raw start %.2f -> end %.2f)\n",
               residual, raw0, raw2);

        if (std::fabs(residual) <= 3.5 && faults1 == 0 && faults2 == 0) {
            printf("          DIAGNOSIS: Returned to ~0 deg! Sensor is repeatable; offset from %.0f is scalar.\n"
                   "          -> Paste into initialize():  imu.setScalar(%.5f);\n",
                   actual, avgScalar);
        } else {
            printf("          DIAGNOSIS: Did NOT return to 0 deg (%+.2f deg residual)!\n"
                   "                     A single scalar CANNOT fix asymmetric/non-repeatable degree loss.\n"
                   "                     Check IMU vibration isolation (rubber standoffs/foam), mount tightness, or swap IMU.\n",
                   residual);
        }
    }
    c.set_text(0, 0, "IMU test done  ");
}

//  5. Drive balance 

void Chassis::tuneDriveBalance(int ms, double percent) {
    banner("DRIVE BALANCE (open loop, equal voltage both sides)");
    const OdomSensors& s = odom.sensors();
    const double l0 = readOr(s.vertical1), r0 = readOr(s.vertical2);
    const double h0 = s.imu ? s.imu->getRotation() : NAN;

    tank(percent, percent);
    pros::delay(ms);
    brake();
    pros::delay(400);

    const double dL = readOr(s.vertical1) - l0;
    const double dR = readOr(s.vertical2) - r0;
    const double dH = s.imu ? s.imu->getRotation() - h0 : NAN;

    if (std::isfinite(dL) && std::isfinite(dR)) {
        const double avg = (std::fabs(dL) + std::fabs(dR)) / 2.0;
        const double pct = avg > 0.01 ? (dL - dR) / avg * 100.0 : 0.0;
        printf("  L=%.2f in  R=%.2f in  diff=%+.2f in (%+.1f%%)", dL, dR, dL - dR, pct);
    } else {
        printf("  vertical travel: L=%.2f R=%.2f (need two vertical wheels for a per-side comparison)", dL, dR);
    }
    if (std::isfinite(dH)) printf("   heading drift=%+.2f deg", dH);
    printf("\n  Over ~1%% side difference or ~1 deg drift => mechanical asymmetry (dead/weak motor, polarity, friction). "
           "No controller tuning fixes that.\n");
}
