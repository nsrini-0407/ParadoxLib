#include "81yOdom/chassis/Chassis.hpp"
#include "81yOdom/utils/math.hpp"
#include "pros/error.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

// Distance-sensor wall resets. Guide: docs/DistanceSensors.md

namespace {

// One reading in inches, NAN if the sensor is unplugged, sees nothing (the
// device reports 9999 mm), or the value is outside the usable range.
double readInches(const WallSensor& s, double minRange, double maxRange) {
    if (!s.sensor) return NAN;
    const std::int32_t mm = s.sensor->get_distance();
    if (mm == PROS_ERR || mm <= 0 || mm >= 9999) return NAN;
    const double in = mm / 25.4;
    return (in < minRange || in > maxRange) ? NAN : in;
}

double median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

double spread(const std::vector<double>& v) {
    const auto mm = std::minmax_element(v.begin(), v.end());
    return *mm.second - *mm.first;
}

const char* axisName(Wall::Axis a) { return a == Wall::X ? "x" : "y"; }

} // namespace

double Chassis::readWallSensor(const WallSensor& sensor, int samples, int sampleGapMs) {
    std::vector<double> ok;
    for (int i = 0; i < samples; i++) {
        const double in = readInches(sensor, 0.0, 1e9);
        if (std::isfinite(in)) ok.push_back(in);
        if (i + 1 < samples) pros::delay(sampleGapMs);
    }
    return (int)ok.size() * 2 > samples ? median(ok) : NAN;
}

WallResetResult Chassis::resetFromWall(const WallSensor& sensor, Wall wall, WallResetOptions o) {
    WallResetResult res;
    auto refuse = [&](const char* why) {
        res.ok = false;
        res.correction = 0.0;
        res.reason = why;
        printf("[81y] wall reset %s (%s): REFUSED - %s\n", sensor.name, axisName(wall.axis), why);
        return res;
    };

    if (!sensor.sensor) return refuse("no sensor configured");
    if (odom.headingLostForMs() > 0) return refuse("heading is not trusted right now");

    // The sensor reports with a lag of a few tens of ms. At speed that lag is
    // inches of position, so wait for the robot to be nearly still.
    const uint32_t t0 = pros::millis();
    while (std::fabs(odom.getLinearVelocity()) > o.maxSpeed
        || std::fabs(odom.getAngularVelocity()) > o.maxTurnRate) {
        if (pros::millis() - t0 > (uint32_t)o.settleTimeoutMs) return refuse("robot still moving");
        pros::delay(10);
    }

    // Each reading is turned into a correction using the pose at that same
    // moment, so a slow creep during sampling does not smear the result.
    std::vector<double> corrections, readings;
    for (int i = 0; i < o.samples; i++) {
        const double in = readInches(sensor, o.minRange, o.maxRange);
        const Pose pose = odom.getPose();
        if (std::isfinite(in)) {
            if (wallBeamSkew(pose, sensor, wall.axis) > o.maxSkewDeg) {
                return refuse("beam is not square enough to that wall");
            }
            const double implied = wallImpliedCoordinate(pose, sensor, wall, in);
            corrections.push_back(implied - (wall.axis == Wall::X ? pose.x : pose.y));
            readings.push_back(in);
        }
        if (i + 1 < o.samples) pros::delay(o.sampleGapMs);
    }
    if ((int)corrections.size() * 2 <= o.samples) return refuse("sensor not reading (unplugged, out of range, or nothing in view)");
    if (spread(corrections) > o.maxSpread) return refuse("readings disagree with each other");

    const double shift = median(corrections);
    res.reading = median(readings);
    if (std::fabs(shift) > o.maxCorrection) {
        printf("[81y] wall reset %s (%s): read %.2f in, wanted to move %+.2f in\n",
               sensor.name, axisName(wall.axis), res.reading, shift);
        return refuse("correction larger than maxCorrection - it is seeing something other than that wall");
    }

    if (wall.axis == Wall::X) odom.shift(shift, 0.0);
    else                      odom.shift(0.0, shift);

    res.ok = true;
    res.correction = shift;
    res.reason = "";
    const Pose after = odom.getPose();
    printf("[81y] wall reset %s: read %.2f in, moved %s by %+.2f in -> pose(%.2f, %.2f, %.1f)\n",
           sensor.name, res.reading, axisName(wall.axis), shift, after.x, after.y, after.theta);
    return res;
}

double Chassis::learnWall(const WallSensor& sensor, Wall::Axis axis, WallResetOptions o) {
    if (!sensor.sensor) {
        printf("[81y] learnWall %s: no sensor configured\n", sensor.name);
        return NAN;
    }
    std::vector<double> walls, readings;
    double skew = 0.0;
    for (int i = 0; i < o.samples; i++) {
        const double in = readInches(sensor, o.minRange, o.maxRange);
        const Pose pose = odom.getPose();
        if (std::isfinite(in)) {
            walls.push_back(wallPositionFrom(pose, sensor, axis, in));
            readings.push_back(in);
            skew = wallBeamSkew(pose, sensor, axis);
        }
        if (i + 1 < o.samples) pros::delay(o.sampleGapMs);
    }
    if ((int)walls.size() * 2 <= o.samples) {
        printf("[81y] learnWall %s: sensor not reading (unplugged, out of range, or nothing in view)\n", sensor.name);
        return NAN;
    }
    const double at = median(walls);
    const Pose pose = odom.getPose();
    printf("[81y] learnWall %s: read %.2f in at pose(%.2f, %.2f, %.1f)  ->  wall%c(%.2f)%s\n",
           sensor.name, median(readings), pose.x, pose.y, pose.theta,
           axis == Wall::X ? 'X' : 'Y', at,
           skew > o.maxSkewDeg ? "   << beam is far from square to this wall - wrong axis?" : "");
    return at;
}
