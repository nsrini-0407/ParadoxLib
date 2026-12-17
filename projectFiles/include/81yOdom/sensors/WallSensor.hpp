#pragma once
#include "pros/distance.hpp"
#include "81yOdom/odometry/Pose.hpp"
#include "81yOdom/utils/math.hpp"
#include <cmath>

// Distance-sensor wall resets.
//
// Odometry only ever adds up small movements, so its error grows for the whole
// routine and it inherits whatever error the robot was placed with. A V5
// Distance Sensor pointed at a field wall measures position directly. One
// reading pins one coordinate - x if the wall runs along x = constant, y if it
// runs along y = constant - no matter where on the field the robot is or
// (within reason) which way it is facing.
//
// Full guide, with the mounting and measuring steps: docs/DistanceSensors.md

// One V5 Distance Sensor and where it sits on the robot.
struct WallSensor {
    pros::Distance* sensor  = nullptr;
    // Position of the sensor's FRONT FACE relative to the tracking centre (the
    // point odometry tracks), in inches.
    double right   = 0.0;   // + = toward the robot's right side
    double forward = 0.0;   // + = toward the robot's front
    // Which way it looks, degrees clockwise from the robot's forward:
    //   0 = out the front, 90 = out the right, 180 = out the back, -90 = out the left.
    double facing  = 0.0;
    const char* name = "wall";   // shown in the log line
};

// A straight field wall, in the same coordinate frame as your poses (the one
// chassis.setPose() defines). wallX(40) is the wall along the line x = 40.
struct Wall {
    enum Axis { X, Y };
    Axis   axis;
    double at;
};
inline Wall wallX(double at) { return {Wall::X, at}; }
inline Wall wallY(double at) { return {Wall::Y, at}; }

// Guards. A reset that fails any of them changes nothing.
struct WallResetOptions {
    int    samples         = 5;     // readings taken; the median is used
    int    sampleGapMs     = 35;    // ms between readings (the sensor refreshes about this often)
    double maxCorrection   = 6.0;   // in - a bigger shift means it saw something else, not the wall
    double maxSkewDeg      = 20.0;  // the beam must be within this of square to the wall
    double maxSpread       = 1.0;   // in - the readings must agree with each other this well
    double minRange        = 1.0;   // in - closer than this the sensor is unreliable
    double maxRange        = 48.0;  // in - the sensor's error grows with distance (about 5%)
    double maxSpeed        = 3.0;   // in/s  - the robot must be nearly still...
    double maxTurnRate     = 15.0;  // deg/s
    int    settleTimeoutMs = 400;   // ...and this is how long to wait for that
};

struct WallResetResult {
    bool        ok         = false;
    double      correction = 0.0;   // inches the pose was moved (0 if not ok)
    double      reading    = NAN;   // median sensor distance, inches
    const char* reason     = "";    // why it was refused, when !ok
};

//  Geometry
//
// Heading unit vector is (sin θ, cos θ) and the robot's right is (cos θ, -sin θ),
// so a point `right`/`forward` from the tracking centre sits at
//   x + right*cos θ + forward*sin θ ,  y - right*sin θ + forward*cos θ
// and the beam leaves it along heading θ + facing.

// How far the beam is from square to the wall, degrees. 0 = hitting it head on.
inline double wallBeamSkew(const Pose& pose, const WallSensor& s, Wall::Axis axis) {
    const double beam = toRad(pose.theta + s.facing);
    const double along = axis == Wall::X ? std::sin(beam) : std::cos(beam);
    return toDeg(std::acos(clamp(std::fabs(along), 0.0, 1.0)));
}

// Where the wall is, given a trusted pose and a reading of `dist` inches.
inline double wallPositionFrom(const Pose& pose, const WallSensor& s, Wall::Axis axis, double dist) {
    const double th = toRad(pose.theta);
    const double beam = toRad(pose.theta + s.facing);
    if (axis == Wall::X) {
        return pose.x + s.right * std::cos(th) + s.forward * std::sin(th) + dist * std::sin(beam);
    }
    return pose.y - s.right * std::sin(th) + s.forward * std::cos(th) + dist * std::cos(beam);
}

// The x (or y) the tracking centre must have for the sensor to read `dist`
// inches off `wall` at the pose's heading.
inline double wallImpliedCoordinate(const Pose& pose, const WallSensor& s, Wall wall, double dist) {
    const double th = toRad(pose.theta);
    const double beam = toRad(pose.theta + s.facing);
    if (wall.axis == Wall::X) {
        return wall.at - dist * std::sin(beam) - (s.right * std::cos(th) + s.forward * std::sin(th));
    }
    return wall.at - dist * std::cos(beam) - (-s.right * std::sin(th) + s.forward * std::cos(th));
}
