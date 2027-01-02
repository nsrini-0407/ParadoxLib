#include "main.h"
#include "pros/adi.h"
#include "pros/rtos.hpp"
#include "pros/imu.hpp"

#include <cmath>
#include <algorithm>
#include <string>


//Motors and sensors
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup leftMotors({1,2});
pros::MotorGroup rightMotors({-8,-9});
pros::MotorGroup chassisMotors({-8, -9, 1, 2});
pros::MotorGroup liftMotors({12,-13});
pros::MotorGroup roller({3, -20});
pros::Motor rightRoller(3);
pros::Motor leftRoller(-20);

pros::Motor claw(17);
//2223
//2707

pros::Motor leftFrontMotor(1);
pros::Motor leftBackMotor(2);
pros::Motor rightFrontMotor(-8);
pros::Motor rightBackMotor(-9);

pros::Distance sideFrontDist(21);
pros::Distance sideRearDist(6);
pros::Distance frontDist(4);

//                         sensor          right  forward  facing  name
WallSensor sideFrontWall{ &sideFrontDist,   -5.75,    4,   -90.0, "side-front" };   // -90 = looks out the left side
WallSensor sideRearWall { &sideRearDist,    -5.75,    -3.75,   -90.0, "side-rear"  };   // +90 if yours look right
WallSensor frontWall     { &frontDist,        -4.25,    4.75,   0, "front"       };

TrackingWheel leftWheel (&leftRotation,  2, -0.002,  1.0, true);
//TrackingWheel rightWheel(&rightRotation, 2, +1.625,  1.0, true);
TrackingWheel backWheel (&backRotation,  2, +1.230, 1.0, true);

pros::Rotation leftRotation(15);
pros::Rotation backRotation(19);
pros::Rotation liftRotation(16);
pros::Optical rightOptical(7);
pros::Optical leftOptical (10);
pros::Distance clampDistance(11);

IMU imu(14);



int autonselector = 1;
int r = 1; //1= close, -1 = far
std::string color = "Red"; //"Red" = red team, "Blue" = blue team


bool flipperToggle = false;
bool CT1 = false;
bool CT2 = false;
double currRoll = 0;
double currPitch = 0;
bool correction = false;
double redHue = 10;
double blueHue = 210;
bool runTip = true;
double liftVelocity = 0;
const double DOWN = 0;


//Odom configuration settings
ControllerSettings lateralSettings {
    .kP = 9.5,  .kI = 40,  .kD = 1.225,
    .windupRange       = 2,
    .smallError        = 1,   .smallErrorTimeout = 50,
    .largeError        = 3,   .largeErrorTimeout = 175,
    .slew              = 0,   // percent per second. 0 disables the ramp
    .brakeSlew         = 0,
    .dFilter           = 0.6,
};
ControllerSettings angularSettings {
    .kP = 3.75,  .kI = 0,  .kD = 0.265,
    .windupRange       = 0,
    .smallError        = 1.0, .smallErrorTimeout = 75,
    .largeError        = 3.0, .largeErrorTimeout = 175,
    .slew              = 450,
    .brakeSlew         = 0, 
    .dFilter           = 0,
};

Chassis chassis(
    DrivetrainConfig{ .leftMotors = &rightMotors, .rightMotors = &leftMotors,
                      .trackWidth = 11.5, .wheelDiameter = 3.25, .gearRatio = 1.0 },
    lateralSettings,
    angularSettings,
    OdomSensors{ .vertical1 = &leftWheel, .vertical2 = nullptr,
                 .horizontal1 = &backWheel, .imu = &imu }
);

