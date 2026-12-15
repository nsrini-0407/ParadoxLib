#include "main.h"
#include "pros/adi.h"
#include "pros/rtos.hpp"
#include "pros/imu.hpp"

#include <cmath>
#include <algorithm>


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

// ── Wall sensors (distance-sensor resets) ── guide: docs/DistanceSensors.md
//
// TODO(81Y): these are PLACEHOLDERS. The ports used to be 12, 13 and 14, which
// are the lift motors and the right tracking wheel, so the sensors could never
// have read anything. 4, 5 and 6 are simply unused ports: set each one to the
// port its sensor is really plugged into, and replace the zeros below with the
// measured position of the sensor's front face (inches from the tracking
// centre; + = robot's right / robot's front). Until then every reset is
// refused with "sensor not reading" and the pose is left alone.
pros::Distance sideFrontDist(4);
pros::Distance sideRearDist(5);
pros::Distance backDist(6);

//                         sensor          right  forward  facing  name
WallSensor sideFrontWall{ &sideFrontDist,   0.0,    0.0,   -90.0, "side-front" };   // -90 = looks out the left side
WallSensor sideRearWall { &sideRearDist,    0.0,    0.0,   -90.0, "side-rear"  };   // +90 if yours look right
WallSensor backWall     { &backDist,        0.0,    0.0,   180.0, "back"       };

TrackingWheel leftWheel (&leftRotation,  2, -1.625,  1.0, true);
TrackingWheel rightWheel(&rightRotation, 2, +1.625,  1.0, true);
TrackingWheel backWheel (&backRotation,  2, +2.0, 1.0, true);

pros::Rotation leftRotation(15);
pros::Rotation rightRotation(14);
pros::Rotation backRotation(19);
pros::Rotation liftRotation(16);
pros::Optical rightOptical(7);
pros::Optical leftOptical (10);
pros::Distance clampDistance(11);

IMU imu(21);


bool flipperToggle = false;
bool CT1 = false;
bool CT2 = false;
int autonselector = 1;
int r = -1;
double currRoll = 0;
double currPitch = 0;
bool correction = false;
std::string color; 
double redHue = 10;
double blueHue = 210;
bool runTip = true;
double liftVelocity = 0;
const double DOWN = 0;


//Odom configuration settings
ControllerSettings lateralSettings {
    .kP = 29,  .kI = 0,  .kD = 7.9,
    .windupRange       = 3.0,
    .smallError        = 1.5,   .smallErrorTimeout = 125,
    .largeError        = 3,   .largeErrorTimeout = 450,
    .slew              = 300,   // percent per second. 0 disables the ramp
    .dFilter           = 0.6,
};
ControllerSettings angularSettings {
    .kP = 6.25,  .kI = 0,  .kD = 2.5,
    .windupRange       = 10.0,
    .smallError        = 1.5,   .smallErrorTimeout = 125,
    .largeError        = 3,   .largeErrorTimeout = 450,
    .slew              = 300,
    .dFilter           = 0.25,
};

Chassis chassis(
    // Chassis front/back is flipped, so the motor group named "left" is physically
    // on the robot's RIGHT (and vice versa). The library assumes left = robot's left
    // (CW-positive turns), so hand it the groups swapped.
    DrivetrainConfig{ .leftMotors = &rightMotors, .rightMotors = &leftMotors,
                      .trackWidth = 11.5, .wheelDiameter = 3.25, .gearRatio = 1.0 },
    lateralSettings,
    angularSettings,
    OdomSensors{ .vertical1 = &leftWheel, .vertical2 = &rightWheel,
                 .horizontal1 = &backWheel, .imu = &imu }
);

//Helper functions for autonomous routines

//This is a simplified PD loop for controlling the double reverse 4 bar to different level stages up and down 
// for stacking, flipping toggles, etc. - PD helps with keeping movements balanced and precise
void moveLift(double targetLevel) { //accepts the number of levels to move up/down as a parameter - sets the target position for the lift to move to
        const double kp = 9; //tuned kP constant
		double error; 
		double velocity;     
        const double exitNet = 750; //degrees of error that we will accept as "close enough" to the target positionerror = targetLevel - liftRotation.get_position();
        error = std::abs(targetLevel - liftRotation.get_position());
		while (true) {
            //if the difference between the target position and the current position is less than the exitNet, we are close enough to the target position and can stop moving the lift
			if (error < exitNet) { 
				liftMotors.brake();
            //if this isn't the case, we move to the target using the PD loop to adjust velocity in real time based on the error 
			} else if (error > exitNet) {
				while (error > exitNet) {
					error = std::abs(targetLevel - liftRotation.get_position());
					velocity = kp*error;
					liftMotors.move_voltage(velocity);	
                    pros::delay(10); //delay to save resources
				}
                pros::delay(10);
				
			}
			pros::delay(10); //delay to save resources
		}
    }

    // True only while the driver is in control. The driver tasks below are
    // started once and live for the whole program, so they must stand down
    // during autonomous: they brake the lift and the roller every cycle, which
    // cancelled whatever the routine had just commanded.
    static bool driverInControl() {
        return !pros::competition::is_autonomous() && !pros::competition::is_disabled();
    }

    void liftControl() { 
        while (true) {
            if (!driverInControl()) { pros::delay(20); continue; }
            currRoll = imu.raw().get_roll();
            currPitch = imu.raw().get_pitch();
            liftVelocity = liftMotors.get_actual_velocity_all().at(0);  
            if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
                runTip = false;
                correction = false;
            }
            if ((currRoll > 10 || currRoll < -10 || currPitch > 10 || currPitch < -10) && runTip) {
                correction = true;
                liftMotors.move_voltage(-12000);
                pros::delay(600);
                liftMotors.brake();
                correction = false;
            } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) && !correction) {
                liftMotors.move_voltage(12000);
                chassis.setArcadeMaxSpeed(80);
            }else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) && !correction) {
                if (std::abs(liftRotation.get_position() - 31500) < 1000) {
                    liftMotors.brake();
                } else {
                    liftMotors.move_voltage(-9000);
                    chassis.setArcadeMaxSpeed(127);
                }
                // if (liftVelocity < 20) {
                //     roller.move_voltage(-12000);
                // }
            } else {
                liftMotors.brake();
            }
            pros::delay(10);
        }
    }

    void autoRoller(std::string team) {
        while (true) {
                if (!driverInControl()) { pros::delay(20); continue; }
                if (team == "Red") {
                    while (master.get_digital(DIGITAL_B) && !((std::abs(rightOptical.get_hue() - redHue) <= 20) || (std::abs(leftOptical.get_hue() - redHue) <= 20))) {
                        roller.move_voltage(5750);
                        pros::delay(5);
                    }       
                    roller.brake();   
                } else if (team == "Blue") {
                    while (master.get_digital(DIGITAL_B) && !((std::abs(rightOptical.get_hue() - blueHue) <= 20) || (std::abs(leftOptical.get_hue() - blueHue) <= 20))) {
                        roller.move_voltage(5750);
                        pros::delay(5);
                    }
                    roller.brake();
                }
                if (master.get_digital(DIGITAL_DOWN)) {
                    roller.move_voltage(8000);
                } else {
                    roller.brake();
                }
                pros::delay(5);
            }
        }
    
    // static bool inColorRange(std::string Side) {
    //     if ((std::abs(rightOptical.get_hue() - red) < 15) || (std::abs(rightOptical.get_hue() - yellow) < 15)  || (std::abs(rightOptical.get_hue() - blue) < 15)) {
    //         return true;
    //     } else if ((std::abs(leftOptical.get_hue() - red) < 15) || (std::abs(leftOptical.get_hue() - yellow) < 15)  || (std::abs(leftOptical.get_hue() - blue) < 15)) {
    //         return true;
    //     } else { 
    //         return false;
    //     }
    // }

        
    // Distance sensor resets live in the library now: chassis.resetFromWall(),
    // chassis.learnWall(). See docs/DistanceSensors.md.

    // Setup helper: prints what each wall sensor reads right now (inches).
    void printWallReadings() {
        printf("[walls] side-front %.2f   side-rear %.2f   back %.2f   (nan = not reading)\n",
               chassis.readWallSensor(sideFrontWall), chassis.readWallSensor(sideRearWall),
               chassis.readWallSensor(backWall));
    }

    void beginSkills() {
        rightRoller.move(127);
        liftMotors.move_voltage(9000);
        pros::delay(350);
        roller.brake();
        pros::delay(50);
        liftMotors.brake();
        chassis.driveToPoint(0, -11.5, 650, {.reverse = true, .driveTune = {.smallError = 0.5,  .smallErrorTimeout = 250,  .largeError = 1, .largeErrorTimeout = 525}, .background = true});
        chassis.waitForMotion();
        chassis.turnToAngle(-90, 800, {.turnTune = {.kP = 6.675}});
        chassis.driveToPoint(-11.5, -13.5, 775, {.speedCap = 80});
        liftMotors.move_voltage(-9000);
        pros::delay(450);
        liftMotors.brake();
        claw.move_voltage(-12000);
        pros::delay(50);
        chassis.driveToPoint(-1.5, -12.5, 600, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
        liftMotors.move_voltage(-12000);
        pros::delay(80);
        liftMotors.brake();
        chassis.waitForMotion();
        claw.move_voltage(12000);
        chassis.turnToAngle(-35, 575, {.turnTune = {.kP = 6.675}});
        chassis.driveToPoint(-11.05, -3, 850);
            // ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
        chassis.swingToAngle(1, Pivot::RIGHT, 775);
        chassis.turnToAngle(-45, 500, {.turnTune = {.kP = 10}});
        chassis.driveToPoint(-2.5, -11, 750, {.reverse = true, .background = true});
        liftMotors.move_voltage(10000);
        pros::delay(750);
        liftMotors.brake();
        chassis.waitForMotion();
        chassis.turnToAngle(-90, 575, {.turnTune = {.kP = 8.35}});
        chassis.driveToPoint(-11.5, -13, 775, {.speedCap = 80});
        liftMotors.move_voltage(-6000);
        pros::delay(400);
        claw.move_voltage(-12000);
        pros::delay(200);
        claw.brake();
        liftMotors.brake();
    }