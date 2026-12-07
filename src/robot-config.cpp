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

pros::Distance sideFrontDist(12);
pros::Distance sideRearDist(13);
pros::Distance backDist(14);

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
int r = 1;
double currRoll = 0;
double currPitch = 0;
bool correction = false;
std::string color; 
double redHue = 10;
double blueHue = 210;
bool runTip = true;
double liftVelocity = 0;
const double DOWN = 0;


constexpr double SIDE_SENSOR_DIR = -90.0;   // -90 left, +90 right
constexpr double BACK_SENSOR_DIR = 180.0;
constexpr double MAX_CORRECTION  = 6.0;
constexpr double MAX_SKEW_DEG    = 15.0;
constexpr double SIDE_AGREE_IN   = 1.5;
constexpr int    SAMPLES         = 5;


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

    void liftControl() { 
        while (true) {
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
                //normal lift
                if (liftRotation.get_position() > 11750) {
                    liftMotors.brake();
                } else {
                    liftMotors.move_voltage(12000);
                    chassis.setArcadeMaxSpeed(80);
                }
            }else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) && !correction) {
                if (liftRotation.get_position() < 2850) {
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

        
    // Distance Sensor Resets
    static double degToRad(double d) { return d * M_PI / 180.0; }

    static void readWalls(double& sideF, double& sideR, double& back) {
        pros::Distance* s[3] = {&sideFrontDist, &sideRearDist, &backDist};
        double sum[3] = {0, 0, 0};
        int n[3] = {0, 0, 0};
        for (int i = 0; i < SAMPLES; i++) {
            for (int j = 0; j < 3; j++) {
                const int mm = s[j]->get_distance();
                if (mm > 20 && mm < 2000) { sum[j] += mm; n[j]++; }
            }
            pros::delay(35);
        }
        auto avg = [&](int j) { return n[j] > SAMPLES / 2 ? sum[j] / n[j] / 25.4 : NAN; };
        sideF = avg(0); sideR = avg(1); back = avg(2);
    }

    static bool correctFromWall(double& x, double& y, double theta, double sensorDir,
                                double measured, double expected, const char* name) {
        if (expected <= 0 || !std::isfinite(measured)) return false;
        const double beam = theta + sensorDir;
        const long   wall = std::lround(beam / 90.0);
        const double skew = beam - wall * 90.0;
        if (std::fabs(skew) > MAX_SKEW_DEG) return false;
        const double err = measured * std::cos(degToRad(skew)) - expected;
        if (std::fabs(err) > MAX_CORRECTION) return false;
        switch (((wall % 4) + 4) % 4) {
            case 0: y -= err; break;
            case 1: x -= err; break;
            case 2: y += err; break;
            case 3: x += err; break;
        }
        printf("[recal] %s: read %.2f, expected %.2f, shift %.2f\n", name, measured, expected, err);
        return true;
    }

    // pass 0 to skip a sensor
    bool recalibrateOdom(double expectedSide, double expectedBack) {
        double sideF, sideR, back;
        readWalls(sideF, sideR, back);

        double side = NAN;
        if (std::isfinite(sideF) && std::isfinite(sideR))
            side = std::fabs(sideF - sideR) <= SIDE_AGREE_IN ? (sideF + sideR) / 2.0 : std::max(sideF, sideR);
        else if (std::isfinite(sideF)) side = sideF;
        else if (std::isfinite(sideR)) side = sideR;

        const Pose p = chassis.getPose();
        double x = p.x, y = p.y;
        const bool s = correctFromWall(x, y, p.theta, SIDE_SENSOR_DIR, side, expectedSide, "side");
        const bool b = correctFromWall(x, y, p.theta, BACK_SENSOR_DIR, back, expectedBack, "back");

        if (s || b) chassis.setPose(x, y, p.theta);
        printf("[recal] (%.2f, %.2f) -> (%.2f, %.2f)\n", p.x, p.y, x, y);
        return s || b;
    }

    void printWallReadings() {
        double f, r, b;
        readWalls(f, r, b);
        printf("[recal] sideF %.2f  sideR %.2f  back %.2f\n", f, r, b);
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