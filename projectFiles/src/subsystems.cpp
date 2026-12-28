#include "main.h"
#include "pros/adi.h"
#include "pros/rtos.hpp"
#include "pros/imu.hpp"
#include "robot-config.h"

#include <cmath>
#include <algorithm>

//Helper functions for autonomous  + driver routines

//This is a simplified P loop for controlling the lift up and down to specfici rotational sensor readings
void moveLift(double targetLevel) { //accepts the rotational sensor value as a parameter - sets the target position for the lift to move to
        const double kp = 5; //tuned kP constant
		double error; 
		double velocity;     
        const double exitNet = 750; //degrees of error that we will accept as "close enough" to the target
        error = targetLevel - liftRotation.get_position();
		//if the difference between the target position and the current position is less than the exitNet, we are close enough to the target position and can stop moving the lift
			if (std::abs(error) < exitNet) {
				liftMotors.brake();
            //if this isn't the case, we move to the target using the P loop to adjust velocity in real time based on the error 
			} else if (std::abs(error) > exitNet) {
				while (std::abs(error) > exitNet) {
					error = targetLevel - liftRotation.get_position();
					velocity = kp*error;
					liftMotors.move_voltage(velocity);	
                    pros::delay(10); //delay to save resources
				}
                pros::delay(10);
				
			}
			pros::delay(10); //delay to save resources
            liftMotors.brake();
    }

    static bool driverInControl() {
        return !pros::competition::is_autonomous() && !pros::competition::is_disabled();
    }


    //liftControl + anti-tip --- Uses intertial sensor to check pitch/roll for tipping in any direction, if 
    //not detected the lift is able to move normally using L1 + L2 with softstop max/min heights via rotational sensor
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
            if ((currPitch > 10 || currPitch < -10) && runTip) {
                correction = true;
                liftMotors.move_voltage(-12000);
                pros::delay(600);
                liftMotors.brake();
                correction = false;
            } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1) && !correction) {
                liftMotors.move_voltage(12000);
                chassis.setArcadeMaxSpeed(80);
            }else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2) && !correction) {
                if (std::abs(liftRotation.get_position() - 26800) < 1000) {
                    liftMotors.brake();
                } else {
                    liftMotors.move_voltage(-9000);
                    chassis.setArcadeMaxSpeed(127);
                }
            } else {
                liftMotors.brake();
            }
            pros::delay(10);
        }
    }

    //Automatic roller function that spins the roller until within a hue range of 20 of either blue/red (depending on alliance color)
    //as well as one override button (down button) in case of sensor/program failure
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

    //Claw toggling functionality (intake/outtake done by two buttons that can toggle to a neutral state)
    void clawControl() { 
        while (true) {
            if (!driverInControl()) { pros::delay(20); continue; }
            if (master.get_digital_new_press(DIGITAL_R1)) {
                if (!CT1) {
                    claw.move_voltage(12000);
                    CT1 = true;
                    CT2 = false;
                } else if (CT1) {
                    claw.move_voltage(4000);
                    CT1 = false;
                    CT2 = false;
                }
        }
        
            if (master.get_digital_new_press(DIGITAL_R2)) {
                if (!CT2) {
                    claw.move_voltage(-12000);
                    pros::delay(500);
                    claw.brake();
                    CT2 = true;
                    CT1 = false;
                } else if (CT2) {
                    claw.move_voltage(4000);
                    CT2 = false;
                    CT1 = false;
                }
            }
            pros::delay(10);   // yield - without this the task never sleeps and starves the screen/LVGL task
        }
    }

    // Distance sensor resets live in the library now: chassis.resetFromWall(),
    // chassis.learnWall(). See docs/DistanceSensors.md.

    // Setup helper: prints what each wall sensor reads right now (inches).
    void printWallReadings() {
        printf("[walls] side-front %.2f   side-rear %.2f   back %.2f   (nan = not reading)\n",
               chassis.readWallSensor(sideFrontWall), chassis.readWallSensor(sideRearWall),
               chassis.readWallSensor(frontWall));
    }

    //Drives the robot straight using chassis.tank with speed (in percent) until the distance sensor reads below 5 inches or hits the timeout (in milliseconds)
    void autoClamp(double speed, double timeout) {
        int start = pros::millis();
        while (((clampDistance.get_distance()/25.4) < 5) && ((start - pros::millis()) < timeout)) {
            claw.move_voltage(12000); //close claw
            chassis.tank(speed, speed); //tank to make sure chassis drives straight
            pros::delay(10); //delay to save resources
        } 
        claw.move_voltage(-12000); //close claw and brake
        pros::delay(250);
        claw.brake();
    }


