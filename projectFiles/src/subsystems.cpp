#include "main.h"
#include "pros/adi.h"
#include "pros/rtos.hpp"
#include "pros/imu.hpp"

#include <cmath>
#include <algorithm>

//Helper functions for autonomous routines

//This is a simplified PD loop for controlling the double reverse 4 bar to different level stages up and down 
// for stacking, flipping toggles, etc. - PD helps with keeping movements balanced and precise
void moveLift(double targetLevel) { //accepts the number of levels to move up/down as a parameter - sets the target position for the lift to move to
        const double kp = 5; //tuned kP constant
		double error; 
		double velocity;     
        const double exitNet = 750; //degrees of error that we will accept as "close enough" to the target positionerror = targetLevel - liftRotation.get_position();
        error = targetLevel - liftRotation.get_position();
		//if the difference between the target position and the current position is less than the exitNet, we are close enough to the target position and can stop moving the lift
			if (std::abs(error) < exitNet) {
				liftMotors.brake();
            //if this isn't the case, we move to the target using the PD loop to adjust velocity in real time based on the error 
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
    }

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
               chassis.readWallSensor(backWall));
    }


