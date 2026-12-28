#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include "subsystems.h"
#include <cstdio>


void skillsAuton(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	claw.move(50);
	rightRoller.move_voltage(12000);
	liftMotors.move_voltage(9500);
	pros::delay(350);
	rightRoller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0, -15, 1200, {.reverse = true});
	chassis.turnToAngle(-90, 1200, {.speedCap = 60});
	chassis.driveToPoint(-13.5, -14, 1400);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(300);
	liftMotors.brake();
	chassis.driveToPoint(5, -14, 1400, {.reverse = true});
	chassis.turnToAngle(-137, 1200, {.speedCap = 60});
	chassis.driveToPoint(-14.5, -32.5, 2000);
	claw.move(127);
	pros::delay(500);
	liftMotors.move_voltage(10000);
	pros::delay(750);
	liftMotors.brake();
	chassis.driveToPoint(-19.5, -38.5, 2000);
	chassis.turnToAngle(0, 1200, {.speedCap = 60});
	chassis.driveToPoint(-20, -18.5, 2000);
	liftMotors.move_voltage(-8000);
	pros::delay(300);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	chassis.driveToPoint(-17, -41, 1200, {.reverse = true, .background = true});
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-45, 1200, {.speedCap = 45});
	chassis.driveToPoint(-39, -19, 1500, {.speedCap = 90});
	claw.move(127);
	pros::delay(300);
	chassis.driveToPoint(-41, -15, 1000, {.background = true});
	liftMotors.move_voltage(10000);
	pros::delay(850);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(90, 1000, {.speedCap = 45});
	chassis.driveToPoint(-25, -13.5, 1500, {.speedCap = 90});
	liftMotors.move_voltage(-10000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	chassis.driveToPoint(-54.5, -13.5, 2000, {.reverse = true, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -13.5 + (18.5 - (frontDist.get()/25.4)), chassis.getPose().theta);
	} 
	claw.move(127);
	chassis.driveToPoint(-54.5, 0, 2250);
	pros::delay(300);
	chassis.driveToPoint(-54.5, -12.5, 2500, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(90, 1000, {.speedCap = 40, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(700);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-25, -12.5, 3500, {.speedCap = 40});
	liftMotors.move_voltage(-8000);
	pros::delay(300);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	chassis.driveToPoint(-54.5, -12.5, 2000, {.reverse = true, .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -13.5 + (18.5 - (frontDist.get()/25.4)), chassis.getPose().theta);
	} 
	claw.move(127);
	chassis.driveToPoint(-54.5, 0, 2250);
	pros::delay(300);
	chassis.driveToPoint(-54.5, -12.5, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(250);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(90, 1000, {.speedCap = 45});
	liftMotors.move_voltage(12000);
	pros::delay(1000);
	liftMotors.brake();
	chassis.driveToPoint(-25, -12.5, 3500, {.speedCap = 45});
	liftMotors.move_voltage(-8000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	
	chassis.driveToPoint(-54.5, -12.5, 2000, {.reverse = true, .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-12000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -13.5 + (18.5 - (frontDist.get()/25.4)), chassis.getPose().theta);
	} 
	claw.move(100);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 45});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 90});
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(300);
	liftMotors.brake();


	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true});
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2 - (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 45});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 90});
	liftMotors.move_voltage(-10000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake(); 

	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .background = true});
	pros::delay(175);
	liftMotors.move_voltage(-12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 45});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 90});
	liftMotors.move_voltage(-10000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake(); 

	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .background = true});
	pros::delay(175);
	liftMotors.move_voltage(-12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 45});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	liftMotors.move_voltage(12000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 90});
	liftMotors.move_voltage(-10000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake(); 

	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .background = true});
	pros::delay(175);
	liftMotors.move_voltage(-12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	if (std::abs(0 - chassis.getPose().theta) <= 2) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 45});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	liftMotors.move_voltage(12000);
	pros::delay(800);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 90});
	liftMotors.move_voltage(-10000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake(); 

}