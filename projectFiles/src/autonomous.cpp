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
	pros::delay(250);
	chassis.driveToPoint(-19.5, -38.5, 2000, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1200, {.speedCap = 60});
	chassis.driveToPoint(-20, -18.5, 2000);
	liftMotors.move_voltage(-12000);
	pros::delay(200);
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
	chassis.driveToPoint(-39.25, -18.5, 1500, {.speedCap = 90});
	claw.move(127);
	pros::delay(250);
	chassis.driveToPoint(-41, -15, 1000, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(850);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(90, 1000, {.speedCap = 45});
	chassis.driveToPoint(-25, -13.5, 1500, {.speedCap = 92.5});
	pros::delay(350);
	liftMotors.move_voltage(-12000);
	pros::delay(275);
	claw.move(-127);
	pros::delay(175);
	liftMotors.brake();
	chassis.driveToPoint(-62.5, -13.5, 2000, {.reverse = true, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	imu.setHeading(90);
	chassis.driveToPoint(-54.5, -13.5, 2000);
	chassis.turnToAngle(0, 1000, {.speedCap = 45});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 0, 2250);
	pros::delay(300);
	chassis.driveToPoint(-54.5, -13.5, 2500, {.reverse = true, .speedCap = 50, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(90, 1000, {.speedCap = 60});
	chassis.driveToPoint(-25, -13, 3500, {.speedCap = 40, .background = true});
	liftMotors.move_voltage(9000);
	pros::delay(850);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-8000);
	pros::delay(300);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	chassis.driveToPoint(-54.5, -13.5, 2000, {.reverse = true, .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0, 1000, {.speedCap = 60});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 0, 2250);
	pros::delay(300);
	chassis.driveToPoint(-54.5, -13.5, 2000, {.reverse = true, .speedCap = 50, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(250);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(90, 1000, {.speedCap = 60});
	liftMotors.move_voltage(9000);
	pros::delay(1250);
	liftMotors.brake();
	chassis.driveToPoint(-25, -13, 3500, {.speedCap = 40});
	liftMotors.move_voltage(-8000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	
	chassis.driveToPoint(-62.5, -13.5, 2000, {.reverse = true, .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-12000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	imu.setHeading(90);
	chassis.driveToPoint(-54.5, -13.5, 1750);
	chassis.turnToAngle(0, 1300, {.speedCap = 45});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(100);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 55});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	chassis.driveToPoint(-47.5, -33.5, 1200);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(300);
	liftMotors.brake();


	chassis.turnToAngle(120, 800, {.speedCap = 60, .speedFloor = 25, .handoffRange = 0.75, });
	chassis.tank(-60, -60);
	pros::delay(1000);
	chassis.brake();
	imu.setHeading(90);
	chassis.driveToPoint(-54.5, -22, 2000);
	chassis.turnToAngle(0, 1300, {.speedCap = 45});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(125);
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	// liftMotors.move_voltage(12000);
	// pros::delay(400);
	// liftMotors.brake();
	// chassis.waitForMotion();
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 60});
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
	chassis.turnToAngle(0, 1300, {.speedCap = 45});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(125);
	liftMotors.move_voltage(12000);
	pros::delay(675);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 50});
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
	chassis.turnToAngle(0, 1300, {.speedCap = 45});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 45});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(125);
	liftMotors.move_voltage(12000);
	pros::delay(825);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 50});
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
	chassis.turnToAngle(0, 1300, {.speedCap = 45});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 2, 2250);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(125);
	liftMotors.move_voltage(12000);
	pros::delay(1075);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	chassis.driveToPoint(-47.5, -33.5, 1200, {.speedCap = 90});
	liftMotors.move_voltage(-10000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake(); 

	chassis.turnToAngle(120, 800, {.speedCap = 60, .speedFloor = 25, .handoffRange = 0.75, });
	chassis.tank(-60, -60);
	pros::delay(1000);
	chassis.brake();
	imu.setHeading(90);
	chassis.driveToPoint(-54.5, -22, 2000);
	chassis.turnToAngle(110, 1000, {.speedCap = 60});
	chassis.driveToPoint(-19, -38, 1500, {.reverse = false});
	chassis.turnToAngle(-125, 1000, {.speedCap = 60});
	chassis.driveToPoint(-65, -62, 1200);
	while (!((std::abs(rightOptical.get_hue() - redHue) <= 20))) {
		rightRoller.move_voltage(4500);
		pros::delay(10);
	}
	rightRoller.brake();
	chassis.driveToPoint(-6, -62, 3000, {.reverse = true});
}