#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include "robot-config.h"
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
	chassis.driveToPoint(0, -15, 750, {.reverse = true});
	chassis.turnToAngle(-90, 850, {.speedCap = 60});
	chassis.driveToPoint(-13.5, -14, 850);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(300);
	liftMotors.brake();
	chassis.driveToPoint(5, -14, 850, {.reverse = true});
	chassis.turnToAngle(-137, 800, {.speedCap = 60});
	chassis.driveToPoint(-14.5, -32.5, 1750);
	claw.move(127);
	pros::delay(250);
	chassis.driveToPoint(-19.5, -38.5, 750, {.background = true});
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
	chassis.driveToPoint(-39.25, -18.5, 1000, {.speedCap = 90});
	claw.move(127);
	chassis.driveToPoint(-41, -15, 1000);
	chassis.turnToAngle(90, 1000, {.speedCap = 45, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(850);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-24, -13, 1500, {.speedCap = 92.5});
	liftMotors.move_voltage(-10000);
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
	chassis.turnToAngle(0, 1000, {.speedCap = 60});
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
	chassis.driveToPoint(-24, -12.5, 3500, {.speedCap = 42.5, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(950);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-7500);
	pros::delay(300);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	// chassis.driveToPoint(-54.5, -13.5, 2000, {.reverse = true, .background = true});
	// pros::delay(250);
	// liftMotors.move_voltage(-12000);
	// pros::delay(600);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(0, 1000, {.speedCap = 60});
	// //if (std::abs(0 - chassis.getPose().theta) <= 2) {
	// if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
	// 	chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	// }
	// claw.move(127);
	// chassis.driveToPoint(-54.5, 0, 2250);
	// pros::delay(300);
	// chassis.driveToPoint(-54.5, -13.5, 2000, {.reverse = true, .speedCap = 50, .background = true});
	// liftMotors.move_voltage(12000);
	// pros::delay(250);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(90, 1000, {.speedCap = 60});
	// chassis.driveToPoint(-24, -12.5, 3500, {.speedCap = 40, .background = true});
	// liftMotors.move_voltage(12000);
	// pros::delay(1100);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// pros::delay(250);
	// liftMotors.move_voltage(-8000);
	// pros::delay(450);
	// claw.move(-127);
	// pros::delay(200);
	// liftMotors.brake();
	
	chassis.driveToPoint(-62.5, -13.5, 2000, {.reverse = true, .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-12000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	imu.setHeading(90);
	chassis.driveToPoint(-54.5, -13.5, 1750);
	chassis.turnToAngle(0, 1300, {.speedCap = 60});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (30.2- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(100);
	chassis.driveToPoint(-54.5, 2, 2250, {.speedCap = 55});
	pros::delay(550);
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 30, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 60});
	chassis.driveToPoint(-46.5, -33.5, 1200);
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
	chassis.turnToAngle(0, 1300, {.speedCap = 60});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 1, 1500, {.speedCap = 55});
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 30, .background = true});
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
	chassis.driveToPoint(-46.5, -33.5, 1200, {.speedCap = 60});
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
	chassis.turnToAngle(0, 1300, {.speedCap = 60});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 1, 1500, {.speedCap = 55});
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 30, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(125);
	liftMotors.move_voltage(12000);
	pros::delay(675);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 50});
	chassis.driveToPoint(-46.5, -33.5, 1200, {.speedCap = 90});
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
	chassis.turnToAngle(0, 1300, {.speedCap = 60});
	//if (std::abs(0 - chassis.getPose().theta) <= 2) {
	if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
		chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	}
	claw.move(127);
	chassis.driveToPoint(-54.5, 1, 1500, {.speedCap = 55});
	chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 30, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(125);
	liftMotors.move_voltage(12000);
	pros::delay(825);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135, 1000, {.speedCap = 50});
	chassis.driveToPoint(-46.5, -33.5, 1200, {.speedCap = 80});
	pros::delay(300);
	liftMotors.move_voltage(-10000);
	pros::delay(450);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake(); 

	// chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .background = true});
	// pros::delay(175);
	// liftMotors.move_voltage(-12000);
	// pros::delay(350);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(0, 1300, {.speedCap = 45});
	// //if (std::abs(0 - chassis.getPose().theta) <= 2) {
	// if (std::abs(sideRearDist.get() - sideFrontDist.get() - 12.7) <= 19.05) {
	// 	chassis.setPose(-54.5 - (7 - (sideFrontDist.get()/25.4)), -25 + (28.7- (frontDist.get()/25.4)), chassis.getPose().theta);
	// }
	// claw.move(127);
	// chassis.driveToPoint(-54.5, 0, 1500);
	// chassis.driveToPoint(-54.5, -25, 2000, {.reverse = true, .speedCap = 45, .background = true});
	// liftMotors.move_voltage(12000);
	// pros::delay(400);
	// liftMotors.brake();
	// pros::delay(125);
	// liftMotors.move_voltage(12000);
	// pros::delay(1075);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(135, 1000, {.speedCap = 60});
	// chassis.driveToPoint(-46.5, -33.5, 1200, {.speedCap = 75});
	// pros::delay(250);
	// liftMotors.move_voltage(-10000);
	// pros::delay(450);
	// claw.move(-127);
	// pros::delay(200);
	// liftMotors.brake(); 

	chassis.turnToAngle(120, 800, {.speedCap = 60, .speedFloor = 25, .handoffRange = 0.75, });
	chassis.tank(-60, -60);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	liftMotors.brake();
	pros::delay(600);
	chassis.brake();
	imu.setHeading(90);
	chassis.turnToAngle(105, 1000, {.speedCap = 60});
	chassis.driveToPoint(-19, -35.5, 1000, {.speedFloor = 30, .handoffRange = 1.5, });
	chassis.turnToAngle(-125, 1000, {.speedCap = 60, .speedFloor = 35, .handoffRange = 1.5});
	chassis.driveToPoint(-59.5, -63.5, 1500);
	chassis.turnToAngle(-90, 900, {.speedCap = 60});
	while (!((std::abs(rightOptical.get_hue() - redHue) <= 20))) {
		rightRoller.move_voltage(4500);
		pros::delay(10);
	}
	rightRoller.brake();
	chassis.driveToPoint(-6, -62, 3000, {.reverse = true});
}

void awp (Chassis& chassis) {
	chassis.setPose(-0.5*r,0,30*r);
	claw.move(127);
	liftMotors.move_voltage(12000);
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	chassis.tank(45, 45);
	pros::delay(375);
	chassis.brake();
	chassis.turnToAngle(165*r, 1200, {.speedCap = 55, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion(); 
	chassis.driveToPoint(3.5*r, -5.5, 650, {.driveTune = {.kP = 17.5}});
	liftMotors.move_voltage(-9000); 
	pros::delay(350); 
	claw.move(-127);
	pros::delay(250);
	liftMotors.brake();
	chassis.driveToPoint(.75*r, 2, 725, {.reverse = true, .driveTune = {.kP = 17.5}});
	chassis.turnToAngle(-120*r, 850, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(250);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-13.75*r, -8, 1000, {.speedCap = 90, .speedFloor = 5, .handoffRange = 0.25});
	claw.move(127);
	chassis.driveToPoint(-20*r, -12.5, 900);
	chassis.turnToAngle(90*r, 850, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(900);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(0*r, -11.5, 850, {.speedCap = 90});
	liftMotors.move_voltage(-9000);
	pros::delay(350);
	claw.move(-127);
	pros::delay(100);
	liftMotors.brake();
	chassis.driveToPoint(-19*r, -11.5, 900, {.reverse = true, .background = true});
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135*r, 850, {.speedCap = 60});
	chassis.driveToPoint(2*r, -31, 1500, {.speedCap = 90,  .speedFloor = 5, .handoffRange = 0.25});
	// chassis.swingToAngle(30,Pivot::LEFT, 850, {.speedCap = 60, .speedFloor = 40, .handoffRange = 0.75, .background = true});
	claw.move(127);
	pros::delay(100);
	chassis.driveToPoint(28.8*r, 3.65, 2500, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	if (r==1){
		if (color == "Red") { 
			while (!((std::abs(leftOptical.get_hue() - redHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(leftOptical.get_hue() - blueHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
	}
	else {
		if (color == "Red") {
			while (!((std::abs(rightOptical.get_hue() - redHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(rightOptical.get_hue() - blueHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
		
	}
	rightRoller.brake();
	leftRoller.brake();
	chassis.turnToAngle(110*r, 850, {.speedCap = 60, .speedFloor = 20, .handoffRange = 1});
	chassis.driveToPoint(50*r, -8, 1150, {.speedFloor = 10, .handoffRange = 1, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(500);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-12000);
	pros::delay(200);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();
}

void doubleWallSafe(Chassis& chassis) {
	chassis.setPose(0*r, 0, 0*r);
	claw.move(50);
	if (r==1){
		rightRoller.move_voltage(12000);
	}
	else {
		leftRoller.move_voltage(12000);
	}
	liftMotors.move_voltage(9500);
	pros::delay(350);
	rightRoller.brake();
	leftRoller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -15, 750, {.reverse = true});
	chassis.turnToAngle(-90*r, 850, {.speedCap = 60});
	chassis.driveToPoint(-13.5*r, -14, 850);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(300);
	liftMotors.brake();
	chassis.driveToPoint(-2*r, -14, 1000, {.reverse = true});
	chassis.turnToAngle(-40*r, 900, {.speedCap = 60});
	claw.move(127);
	chassis.driveToPoint(-14.5*r, -2, 950);
	if(r == 1){
		chassis.swingToAngle(0, Pivot::RIGHT, 850, {.speedCap = 60});
	}
	else{
		chassis.swingToAngle(0, Pivot::LEFT, 850, {.speedCap = 60});
	}
	chassis.turnToAngle(-60*r, 850, {.speedCap = 60});
	chassis.driveToPoint(0*r, -14, 900, {.reverse = true, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(700);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 850, {.speedCap = 60});
	chassis.driveToPoint(-14.75*r, -14, 850);
	liftMotors.move_voltage(-10000);
	pros::delay(300);
	claw.move(-127);
	pros::delay(175);
	liftMotors.brake();
	chassis.driveToPoint(12*r, -14, 1200, {.reverse = true, .background = true});
	pros::delay(300);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(40*r, 850, {.speedCap = 60});
	claw.move(127);
	chassis.driveToPoint(22.5*r, -1, 850);
	if(r == 1){
		chassis.swingToAngle(0, Pivot::LEFT, 850, {.speedCap = 60});
	}
	else {
		chassis.swingToAngle(0, Pivot::RIGHT, 850, {.speedCap = 60});
	}
	chassis.turnToAngle(150*r, 850, {.speedCap = 60, .background = true});
	 liftMotors.move_voltage(12000);
	pros::delay(800);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(27*r, -6.5, 850);
	liftMotors.move_voltage(-10000);
	pros::delay(350);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();
	
}

void doubleWallNeutral(Chassis& chassis) {
	chassis.setPose(0.5*r,0,-30*r);
	claw.move(127);
	liftMotors.move_voltage(12000);
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	chassis.tank(45, 45);
	pros::delay(375);
	liftMotors.brake();
	chassis.brake();
	chassis.turnToAngle(-60*r, 1200, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion(); 
	chassis.driveToPoint(6*r, -1, 600, {.reverse = true});
	chassis.turnToAngle(-135*r, 850, {.speedCap = 60});
	chassis.driveToPoint(-1.5*r, -9, 750);
	liftMotors.move_voltage(-10000); 
	pros::delay(350); 
	claw.move(-127);
	pros::delay(250);
	liftMotors.brake();
	chassis.driveToPoint(25*r, -2, 1000, {.reverse = true, .background = true,  });
	pros::delay(450);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0*r, 700, {.speedCap = 60});
	claw.brake();
	chassis.driveToPoint(28*r, 4, 600);
	if (r==1){
		if (color == "Red") { 
			while (!((std::abs(leftOptical.get_hue() - redHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(leftOptical.get_hue() - blueHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
	}
	else {
		if (color == "Red") {
			while (!((std::abs(rightOptical.get_hue() - redHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(rightOptical.get_hue() - blueHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
		
	}
	leftRoller.brake();
	rightRoller.brake();
	chassis.driveToPoint(25*r, -13, 700, {.reverse = true});
	chassis.turnToAngle(40*r, 850, {.speedCap = 60});
	claw.move(127);
	chassis.driveToPoint(38.5*r, 1, 900);
	if (r==1){
		chassis.swingToAngle(0, Pivot::LEFT, 850, {.speedCap = 60});
	}
	else {
		chassis.swingToAngle(0, Pivot::RIGHT, 850, {.speedCap = 60});
	}
	chassis.turnToAngle(60*r, 850, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(800);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(35*r, -3, 600, {.reverse = true,});
	chassis.turnToAngle(130*r, 750, {.speedCap = 60});
	chassis.driveToPoint(40*r, -7.5, 850);
	liftMotors.move_voltage(-10500);
	pros::delay(300);
	claw.move(-127);
	pros::delay(150);
	liftMotors.brake();
	chassis.driveToPoint(30*r, -1, 750, {.reverse = true});
	claw.move(127);
	pros::delay(150);
	claw.brake();
	chassis.turnToAngle(-170*r, 800, {.speedCap = 60});
}

void doubleWallAlliance(Chassis& chassis) {
	chassis.setPose(0.5*r,0,-30*r);
	claw.move(127);
	liftMotors.move_voltage(12000);
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	chassis.tank(45, 45);
	pros::delay(375);
	liftMotors.brake();
	chassis.brake();
	chassis.turnToAngle(-60*r, 1200, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion(); 
	chassis.driveToPoint(6*r, -1, 600, {.reverse = true});
	chassis.turnToAngle(-135*r, 850, {.speedCap = 60});
	chassis.driveToPoint(-1.5*r, -9, 750);
	liftMotors.move_voltage(-10000); 
	pros::delay(350); 
	claw.move(-127);
	pros::delay(250);
	liftMotors.brake();
	chassis.driveToPoint(25*r, -2, 1000, {.reverse = true, .background = true,  });
	pros::delay(450);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(0*r, 700, {.speedCap = 60});
	claw.brake();
	chassis.driveToPoint(28*r, 4, 600);
	if (r==1){
		if (color == "Red") { 
			while (!((std::abs(leftOptical.get_hue() - redHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(leftOptical.get_hue() - blueHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
	}
	else {
		if (color == "Red") {
			while (!((std::abs(rightOptical.get_hue() - redHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(rightOptical.get_hue() - blueHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
		
	}
	rightRoller.brake();
	leftRoller.brake();
	chassis.driveToPoint(25*r, -13, 700, {.reverse = true});
	chassis.turnToAngle(40*r, 850, {.speedCap = 60});
	claw.move(127);
	chassis.driveToPoint(38.5*r, 1, 900);
	if (r==1) {
		chassis.swingToAngle(0*r, Pivot::LEFT, 850, {.speedCap = 60});
	}
	else {
		chassis.swingToAngle(0*r, Pivot::RIGHT, 850, {.speedCap = 60});

	}
	chassis.turnToAngle(60*r, 850, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(19*r, -12, 900, {.reverse = true, .background = true});
	liftMotors.move_voltage(9500);
	pros::delay(800);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 850, {.speedCap = 60});
	chassis.driveToPoint(0*r, -12, 800, {.speedCap = 87.5});
	pros::delay(250);
	liftMotors.move_voltage(-10000);
	pros::delay(400);
	liftMotors.brake();
}

void allAlliance(Chassis& chassis) {
	chassis.setPose(-0.5*r,0,30*r);
	claw.move(127);
	liftMotors.move_voltage(12000);
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	chassis.tank(45, 45);
	pros::delay(375);
	chassis.brake();
	chassis.turnToAngle(165*r, 1200, {.speedCap = 55, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(500);
	liftMotors.brake();
	chassis.waitForMotion(); 
	chassis.driveToPoint(3.5*r, -5.5, 650, {.driveTune = {.kP = 17.5}});
	liftMotors.move_voltage(-9000); 
	pros::delay(350); 
	claw.move(-127);
	pros::delay(250);
	liftMotors.brake();
	chassis.driveToPoint(.75*r, 2, 725, {.reverse = true, .driveTune = {.kP = 17.5}});
	chassis.turnToAngle(-120*r, 850, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(250);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-13.75*r, -8, 1000, {.speedCap = 90, .speedFloor = 5, .handoffRange = 0.25});
	claw.move(127);
	chassis.driveToPoint(-20*r, -12.5, 900);
	chassis.turnToAngle(90*r, 850, {.speedCap = 60, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(900);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(0*r, -11.5, 850, {.speedCap = 90});
	liftMotors.move_voltage(-9000);
	pros::delay(350);
	claw.move(-127);
	pros::delay(100);
	liftMotors.brake();
	chassis.driveToPoint(-19*r, -11.5, 900, {.reverse = true, .background = true});
	pros::delay(200);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(135*r, 850, {.speedCap = 60});
	chassis.driveToPoint(2*r, -31, 1500, {.speedCap = 90,  .speedFloor = 5, .handoffRange = 0.25});
	// chassis.swingToAngle(30,Pivot::LEFT, 850, {.speedCap = 60, .speedFloor = 40, .handoffRange = 0.75, .background = true});
	claw.move(127);
	pros::delay(100);
	chassis.driveToPoint(28.8*r, 3.65, 2500, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	if (r==1){
		if (color == "Red") { 
			while (!((std::abs(leftOptical.get_hue() - redHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(leftOptical.get_hue() - blueHue) <= 20))) {
				leftRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
	}
	else {
		if (color == "Red") {
			while (!((std::abs(rightOptical.get_hue() - redHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		} else if (color == "Blue") {
			while (!((std::abs(rightOptical.get_hue() - blueHue) <= 20))) {
				rightRoller.move_voltage(8000);
				pros::delay(10);
			}
		}
		
	}
	leftRoller.brake();
	rightRoller.brake();
	chassis.turnToAngle(110*r, 850, {.speedCap = 60, .speedFloor = 20, .handoffRange = 1});
	chassis.driveToPoint(50*r, -8, 1150, {.speedFloor = 10, .handoffRange = 1, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(500);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-12000);
	pros::delay(200);
	claw.move(-127);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();
}