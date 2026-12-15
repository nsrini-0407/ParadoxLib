#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cstdio>


//flip angles, xes, roller motor, swing turn sides

void closeSafe(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	if (r==1) {
		rightRoller.move(127);
	} else if (r==-1) {
		leftRoller.move(127);
	}
	liftMotors.move_voltage(9500);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -12, 800, {.reverse = true, .driveTune = {.smallErrorTimeout = 250, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 750);
	chassis.driveToPoint(-12.75*r, -13.5, 900, {.speedCap = 80});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 1000, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 650);
	chassis.driveToPoint(-11.8*r, -3.75, 800);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-50*r, 750, {.turnTune = {.kP = 7.2}});
	chassis.driveToPoint(-2.5*r, -11, 850, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(900);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 650);
	chassis.driveToPoint(-12.5*r, -13.5, 800, {.speedCap = 80});
	liftMotors.move_voltage(-12000);
	pros::delay(250);
	claw.move_voltage(-12000);
	pros::delay(100);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(-0.5*r, -12.5, 800, {.reverse = true, .background = true});
	pros::delay(150);
	liftMotors.move_voltage(-5000);
	pros::delay(250);
	liftMotors.brake();
	chassis.waitForMotion(); 
	chassis.turnToAngle(-142.5*r, 750);
	claw.move_voltage(-12000);
	chassis.driveToPoint(-15.9*r, -32.4, 2000, {.speedCap = 60});
	claw.move_voltage(12000);
	chassis.waitForMotion();
	chassis.turnToAngle(-15*r, 1000, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-19*r, -18.5, 800, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(500);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-9000);
	pros::delay(300);
	claw.move_voltage(-12000);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();

}

void closeDoubleWall(Chassis &chassis) {
	chassis.setPose(0, 0, 0);
	if (r==1) {
		rightRoller.move(127);
	} else if (r==-1) {
		leftRoller.move(127);
	}
	liftMotors.move_voltage(9500);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -11.5, 525, {.reverse = true, .driveTune = {.smallErrorTimeout = 250, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 650);
	chassis.driveToPoint(-12.75*r, -13.5, 850, {.speedCap = 70});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 775, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 550);
	chassis.driveToPoint(-10.6*r, -3.15, 800);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-50*r, 575, {.turnTune = {.kP = 7.2}});
	chassis.driveToPoint(-2.5*r, -12, 800, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(700);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 650);
	chassis.driveToPoint(-12.5*r, -13.5, 800, {.speedCap = 87.5});
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move_voltage(-12000);
	pros::delay(150);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(10*r, -13.5, 1000, {.reverse = true,.driveTune = {.kP = 25}, .background = true});
	pros::delay(175);
	liftMotors.move_voltage(-8000);
	pros::delay(200);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(42.5*r, 850);   // 132.5 deg turn: 675 ms cut it off mid-turn
	chassis.driveToPoint(20.75*r, -3.175, 900,  {.handoffRange = 0.5});
		// {.speedFloor = 15, .handoffRange = 0.15 ,.driveTune = {.kD = 9}});
	if (r==1) {
		chassis.swingToAngle(0, Pivot::LEFT, 800);
	} else if (r==-1) {
		chassis.swingToAngle(0*r, Pivot::RIGHT, 800);
	}
	chassis.turnToAngle(70*r, 800);
	chassis.driveToPoint(21.25*r, -6, 8000, {.reverse = true, .speedFloor = 40,  .handoffRange = 2, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(500);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(126*r, 700, {.speedFloor = 20, .handoffRange = 1.25});
	chassis.driveToPoint(24*r, -10, 800, {.speedFloor = 90, .driveTune = {.kP = 150}, .background = true});
	pros::delay(300);
	liftMotors.move_voltage(-12000);
	pros::delay(700);
	liftMotors.brake();
	claw.brake();
	claw.move_voltage(-12000);
}


void skillsAuton(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	if (r==1) {
		rightRoller.move(127);
	} else if (r==-1) {
		leftRoller.move(127);
	}
	liftMotors.move_voltage(9500);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -11.5, 525, {.reverse = true, .driveTune = {.smallErrorTimeout = 250, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 650);
	chassis.driveToPoint(-12.75*r, -13.5, 850, {.speedCap = 70});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 775, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 550);
	chassis.driveToPoint(-10.6*r, -3.15, 800);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-50*r, 575, {.turnTune = {.kP = 7.2}});
	chassis.driveToPoint(-2.5*r, -12, 800, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(700);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 650);
	chassis.driveToPoint(-12.5*r, -13.5, 800, {.speedCap = 87.5});
	liftMotors.move_voltage(-12000);
	pros::delay(250);
	claw.move_voltage(-12000);
	pros::delay(250);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(-0.5*r, -12.5, 800, {.reverse = true, .background = true});
	pros::delay(200);
	liftMotors.move_voltage(-5000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion(); 
	chassis.turnToAngle(-142.5*r, 750);
	claw.move_voltage(-12000);
	chassis.driveToPoint(-16.4*r, -32.4, 8000, {.speedCap = 45});
	claw.move_voltage(12000);
	pros::delay(1000);
	chassis.turnToAngle(-15*r, 1000, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-19*r, -18.5, 800, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(500);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-9000);
	pros::delay(300);
	claw.move_voltage(-12000);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();
	chassis.driveToPoint(-14.5, -33, 2000, {.reverse = true, .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-10000);
	pros::delay(700);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-65, 800);
	claw.move_voltage(-12000);
	chassis.driveToPoint(-41.5, -15, 6000, {.speedCap = 45});
	claw.move_voltage(12000);
	pros::delay(1000);
	chassis.turnToAngle(75, 800, {.background = true}); 
	liftMotors.move_voltage(12000);
	pros::delay(800);
	liftMotors.brake(); 
	chassis.waitForMotion();
	chassis.driveToPoint(-26, -13.5, 1200, {.speedCap = 60});
	liftMotors.move_voltage(-6000);
	pros::delay(400);
	claw.move_voltage(-12000);
	pros::delay(175);
	liftMotors.brake();
	chassis.driveToPoint(-55.5, -15.5, 1400, {.reverse = true, .speedCap = 80,  .background = true});
	pros::delay(250);
	liftMotors.move_voltage(-7500);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(-12000);
	chassis.turnToAngle(135, 1500);
	chassis.driveToPoint(0, -55, 2000);
	claw.brake();
}
