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
	liftMotors.move_voltage(9000);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -11.5, 650, {.reverse = true, .driveTune = {.smallError = 0.5,  .smallErrorTimeout = 250,  .largeError = 1, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 800, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.75*r, -13.5, 1000, {.speedCap = 80});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 600, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 575, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.05*r, -3, 850);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-45*r, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(-2.5*r, -11, 750, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 575, {.turnTune = {.kP = 8.35}});
	chassis.driveToPoint(-12.5*r, -13.5, 950, {.speedCap = 80});
	liftMotors.move_voltage(-7750);
	pros::delay(400);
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
	liftMotors.move_voltage(9000);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -11.5, 650, {.reverse = true, .driveTune = {.smallError = 0.5,  .smallErrorTimeout = 250,  .largeError = 1, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 800, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.75*r, -13.5, 1000, {.speedCap = 80});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 600, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 575, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-10.055*r, -4, 850);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-45*r, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(-2.5*r, -11, 750, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 575, {.turnTune = {.kP = 8.35}});
	chassis.driveToPoint(-12.5*r, -13.5, 775, {.speedCap = 80});
	liftMotors.move_voltage(-7750);
	pros::delay(400);
	claw.move_voltage(-12000);
	pros::delay(100);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(12.5*r, -13.5, 1200, {.reverse = true,.driveTune = {.kP = 25}, .background = true});
	pros::delay(175);
	liftMotors.move_voltage(-8000);
	pros::delay(350);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(36*r, 900, {.turnTune = {.kP = 7.15}});
	chassis.driveToPoint(20.75*r, -3.75, 750);
		// {.speedFloor = 15, .handoffRange = 0.15 ,.driveTune = {.kD = 9}});
	if (r==1) {
		chassis.swingToAngle(0, Pivot::LEFT, 775);
	} else if (r==-1) {
		chassis.swingToAngle(0*r, Pivot::RIGHT, 775);
	}
	chassis.turnToAngle(70*r, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(21.25*r, -6, 750, {.reverse = true, .speedFloor = 25,  .handoffRange = 1, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(700);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(126*r, 600, {.speedFloor = 30, .handoffRange = 1.25});
	chassis.driveToPoint(24*r, -10, 650, {.driveTune = {.kP = 150}, .background = true});
	pros::delay(400);
	liftMotors.move_voltage(-12000);
	pros::delay(700);
	liftMotors.brake();
	claw.brake();
	claw.move_voltage(-12000);
}


void doubleLinePin (Chassis &chassis) { //i dont think this is differnt than closeSafe() since we cant do double line in 15 anyways, if needed copy from skills ig 
	chassis.setPose(0, 0, 0);
	if (r==1) {
		rightRoller.move(127);
	} else if (r==-1) {
		leftRoller.move(127);
	}
	liftMotors.move_voltage(9000);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -11.5, 650, {.reverse = true, .driveTune = {.smallError = 0.5,  .smallErrorTimeout = 250,  .largeError = 1, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 800, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.75*r, -13.5, 1000, {.speedCap = 80});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 600, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 575, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.05*r, -3, 850);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-45*r, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(-2.5*r, -11, 750, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 575, {.turnTune = {.kP = 8.35}});
	chassis.driveToPoint(-11.75*r, -13.5, 775, {.speedCap = 80});
	liftMotors.move_voltage(-7750);
	pros::delay(400);
	claw.move_voltage(-12000);
	pros::delay(100);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(-5*r, -16.5, 600, {.reverse = true, .driveTune = {.kP = 60, .slew = 700}, .background = true,});
	pros::delay(175);
	liftMotors.move_voltage(-5000);
	pros::delay(75);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(-12000);
	chassis.turnToAngle(-145*r, 600);
	chassis.driveToPoint(-17.5*r, -39, 1200, {.speedCap = 50});
	claw.move_voltage(12000);
	pros::delay(350);
	claw.brake();
	chassis.turnToAngle(-25*r, 800, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(300);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.driveToPoint(-16.5*r, -19, 750, {.background = true}); 
	liftMotors.move_voltage(12000);
	pros::delay(800);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-9000);
	pros::delay(250);
	claw.move_voltage(-12000);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();
}
// Skills: flip roller, preload -> neutral stake, 7x matchload <-> neutral
// stake, then 3 field pieces -> alliance stake, park midfield. ~118 pts max.
void skillsAuton(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	if (r==1) {
		rightRoller.move(127);
	} else if (r==-1) {
		leftRoller.move(127);
	}
	liftMotors.move_voltage(9000);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0*r, -11.5, 650, {.reverse = true, .driveTune = {.smallError = 0.5,  .smallErrorTimeout = 250,  .largeError = 1, .largeErrorTimeout = 525}, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 800, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.75*r, -13.5, 1000, {.speedCap = 80});
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-1.5*r, -12.5, 600, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-35*r, 575, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-11.05*r, -3, 850);
		// ,{.speedFloor = 15, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	if (r == 1) {
		chassis.swingToAngle(1, Pivot::RIGHT, 775);	
	} else if (r == -1) {
		chassis.swingToAngle(1*r, Pivot::LEFT, 775);
	}
	chassis.turnToAngle(-45*r, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(-2.5*r, -11, 750, {.reverse = true, .background = true});
	liftMotors.move_voltage(10000);
	pros::delay(750);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90*r, 575, {.turnTune = {.kP = 8.35}});
	chassis.driveToPoint(-12.5*r, -13.5, 950, {.speedCap = 80});
	liftMotors.move_voltage(-7750);
	pros::delay(400);
	claw.move_voltage(-12000);
	pros::delay(100);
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
	chassis.driveToPoint(-16.4*r, -32.9, 8000, {.speedCap = 45});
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
	chassis.driveToPoint(-41.5, -15.5, 6000, {.speedCap = 45});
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
	chassis.turnToAngle(135, 1200);
	chassis.driveToPoint(0, -55, 2000);
	claw.brake();
	// chassis.turnToAngle(0, 800);
	// chassis.driveToPoint(-54.5, 0, 1200);
	// claw.move_voltage(12000);
	// pros::delay(1000);
	// chassis.driveToPoint(-57, -15.5, 900, {.reverse = true, .background = true});
	// liftMotors.move_voltage(12000);
	// pros::delay(300);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(90, 800);
	// chassis.driveToPoint(-27, -13.5, 2000, {.speedCap = 40, .background = true});
	// liftMotors.move_voltage(12000);
	// pros::delay(600);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// liftMotors.move_voltage(-6000);
	// pros::delay(300);
	// claw.move_voltage(-12000);
	// pros::delay(250);
	// claw.brake();
	// liftMotors.brake();
	// chassis.driveToPoint(-54.5, -13.5, 1200, {.reverse = true, .speedCap = 80, .background = true});
	// pros::delay(250);
	// liftMotors.move_voltage(-12000);
	// pros::delay(500);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(0, 800);
	// chassis.driveToPoint(-54.5, 0, 1750);
	// claw.move_voltage(12000);
	// pros::delay(750);
	// chassis.driveToPoint(-54.5, -26, 1200, {.reverse = true, .background = true});
	// liftMotors.move_voltage(12000);
	// pros::delay(300);
	// liftMotors.brake();
	// chassis.waitForMotion();
	// chassis.turnToAngle(135, 800);

}
