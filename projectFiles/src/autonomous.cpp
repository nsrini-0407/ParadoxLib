#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cstdio>


//flip angles, xes, roller motor, swing turn sides

void testing(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	claw.move(50);
	roller.move_voltage(12000);
	liftMotors.move_voltage(9500);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0, -15, 1200, {.reverse = true});
	chassis.turnToAngle(-90, 1200, {.speedCap = 60});
	chassis.driveToPoint(-12.5, -14, 1400);
	liftMotors.move_voltage(-12000);
	pros::delay(400);
	claw.move(-127);
	pros::delay(300);
	liftMotors.brake();
	chassis.driveToPoint(5, -14, 1400, {.reverse = true});
	chassis.turnToAngle(-137, 1200);
	chassis.driveToPoint(-14, -33, 2000);
	claw.move(127);
	pros::delay(500);
	liftMotors.move_voltage(10000);
	pros::delay(600);
	liftMotors.brake();
	chassis.driveToPoint(-19.5, -38.5, 2000);
	chassis.turnToAngle(0, 1200);
	chassis.driveToPoint(-20, -20.5, 2000);
	liftMotors.move_voltage(-8000);
	pros::delay(500);
	liftMotors.brake();

}
