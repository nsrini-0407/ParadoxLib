#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cstdio>

// WP route: flip roller, score preload + 1 field piece on our alliance goal,
// score 1 more piece on the neutral goal (already holding 1) -> 4 pins across
// 2 goals, 40 pts, qualifies for the Autonomous Win Point on our side alone.
void closeSafe(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	rightRoller.move(127);
	liftMotors.move_voltage(12000);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0, -12.5, 800, {.reverse = true, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90, 800);
	chassis.driveToPoint(-14.25, -16.5, 800);
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-5.25, -16.5, 1000, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-32.5, 650, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-13.75, -4.25, 1000, {.speedFloor = 25, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	chassis.swingToAngle(1, Pivot::RIGHT, 775);
	chassis.turnToAngle(-45, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(-3, -14, 700, {.reverse = true, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90, 600, {.turnTune = {.kP = 8.35}});
	chassis.driveToPoint(-13.75, -16.5, 800);
	liftMotors.move_voltage(-10500);
	pros::delay(275);
	claw.move_voltage(-12000);
	pros::delay(200);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(-5, -16.5, 600, {.reverse = true, .driveTune = {.kP = 60, .slew = 700}, .background = true,});
	pros::delay(175);
	liftMotors.move_voltage(-5000);
	pros::delay(75);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(-12000);
	chassis.turnToAngle(-145, 600);
	chassis.driveToPoint(-16, -38, 950, {.speedCap = 65});
	claw.move_voltage(12000);
	chassis.turnToAngle(75, 800, {.background = true}); 
	liftMotors.move_voltage(12000);
	pros::delay(200);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.setBrakeMode(pros::MotorBrake::coast);
	chassis.driveToPoint(28, -17.5, 1200, {.background = true});
	liftMotors.move_voltage(12000);
	pros::delay(525);
	liftMotors.brake();
	chassis.waitForMotion();
	liftMotors.move_voltage(-8000);
	pros::delay(400);
	claw.move_voltage(-12000);
	pros::delay(200);
	liftMotors.brake();
	claw.brake();
}

void closeDoubleWall(Chassis &chassis) {
	chassis.setPose(0, 0, 0);
	rightRoller.move(127);
	liftMotors.move_voltage(12000);
	pros::delay(350);
	roller.brake();
	pros::delay(50);
	liftMotors.brake();
	chassis.driveToPoint(0, -12.5, 800, {.reverse = true, .background = true});
	chassis.waitForMotion();
	chassis.turnToAngle(-90, 800);
	chassis.driveToPoint(-14.25, -16.5, 800);
	liftMotors.move_voltage(-9000);
	pros::delay(450);
	liftMotors.brake();
	claw.move_voltage(-12000);
	pros::delay(50);
	chassis.driveToPoint(-5.25, -16.5, 1000, {.reverse = true, .driveTune = {.kP = 29}, .background = true});
	liftMotors.move_voltage(-12000);
	pros::delay(80);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(-32.5, 650, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(-13.75, -4.25, 1000, {.speedFloor = 25, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	chassis.swingToAngle(1, Pivot::RIGHT, 775);
	chassis.turnToAngle(-45, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(-3, -14, 700, {.reverse = true, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
	chassis.turnToAngle(-90, 600, {.turnTune = {.kP = 8.35}});
	chassis.driveToPoint(-13.75, -16.5, 800);
	liftMotors.move_voltage(-10500);
	pros::delay(275);
	claw.move_voltage(-12000);
	pros::delay(200);
	claw.brake();
	liftMotors.brake();
	chassis.driveToPoint(10, -16.5, 1000, {.reverse = true,.driveTune = {.kP = 27}, .background = true});
	pros::delay(175);
	liftMotors.move_voltage(-5000);
	pros::delay(75);
	liftMotors.brake();
	chassis.waitForMotion();
	claw.move_voltage(12000);
	chassis.turnToAngle(36, 900, {.turnTune = {.kP = 6.675}});
	chassis.driveToPoint(26, -4.25, 1000, {.speedFloor = 25, .handoffRange = 0.5,.driveTune = {.kD = 9}});
	chassis.swingToAngle(0, Pivot::LEFT, 775);
	chassis.turnToAngle(45, 500, {.turnTune = {.kP = 10}});
	chassis.driveToPoint(10, -11.5, 1500, {.reverse = true, .background = true});
	liftMotors.move_voltage(12000);
	pros::delay(600);
	liftMotors.brake();
	chassis.waitForMotion();
}

// Same route mirrored (x negated) so it runs from the other starting tile.
void rightAuton(Chassis& chassis) {
}

// Skills: flip roller, preload -> neutral stake, 7x matchload <-> neutral
// stake, then 3 field pieces -> alliance stake, park midfield. ~118 pts max.
void skillsAuton(Chassis& chassis) {


}
