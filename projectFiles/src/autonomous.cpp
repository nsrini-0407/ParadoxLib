#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cstdio>


//flip angles, xes, roller motor, swing turn sides

void testing(Chassis& chassis) {
	chassis.setPose(0, 0, 0);
	roller.move_voltage(12000);
	chassis.driveToPoint(0, -15.5, 1200, {.reverse = false});
	chassis.turnToAngle(-90, 1200, {.speedCap = 60});
	chassis.driveToPoint(-13, -14, 1400);

	


}
