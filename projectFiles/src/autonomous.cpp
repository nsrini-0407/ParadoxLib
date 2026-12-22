#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cstdio>


//flip angles, xes, roller motor, swing turn sides

void testing(Chassis& chassis) {
	chassis.turnToAngle(90, 10000, {.speedCap = 60});
}