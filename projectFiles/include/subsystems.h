#pragma once
#include "main.h"

extern void moveLift(double targetLevel);
extern void liftControl();
extern void autoRoller(std::string team);
extern void printWallReadings();
extern void clawControl();
extern void autoClamp(double speed, double timeout);
