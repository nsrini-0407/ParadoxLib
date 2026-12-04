#pragma once
#include "81yOdom/chassis/Chassis.hpp"
#include "pros/adi.hpp"

// Defined in main.cpp - shared here so autonomous.cpp can drive them too.


void closeSafe(Chassis& chassis);
void closeDoubleWall(Chassis& chassis);
void doubleLinePin(Chassis& chassis);
void skillsAuton(Chassis& chassis);

