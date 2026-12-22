#include "main.h"
#include "autonomous.hpp"
#include "pros/device.hpp"
#include "pros/rtos.hpp"
#include <cstdio>


//flip angles, xes, roller motor, swing turn sides

void testing(Chassis& chassis) {
	const double preTurnHeading = chassis.getPose().theta;
	const double rawBeforeZero  = imu.raw().get_rotation();
	printf("[test] pre-auton heading=%+.2f deg (raw=%+.2f deg) -> zeroing pose now\n",
	       preTurnHeading, rawBeforeZero);

	chassis.setPose(0, 0, 0);
	pros::delay(20);   // ensure at least one fresh odom tick at 0 deg
	const double rawStart = imu.raw().get_rotation();

	chassis.turnToAngle(90, 10000, {.speedCap = 60});

	pros::delay(300);  // let chassis rock and IMU filter settle before final readout
	const double rawEnd   = imu.raw().get_rotation();
	const double rawDelta = rawEnd - rawStart;
	const Pose   endPose  = chassis.getPose();
	const OdomHealth h    = chassis.getOdom().health();
	const MotionResult mr = chassis.lastMotion();

	printf("[test] 90-deg turn result:\n"
	       "       RAW IMU delta = %+.2f deg   (raw %.2f -> %.2f)\n"
	       "       Odom heading  = %+.2f deg   (scalar = %.5f)\n"
	       "       Exit          = %s in %lu ms (remaining error %+.2f deg)\n"
	       "       IMU tilt      = pitch %+.1f deg, roll %+.1f deg | IMU gaps = %lu\n",
	       rawDelta, rawStart, rawEnd,
	       endPose.theta, imu.getScalar(),
	       motionExitName(mr.exit), (unsigned long)mr.elapsedMs, mr.error,
	       imu.raw().get_pitch(), imu.raw().get_roll(), (unsigned long)h.imuGaps);
}