#pragma once
#include "pros/motors.hpp"
#include <string>
#include <vector>
#include <functional>


namespace gui {

//  name` shows on the button
// `run` is the function that gets called if this routine is selected.
struct AutonRoutine {
    std::string name;
    std::function<void()> run;
};

void runSelectedAuton();
void setAutonRoutines(std::vector<AutonRoutine> routines);

// Returns the index of the currently selected auton (-1 if none picked yet).
int getSelectedAutonIndex();
std::string getSelectedAutonName();

// Debug: select an auton from code, ignoring the touchscreen and the
// competition lock. Safe to call before or after gui::init(); the button
// highlight catches up on the next GUI refresh. Returns false (and leaves the
// selection alone) if the index/name doesn't match a routine.
bool forceSelectAuton(int index);
bool forceSelectAuton(const std::string& name);

// A motor to display on the "Motors" tab, with a label.
struct WatchedMotor {
    std::string label;      // e.g. "L Front"
    pros::Motor* motor;     // pointer to your existing motor object
};

// Call once, before gui::init(), to tell the GUI which motors to monitor.
void setWatchedMotors(const std::vector<WatchedMotor>& motors);

void setLogoImage(const void* img_dsc);

// Supplies the Home tab with the robot's current field pose without making the
// GUI depend directly on the odometry implementation.
struct OdomDebugData {
    double x;
    double y;
    double heading;
    double lift;      // lift rotation sensor, centidegrees (NAN if unplugged)

    // Odometry health, shown as the first line of the readout. `fault` true
    // turns the readout red. Defaults = healthy, so a provider that does not
    // fill these in shows nothing alarming.
    const char* headingSource = "IMU";   // "IMU", "WHEELS", "LOST", "IMU DRIFT"
    bool fault = false;
    unsigned imuGaps = 0;          // times the IMU went unreadable
    unsigned imuFixes = 0;         // times it came back / jumped and was re-zeroed
    unsigned timeouts = 0;         // motions that ended on timeout since the last reset
};

using OdomDebugProvider = OdomDebugData (*)();
void setOdomDebugProvider(OdomDebugProvider provider);

void init();

}  // namespace gui
