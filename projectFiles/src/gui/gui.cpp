#include "gui/gui.hpp"
#include "liblvgl/lvgl.h"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include <cmath>
#include <cstdio>

namespace gui {

//Logo
static const lv_image_dsc_t* g_logo_dsc = nullptr;
void setLogoImage(const void* img_dsc) { g_logo_dsc = static_cast<const lv_image_dsc_t*>(img_dsc); }
static OdomDebugProvider g_odom_debug_provider = nullptr;
void setOdomDebugProvider(OdomDebugProvider provider) { g_odom_debug_provider = provider; }

static std::vector<AutonRoutine> g_routines = {
    {"Left WP",   []() { printf("Running: Left WP\n"); }},
    {"Right WP",  []() { printf("Running: Right WP\n"); }},
    {"Skills",    []() { printf("Running: Skills\n"); }},
    {"Do Nothing",[]() { printf("Running: Do Nothing\n"); }},
};

static int g_selected = -1;
static std::vector<WatchedMotor> g_motors;
static std::vector<lv_obj_t*> g_auton_btns;
static bool g_locked = false;

int getSelectedAutonIndex() { return g_selected; }
std::string getSelectedAutonName() {
    return (g_selected >= 0 && g_selected < (int)g_routines.size()) ? g_routines[g_selected].name : "NONE SELECTED";
}
void runSelectedAuton() {
    if (g_selected >= 0 && g_selected < (int)g_routines.size()) g_routines[g_selected].run();
}
bool forceSelectAuton(int index) {
    if (index < 0 || index >= (int)g_routines.size()) {
        printf("[gui] forceSelectAuton: no routine at index %d\n", index);
        return false;
    }
    // Only the int is written here; the buttons are restyled from the GUI timer
    // so this never touches LVGL off the daemon task.
    g_selected = index;
    printf("[gui] forced auton: %s\n", g_routines[index].name.c_str());
    return true;
}
bool forceSelectAuton(const std::string& name) {
    for (size_t i = 0; i < g_routines.size(); i++) {
        if (g_routines[i].name == name) return forceSelectAuton((int)i);
    }
    printf("[gui] forceSelectAuton: no routine named \"%s\"\n", name.c_str());
    return false;
}
void setWatchedMotors(const std::vector<WatchedMotor>& motors) { g_motors = motors; }
void setAutonRoutines(std::vector<AutonRoutine> routines) { g_routines = std::move(routines); }

//  styling helpers 
static lv_style_t style_btn_default, style_btn_selected, style_card;

static void init_styles() {
    lv_style_init(&style_btn_default);
    lv_style_set_bg_color(&style_btn_default, lv_color_hex(0x2b2b2b));
    lv_style_set_radius(&style_btn_default, 8);
    lv_style_set_border_width(&style_btn_default, 2);
    lv_style_set_border_color(&style_btn_default, lv_color_hex(0x444444));

    lv_style_init(&style_btn_selected);
    lv_style_set_bg_color(&style_btn_selected, lv_color_hex(0x0072e3));
    lv_style_set_radius(&style_btn_selected, 8);
    lv_style_set_border_width(&style_btn_selected, 2);
    lv_style_set_border_color(&style_btn_selected, lv_color_hex(0x00baff));

    lv_style_init(&style_card);
    lv_style_set_bg_color(&style_card, lv_color_hex(0x1c1c1c));
    lv_style_set_radius(&style_card, 6);
    lv_style_set_pad_all(&style_card, 6);
}

//  Home tab 
static lv_obj_t* lbl_status;
static lv_obj_t* lbl_battery;
static lv_obj_t* lbl_odom;

static void build_home_tab(lv_obj_t* tab) {
    if (g_logo_dsc) {
        lv_obj_t* img = lv_image_create(tab);
        lv_image_set_src(img, g_logo_dsc);
        // No lv_image_set_scale: the asset is now stored at its display size
        // (150x190). It used to be a 299x380 RGB565 bitmap drawn at 50%, which
        // meant 4x the pixels of anything that reached the screen - 227KB of a
        // 239KB hot image - and a rescale of 113,620 px on every redraw.
        lv_obj_align(img, LV_ALIGN_CENTER, -80, 0);
    } else {
        lv_obj_t* placeholder = lv_obj_create(tab);
        lv_obj_add_style(placeholder, &style_card, 0);
        lv_obj_set_size(placeholder, 60, 60);
        lv_obj_align(placeholder, LV_ALIGN_TOP_LEFT, 5, 5);
        lv_obj_t* lbl = lv_label_create(placeholder);
        lv_label_set_text(lbl, "LOGO");
        lv_obj_center(lbl);
    }

    lv_obj_t* team = lv_label_create(tab);
    lv_label_set_text(team, "81Y - Paradox");
    lv_obj_set_style_text_font(team, &lv_font_montserrat_24, 0);
    lv_obj_align(team, LV_ALIGN_TOP_RIGHT, -10, 10);

    lbl_status = lv_label_create(tab);
    lv_label_set_text(lbl_status, "Status: --");
    lv_obj_align(lbl_status, LV_ALIGN_TOP_RIGHT, -10, 45);

    lbl_battery = lv_label_create(tab);
    lv_label_set_text(lbl_battery, "Battery: --%");
    lv_obj_align(lbl_battery, LV_ALIGN_TOP_RIGHT, -10, 70);

    lbl_odom = lv_label_create(tab);
    lv_label_set_text(lbl_odom, "ODOM\nX: -- in\nY: -- in\nH: -- deg\nLift: -- cdeg");
    lv_obj_align(lbl_odom, LV_ALIGN_TOP_RIGHT, -10, 100);
}

//  Autonomous tab 
static int g_styled_selection = -1;  // selection the buttons currently show

static void refresh_auton_btn_styles() {
    for (size_t i = 0; i < g_auton_btns.size(); i++) {
        lv_obj_t* btn = g_auton_btns[i];

        lv_obj_remove_style(btn, &style_btn_default, LV_PART_MAIN);
        lv_obj_remove_style(btn, &style_btn_selected, LV_PART_MAIN);

        lv_obj_add_style(
            btn,
            (int)i == g_selected ? &style_btn_selected : &style_btn_default,
            LV_PART_MAIN
        );
    }
    g_styled_selection = g_selected;
}

static void auton_btn_event_cb(lv_event_t* e) {
    if (g_locked) return;

    g_selected = (int)(intptr_t)lv_event_get_user_data(e);
    refresh_auton_btn_styles();
}

static lv_obj_t* lbl_selected_display;

static void build_auton_tab(lv_obj_t* tab) {
    lv_obj_t* header = lv_label_create(tab);
    lv_label_set_text(header, "Select Autonomous:");
    lv_obj_align(header, LV_ALIGN_TOP_LEFT, 5, 2);

    int x = 5, y = 30, w = 150, h = 45, gap = 10;
    for (size_t i = 0; i < g_routines.size(); i++) {
        lv_obj_t* btn = lv_button_create(tab);
        lv_obj_set_size(btn, w, h);
        lv_obj_set_pos(btn, x + (i % 3) * (w + gap), y + (i / 3) * (h + gap));
        lv_obj_add_style(btn, &style_btn_default, 0);
        lv_obj_add_event_cb(btn, auton_btn_event_cb, LV_EVENT_CLICKED, (void*)(intptr_t)i);

        lv_obj_t* lbl = lv_label_create(btn);
        lv_label_set_text(lbl, g_routines[i].name.c_str());
        lv_obj_center(lbl);

        g_auton_btns.push_back(btn);
    }

    lbl_selected_display = lv_label_create(tab);
    lv_obj_set_style_text_font(lbl_selected_display, &lv_font_montserrat_20, 0);
    lv_obj_align(lbl_selected_display, LV_ALIGN_BOTTOM_LEFT, 5, -8);
    lv_label_set_text(lbl_selected_display, "Selected: NONE - pick one!");
    lv_obj_set_style_text_color(lbl_selected_display, lv_color_hex(0xff5050), 0);
}

//  Motors tab 
static std::vector<lv_obj_t*> g_motor_rows;   // container per motor
static std::vector<lv_obj_t*> g_motor_labels; // text label per motor

static void build_motors_tab(lv_obj_t* tab) {
    int y = 4;
    for (size_t i = 0; i < g_motors.size(); i++) {
        lv_obj_t* row = lv_obj_create(tab);
        lv_obj_add_style(row, &style_card, 0);
        lv_obj_set_size(row, 460, 26);
        lv_obj_set_pos(row, 4, y);
        lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t* lbl = lv_label_create(row);
        lv_label_set_text(lbl, "--");
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 4, 0);

        g_motor_rows.push_back(row);
        g_motor_labels.push_back(lbl);
        y += 30;
    }
    if (g_motors.empty()) {
        lv_obj_t* lbl = lv_label_create(tab);
        lv_label_set_text(lbl, "No motors registered.\nCall gui::setWatchedMotors() before gui::init().");
    }
}



// Color thresholds - VEX motors start throttling around 55C and the
// cartridge/motor is generally considered "hot" near the 60-65C mark.
static lv_color_t temp_color(double c) {
    if (c >= 55) return lv_color_hex(0xff3b30);   // red - hotswap now
    if (c >= 45) return lv_color_hex(0xffcc00);   // yellow - watch it
    return lv_color_hex(0x30d158);                // green - fine
}

//  telemetry refresh
//
// Runs as an lv_timer, NOT a pros::Task. LVGL 9 is built here with
// LV_USE_OS == LV_OS_NONE (no lv_conf.h override), so it has no internal
// locking and lv_lock()/lv_unlock() do not exist. PROS's liblvgl daemon calls
// lv_timer_handler() on its own task, so touching lv_* from a separate PROS
// task races that daemon on LVGL's object and invalidation state - which shows
// up as the readouts freezing or the display stalling. lv_timer callbacks are
// dispatched *by* lv_timer_handler, i.e. on the daemon task itself, so there is
// no cross-task LVGL access at all.
static void telemetry_timer_cb(lv_timer_t*) {
    // battery + connection status
    char buf[32];
    snprintf(buf, sizeof(buf), "Battery: %d%%", (int)pros::battery::get_capacity());
    lv_label_set_text(lbl_battery, buf);

    const char* status = pros::competition::is_disabled()   ? "Status: Disabled"
                          : pros::competition::is_autonomous() ? "Status: Autonomous"
                                                                 : "Status: Driver Control";
    lv_label_set_text(lbl_status, status);

    if (g_odom_debug_provider && lbl_odom) {
        const OdomDebugData pose = g_odom_debug_provider();
        char lift_text[24];
        if (std::isfinite(pose.lift)) snprintf(lift_text, sizeof(lift_text), "%.0f cdeg", pose.lift);
        else                          snprintf(lift_text, sizeof(lift_text), "DISCONNECTED");
        // First line is odometry health: heading source, IMU dropouts (g),
        // IMU re-zeroes (f) and motions that timed out (t). Red = a fault.
        char odom_text[160];
        snprintf(odom_text, sizeof(odom_text),
                 "HDG %s g%u f%u t%u\nX: %.2f in\nY: %.2f in\nH: %.2f deg\nLift: %s",
                 pose.headingSource, pose.imuGaps, pose.imuFixes, pose.timeouts,
                 pose.x, pose.y, pose.heading, lift_text);
        lv_label_set_text(lbl_odom, odom_text);
        lv_obj_set_style_text_color(lbl_odom, pose.fault ? lv_color_hex(0xff3b30) : lv_color_white(), 0);
    }

    // once the field/competition switch flips out of disabled the FIRST
    // time, lock the auton selector so nobody can bump it mid-match
    // Selectable whenever the robot is disabled; locked only while enabled.
    g_locked = !pros::competition::is_disabled();

    // picks up selections made by forceSelectAuton()
    if (g_selected != g_styled_selection) refresh_auton_btn_styles();

    // update selected-auton readout
    char sel[48];
    snprintf(sel, sizeof(sel), "Selected: %s%s", getSelectedAutonName().c_str(), g_locked ? " (LOCKED)" : "");
    lv_label_set_text(lbl_selected_display, sel);
    lv_obj_set_style_text_color(lbl_selected_display, g_selected >= 0 ? lv_color_hex(0x30d158) : lv_color_hex(0xff5050), 0);

    // update each watched motor row
    for (size_t i = 0; i < g_motors.size(); i++) {
        pros::Motor* m = g_motors[i].motor;
        double temp = m->get_temperature();
        double cur = m->get_current_draw() / 1000.0;  // mA -> A
        bool connected = m->is_installed();

        char line[64];
        if (!connected) {
            snprintf(line, sizeof(line), "%-10s DISCONNECTED", g_motors[i].label.c_str());
            lv_obj_set_style_text_color(g_motor_labels[i], lv_color_hex(0xff3b30), 0);
        } else {
            snprintf(line, sizeof(line), "%-10s %5.1fC   %4.1fA", g_motors[i].label.c_str(), temp, cur);
            lv_obj_set_style_text_color(g_motor_labels[i], lv_color_white(), 0);
            lv_obj_set_style_bg_color(g_motor_rows[i], temp_color(temp), 0);
            lv_obj_set_style_bg_opa(g_motor_rows[i], LV_OPA_30, 0);
        }
        lv_label_set_text(g_motor_labels[i], line);
    }
}

// initialization
void init() {
    init_styles();

    lv_obj_t* tabview = lv_tabview_create(lv_screen_active());
    lv_tabview_set_tab_bar_position(tabview, LV_DIR_TOP);
    lv_tabview_set_tab_bar_size(tabview, 40);

    lv_obj_t* tab_home   = lv_tabview_add_tab(tabview, "Home");
    lv_obj_t* tab_auton  = lv_tabview_add_tab(tabview, "Autonomous");
    lv_obj_t* tab_motors = lv_tabview_add_tab(tabview, "Motors");

    // Keep each page fixed; switch pages only by tapping the tab names.
    lv_obj_t* content = lv_tabview_get_content(tabview);
    lv_obj_remove_flag(content, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(content, LV_DIR_NONE);

    lv_obj_remove_flag(tab_home, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(tab_auton, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(tab_motors, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_set_scrollbar_mode(tab_home, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollbar_mode(tab_auton, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scrollbar_mode(tab_motors, LV_SCROLLBAR_MODE_OFF);

    build_home_tab(tab_home);
    build_auton_tab(tab_auton);
    build_motors_tab(tab_motors);

    lv_timer_create(telemetry_timer_cb, 50, nullptr);
}

}  // namespace gui
