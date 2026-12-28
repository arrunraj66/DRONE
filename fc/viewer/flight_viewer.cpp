// flight_viewer: the drone is flown by the REAL flight code (Flight), running in lockstep with the simulator.
// You hold keys like a stick; the attitude loop, rate loop and mixer do the rest.
#include <GLFW/glfw3.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>
#include "baro_height.h"
#include "camera.h"
#include "draw.h"
#include "flight.h"
#include "lockstep.h"
#include "mag_heading.h"
#include "drone_draw.h"
#include "menu.h"
#include "gui.h"
#include "vehicle_panel.h"
#include "plots.h"
#include "flight_panel.h"
#include "safety.h"
#include "palette.h"
#include "script.h"
#include "hud.h"
#include "neon.h"
#include "geo.h"
#include "hd_scene.h"
#include "world_draw.h"
#include "world_panel.h"
#include "world_page.h"
#include "pid_page.h"
#include "code_page.h"
#include "score_page.h"
#include "kalman_page.h"
#include "props_draw.h"
#include "props_panel.h"
#include "pages.h"
#include "rail.h"
#include "subtabs.h"
#include "drone_pages.h"
#include "build_page.h"
#include "lab_page.h"
#include "play.h"
#include "hitl_page.h"
#include "sim_bar.h"
#ifdef HAVE_MAVLINK
#include "mav_vehicle.h"
#include "param_table.h"
#include "sim_extras.h"
#include "udp_transport.h"
#endif
#include "vehicle_knobs.h"

#ifndef CFG_PATH
#define CFG_PATH "../config/vehicle.cfg"
#endif
#ifndef SIM_CFG_PATH
#define SIM_CFG_PATH "../config/sim_sensors.cfg"
#endif

// the metal field to come back to when it was zero: the file's own, or 1 uT along x if the file has none
static Vec3 metal_scale_start(const MagParams& file) {
    return (file.hard_iron_ut.x != 0 || file.hard_iron_ut.y != 0 || file.hard_iron_ut.z != 0) ? file.hard_iron_ut : Vec3{1, 0, 0};
}

static Keys read_keys(GLFWwindow* win) {           // camera keys
    auto down = [&](int key) { return glfwGetKey(win, key) == GLFW_PRESS; };
    Keys k;
    k.forward = down(GLFW_KEY_W);   k.back = down(GLFW_KEY_S);
    k.left = down(GLFW_KEY_A);      k.right = down(GLFW_KEY_D);
    k.up = down(GLFW_KEY_R);        k.down = down(GLFW_KEY_F);
    k.turn_left = down(GLFW_KEY_LEFT);  k.turn_right = down(GLFW_KEY_RIGHT);
    k.look_up = down(GLFW_KEY_UP);      k.look_down = down(GLFW_KEY_DOWN);
    return k;
}

int main(int argc, char** argv) {
    Cfg cfg(argc > 1 ? argv[1] : CFG_PATH);         // stops with a clear message if the file is missing
    QuadParams qp = QuadParams::from_cfg(cfg);
    Params fp;  fp.hover_throttle = hover_throttle(cfg);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
    fp.est.tilt_gain = 0;  fp.est.bias_gain = 0;    // gyro-only estimator for now (see the notes: the normal one is fooled in tilted flight)
#ifdef HAVE_MAVLINK
    params_load(fp, FLIGHT_PARAMS_PATH);            // numbers saved from the ground station
#endif

    fp.idle_until_takeoff = true;  fp.takeoff_climb = 0.5;    // m/s, gentle
    const double R2D = 180.0 / 3.14159265358979;
    Cfg sim_cfg(SIM_CFG_PATH);
    RunSetup rs = RunSetup::from_cfgs(cfg, sim_cfg);
    fp.mag_mount = rs.mag_mount;                    // compass: the same mount and calibration the flight code reads from vehicle.cfg
    SensorParams imu_cfg = rs.sensors;              // the IMU numbers of your files: used only while the menu line IMU / IN FLIGHT is ON
    double imu_on = 0;                              // 0 = the drone flies with perfect IMU numbers (the default: the estimator is gyro-only)
    rs.sensors = SensorParams{};                    // the viewer flies with perfect sensors for now (gyro-only estimator)
    const double LOOP = 1.0 / rs.loop_hz;           // one flight tick (2.5 ms at 400 Hz)
    const double STICK = 15.0 / R2D;                // a held roll or pitch key asks for 15 degrees

    // The barometer panel (bottom left): what the simulated chip says, turned into a height by the flight-side reader.
    // The drone starts 3 m up and the reader learns "height 0" from its first readings, so both lines are metres relative to the start.
    // Keys 1/2 noise, 3/4 wander, 5/6 delay, 9 = your file's numbers, 7 prints them, 8 hides the panel. A change restarts the run.
    // (The flight code does not use the barometer yet: this shows what it WOULD read.)
    const BaroParams baro_from_file = rs.baro;
    const double baro_slope = atmosphere::pressure_at(0, rs.baro.ground_pa) - atmosphere::pressure_at(1, rs.baro.ground_pa);   // Pa per metre
    const double START_HEIGHT = 3.0;
    fp.hover_throttle = hover_throttle(qp, START_HEIGHT);   // the air 3 m up is a touch thinner than at sea level
    struct BaroPt { float t, truth, reading; };
    std::vector<BaroPt> baro_pts;
    BaroHeight baro_reader;
    uint64_t baro_last_t = 0;
    bool show_baro = true;
    auto baro_up   = [](double& v, double floor_value) { v = v <= 0 ? floor_value : v * 1.5; };
    auto baro_down = [](double& v, double floor_value) { v /= 1.5; if (v < floor_value) v = 0; };

    // The compass panel (bottom middle): the heading error of the simulated compass, two ways on the SAME readings:
    // red = without calibration (the offset lines of vehicle.cfg), green = with a perfect calibration (offset = the metal field of the drone).
    // Hold O or U to turn the drone: the red error swings once per turn. Keys: N/B noise up/down, T/Y metal field stronger/weaker,
    // G back to your file's numbers, H prints them, E hides the panel. A change restarts the run.
    const MagParams mag_from_file = rs.mag;
    const double RAD2DEG = 180.0 / 3.14159265358979;
    struct MagPt { float t, err_raw, err_cal; };
    std::vector<MagPt> mag_pts;
    MagHeading mag_raw(rs.mag_mount), mag_cal(rs.mag_mount);
    uint64_t mag_last_t = 0;
    bool show_mag = true;
    auto wrap_pi = [](double a) { const double PI = 3.14159265358979; while (a > PI) a -= 2 * PI;  while (a < -PI) a += 2 * PI;  return a; };
    auto metal_strength = [&]() { return std::sqrt(rs.mag.hard_iron_ut.x * rs.mag.hard_iron_ut.x + rs.mag.hard_iron_ut.y * rs.mag.hard_iron_ut.y + rs.mag.hard_iron_ut.z * rs.mag.hard_iron_ut.z); };
    auto metal_scale = [&](double k) {
        if (k > 1 && metal_strength() == 0) rs.mag.hard_iron_ut = metal_scale_start(mag_from_file);
        else rs.mag.hard_iron_ut = rs.mag.hard_iron_ut * k;
        if (metal_strength() < 0.1) rs.mag.hard_iron_ut = Vec3{0, 0, 0};
    };

    if (!glfwInit()) { std::fprintf(stderr, "cannot start GLFW\n"); return 1; }
    int win_w = 1280, win_h = 800;
    if (const char* sz = std::getenv("VIEWER_SIZE")) { int a = 0, b = 0;  if (std::sscanf(sz, "%dx%d", &a, &b) == 2 && a >= 1200 && b >= 720) { win_w = a;  win_h = b; } }     // test helper: VIEWER_SIZE=1200x720
    GLFWwindow* win = glfwCreateWindow(win_w, win_h, "DRONE//CUBE flight viewer", nullptr, nullptr);
    if (!win) { std::fprintf(stderr, "cannot open window\n"); glfwTerminate(); return 1; }
    glfwSetWindowSizeLimits(win, 1200, 720, GLFW_DONT_CARE, GLFW_DONT_CARE);       // smaller than this the panels would overlap
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    glEnable(GL_DEPTH_TEST);
    gui::init(win);                                 // the new panels (Dear ImGui)
    gui::plots_init();                              // and the graphs (ImPlot)
    gui::plots_theme();
    gui::settings_load();                           // the look you chose last time (accent, opacity ...)
    gui::restyle();

    Camera cam;  cam.pitch = -8;
    bool follow = true;                             // C toggles: camera follows the drone, or you fly the camera yourself

    std::unique_ptr<HalSim> hal;                    // the pretend world
    std::unique_ptr<Flight> flight;                 // the flight code
    double sim_time = 0, accumulator = 0, yaw_target = 0;
    WindParams weather;                             // the day's wind. Not part of the drone, so it is not in vehicle.cfg
    auto steady_wind = [](const WindParams& w) {    // the steady part alone, so the panel can show the gust on its own
        const double r = w.from_deg * 3.14159265358979 / 180.0;
        return Vec3{-w.speed_mps * std::cos(r), -w.speed_mps * std::sin(r), 0};
    };
    double cam_dist = 1.4;                          // how far behind the drone the camera sits; grows with the arm
    bool on_ground = false;        // the feet are touching
    bool frozen = false;           // only for a drone with NO feet: stop it sinking for ever
    bool was_touching = false;
#ifdef HAVE_MAVLINK
    UdpTransport mav_wire(14540, "127.0.0.1", 14550);       // the ground station listens on 14550
    MavVehicle mav(mav_wire, 1, FLIGHT_PARAMS_PATH);
    geo::Origin mav_home;  mav_home.lat_deg = sim_cfg.num("gps.origin_lat_deg");  mav_home.lon_deg = sim_cfg.num("gps.origin_lon_deg");
    mav_home.alt_m = sim_cfg.num("gps.origin_alt_m");
#endif
    // The world (piece 48): buildings, trees, wind columns, pads, no-fly circles and the weather of the day. It is read from world.cfg
    // next to vehicle.cfg; without that file the built-in demo town is used. The solid parts go to the simulator at every restart.
    World world;
    gui::WorldEditUi wed;                                   // the EDITOR tab: tool, selection, map camera
    std::string world_path;                                 // where Save writes the world
    {   std::string p = argc > 1 ? argv[1] : CFG_PATH;  const size_t sl = p.find_last_of('/');
        world_path = (sl == std::string::npos ? std::string() : p.substr(0, sl + 1)) + "world.cfg";  }
    {   std::string wpath = argc > 1 ? argv[1] : CFG_PATH;
        const size_t slash = wpath.find_last_of('/');
        wpath = (slash == std::string::npos ? std::string() : wpath.substr(0, slash + 1)) + "world.cfg";
        try { world = World::load(wpath);  std::printf("world: %s (%zu buildings, %zu trees and pillars, %zu wind columns)\n", wpath.c_str(), world.solid.boxes.size(), world.solid.cyls.size(), world.solid.zones.size()); }
        catch (const std::exception& e) { std::fprintf(stderr, "%s\nusing the built-in demo town instead\n", e.what());  world = World::demo(); }
    }
    // Real streets and buildings, if tools/fetch_osm.py has made scenery.txt next to world.cfg. Solid for the drone, never saved into world.cfg.
    const Scenery scenery = Scenery::load(world_path.substr(0, world_path.size() - 9) + "scenery.txt");
    if (!scenery.error.empty()) std::fprintf(stderr, "%s\n", scenery.error.c_str());
    if (!scenery.empty()) {
        const int boxes = add_solids(scenery, world);
        std::printf("scenery: %zu buildings (%d solid boxes), %zu roads, %zu trees. Map data (c) OpenStreetMap contributors\n", scenery.houses.size(), boxes, scenery.roads.size(), scenery.trees.size());
    }
    gui::WorldUi wui;  wui.time = (float)world.time_h;  wui.fog = (float)world.fog;  wui.rain = (float)world.rain;
    geo::Origin arena_origin;  arena_origin.lat_deg = sim_cfg.num("gps.origin_lat_deg");  arena_origin.lon_deg = sim_cfg.num("gps.origin_lon_deg");  arena_origin.alt_m = sim_cfg.num("gps.origin_alt_m");
    bool was_hit = false;
    // Movable objects (piece 49): cubes, cylinders, poles, pads, a rover you drive. Saved in props.cfg next to vehicle.cfg.
    std::vector<Prop> props;
    gui::PropsUi pui;
    std::string props_path;
    {   std::string pp = argc > 1 ? argv[1] : CFG_PATH;
        const size_t sl = pp.find_last_of('/');
        props_path = (sl == std::string::npos ? std::string() : pp.substr(0, sl + 1)) + "props.cfg";
        try { if (props_load(props_path, &props)) std::printf("props: %s (%zu objects)\n", props_path.c_str(), props.size()); }
        catch (const std::exception& e) { std::fprintf(stderr, "%s\nstarting with no props\n", e.what()); }
    }

    payload::Rig prig;  payload::Drop pdrop;  double pcda = 0.02;      // package drop (piece 61b): the load on its hook, the load falling, its drag area
    usercode::Editor uced(REPO_DIR, std::string(REPO_DIR) + "/user");      // your typed loops (piece 64d)
    uced.load_all();
    gui::HitlUi hitlui;                              // the board in the loop
    gui::SimBar simbar;                              // pause, step, speed, reset
    bool z_wait = false;                            // Z was used to take off: let go before it counts as throttle
    auto restart = [&]() {                          // new world, new flight code, drone waiting on the ground, motors off
        rs.sensors = imu_on > 0.5 ? imu_cfg : SensorParams{};
        hal = std::make_unique<HalSim>(qp, rs);
        hal->enable_gps(GpsParams::from_cfg(sim_cfg), gps_rate_from_cfg(cfg), rs.seed);     // a GPS receiver (finds its fix after a few seconds)
        hal->sim().wind = weather;                  // a restart keeps the weather you set
        hal->sim().obstacles = wui.on ? world.solid : Obstacles{};    // the town is solid (piece 48)
        hal->sim().set_motor_speed_to(fp.hover_throttle);  hal->sim().s.pos = {0, 0, -3.0};
        MotorCommand m;  for (auto& u : m.u) u = fp.hover_throttle;  hal->write_motors(m);
        flight = std::make_unique<Flight>(fp);
        flight->set_user_hooks(uced.hooks<Flight::UserHooks>());       // typed code stays in after a restart
        prig.reload();  pdrop = payload::Drop();                                  // the load is back on its hook
        if (qp.leg_drop_m > 0) {                    // on its feet, squashed by its own weight, motors still
            hal->sim().set_motor_speed_to(0);  hal->sim().s.pos = {0, 0, -(qp.leg_drop_m - qp.mass * 9.80665 / (4 * qp.ground_k))};
            hal->write_motors(MotorCommand{});  flight->disarm();
        }                                           // (a drone with no feet still starts in the air)
        sim_time = 0;  accumulator = 0;  yaw_target = 0;  on_ground = false;  frozen = false;  was_touching = false;
        baro_reader = BaroHeight();  baro_pts.clear();  baro_last_t = 0;
        {   MagMount cal = rs.mag_mount;  cal.offset = rs.mag.hard_iron_ut;                      // a perfect calibration
            mag_raw = MagHeading(rs.mag_mount);  mag_cal = MagHeading(cal);  mag_pts.clear();  mag_last_t = 0; }
    };
    restart();

    // The sensor menu (top left): TAB picks the sensor, [ and ] pick the line (Page Up / Page Down too), - and = change the number
    // (also the keypad), Backspace goes back to the number of your file, Enter prints all numbers, F1 hides the menu.
    // Every change restarts the run. A line shown in green differs from your files. Nothing is written to your files.
    Menu menu;
    menu.visible = false;                           // the old pixel menu is replaced by the pages; F1 still brings it back
    menu.add("BARO", "NOISE",   "baro.noise_pa",            "PA",     &rs.baro.noise_pa,            false, 0, 0.1, 0);
    menu.add("BARO", "WANDER",  "baro.drift_pa_per_sqrt_s", "PA/RT S", &rs.baro.drift_pa_per_sqrt_s, false, 0, 0.05, 0);
    menu.add("BARO", "DELAY",   "baro.delay_s",             "S",      &rs.baro.delay_s,             false, 0, 0.005, 1.0);
    menu.add("COMPASS", "NOISE",   "mag.noise_ut",            "UT",  &rs.mag.noise_ut,            false, 0, 0.05, 0);
    menu.add("COMPASS", "METAL X", "mag.hard_iron_x_ut",      "UT",  &rs.mag.hard_iron_ut.x,      true, 0.5, 0, 50);
    menu.add("COMPASS", "METAL Y", "mag.hard_iron_y_ut",      "UT",  &rs.mag.hard_iron_ut.y,      true, 0.5, 0, 50);
    menu.add("COMPASS", "METAL Z", "mag.hard_iron_z_ut",      "UT",  &rs.mag.hard_iron_ut.z,      true, 0.5, 0, 50);
    menu.add("COMPASS", "DECLINATION", "mag.declination_deg", "DEG", &rs.mag.declination_deg,     true, 1.0, 0, 90);
    menu.add("IMU", "IN FLIGHT",   "",                        "",     &imu_on,                      false, 0, 0, 0, true);
    menu.add("IMU", "GYRO NOISE",  "imu.gyro_noise_rads",     "RAD/S", &imu_cfg.gyro_noise,        false, 0, 0.0001, 0);
    menu.add("IMU", "ACCEL NOISE", "imu.accel_noise_ms2",     "M/S2", &imu_cfg.accel_noise,        false, 0, 0.001, 0);
    menu.add("IMU", "GYRO BIAS",   "imu.gyro_bias_sigma_rads", "RAD/S", &imu_cfg.gyro_bias_sigma,  false, 0, 0.0005, 0);
    menu.add("IMU", "ACCEL BIAS",  "imu.accel_bias_sigma_ms2", "M/S2", &imu_cfg.accel_bias_sigma,  false, 0, 0.005, 0);

    // The look of the drone: V (or the LOOK lines of the menu) picks the model, P the colours. The models are only a picture.
    double look_model = dm::CUBE_HD, look_theme = 0;       // the PX4 Vision look (falls back to the camera drone if its files are missing: run tools/get_assets.sh)
    bool show_hud = true, neon_scene = false;                // F2 hides the head-up display, F3 switches between the neon scene and the daylight scene
    int hud_mode = 0;                                       // F2: 0 = auto (shows when you start flying), 1 = always, 2 = never
    bool hud_woken = false;                                 // auto mode: set when you fly, cleared by a restart
    gui::LabUi labui;                                       // the LAB tab (piece L3)
    gui::PlayUi play;                                       // gates, failures, hills, replay, sensors, scene list
    play.load(world_path, arena_origin);
    int sub_vehicle = 0, sub_sensors = 0;                   // the tab that is open inside the VEHICLE and the SENSORS page
    int sub_world = 0;                                      // the tab that is open inside the WORLD page
    gui::ScoreUi sui;                                       // the SCORE tab: last results
    gui::CodeUi cui;                                        // the CODE tab: which loop, cursor
    gui::KalUi kal;                                         // the KALMAN page: truth against the estimates
    gui::PidUi pid;                                         // the PID page: step test, graphs, tab
    if (std::getenv("VIEWER_DAY")) neon_scene = false;     // test helper: start in the daylight scene
    gui::Pager pager;                                       // the pages of the new interface (FLIGHT, VEHICLE, SENSORS, HELP)
    dm::Rig rig{};
    for (int i = 0; i < 4; ++i) { rig.mx[i] = qp.x[i];  rig.my[i] = qp.y[i];  rig.spin[i] = qp.spin[i];  rig.w[i] = 0;  rig.angle[i] = 0; }
    menu.add_choice("LOOK", "MODEL",   &look_model, dm::MODEL_NAMES, dm::N_MODELS);
    menu.add_choice("LOOK", "COLOURS", &look_theme, dm::THEME_NAMES, dm::N_THEMES);
    double prop_clock = glfwGetTime();

    // The vehicle (menu tab VEHICLE): arm length, weight, fan speed, thrust and drag. Each change rebuilds the simulator numbers,
    // the flight side's hover throttle and mixer, redraws the drone at the new size, and restarts the run. Nothing is written to your files
    // (Enter prints the lines; for arm and weight use frame_calc --apply, it works out the inertia too).
    const QuadParams qp_file = qp;
    const VehicleKnobs knobs_file = knobs_from(qp_file, cfg);
    VehicleKnobs knobs = knobs_file, knobs_prev = knobs_file;
    gui::DroneUi dui;                               // the SELECT and DESIGN tabs: named drones, built in and from config/drones/*.drone (piece 51)
    {   std::string cp = argc > 1 ? argv[1] : CFG_PATH;
        const size_t sl = cp.find_last_of('/');
        dui.folder = (sl == std::string::npos ? std::string() : cp.substr(0, sl + 1)) + "drones";
        gui::drones_reload(dui, knobs_file);
    }
    gui::BuildUi bui;                               // the BUILD tab: parts from config/parts, a build, FLY THIS (piece 60b)
    {   std::string cp = argc > 1 ? argv[1] : CFG_PATH;
        const size_t sl = cp.find_last_of('/');
        gui::build_init(bui, sl == std::string::npos ? std::string() : cp.substr(0, sl + 1));
    }
    menu.add("VEHICLE", "ARM",         "",                     "M",    &knobs.arm_m,         true, 0.01,  0, 1.0);
    menu.add("VEHICLE", "WEIGHT",      "body.mass_kg",         "KG",   &knobs.mass_kg,       true, 0.1,   0, 20);
    menu.add("VEHICLE", "MAX RPM",     "motor.max_rpm",        "RPM",  &knobs.max_rpm,       true, 500,   0, 60000);
    menu.add("VEHICLE", "MAX THRUST",  "motor.max_thrust_n",   "N",    &knobs.max_thrust_n,  true, 1.0,   0, 200);
    menu.add("VEHICLE", "BODY DRAG",   "drag.body_cda_m2",     "M2",   &knobs.drag_body_cda, true, 0.01,  0, 1.0);
    menu.add("VEHICLE", "ROTOR DRAG",  "drag.rotor_n_per_ms",  "N/M/S", &knobs.drag_rotor,   true, 0.05,  0, 3.0);
    menu.add("VEHICLE", "TURN DRAG",   "drag.rot_nms_per_rad", "NMS/RAD", &knobs.drag_rot,   true, 0.002, 0, 0.1);
    auto apply_vehicle = [&](const double* changed, bool say) {
        knobs.sanitize();
        if (changed == &knobs.max_rpm && knobs_prev.max_rpm > 0)                 // a faster fan on the same propeller pushes with rpm squared
            knobs.max_thrust_n *= (knobs.max_rpm / knobs_prev.max_rpm) * (knobs.max_rpm / knobs_prev.max_rpm);
        try { qp = params_from(knobs, qp_file, knobs_file); }
        catch (const std::exception& e) { std::fprintf(stderr, "vehicle change refused: %s\n", e.what());  knobs = knobs_prev;  gui::toast(std::string("Vehicle change refused: ") + e.what(), gui::Level::Error);  return; }
        knobs_prev = knobs;
        fp.hover_throttle = hover_throttle(qp, START_HEIGHT);  fp.mixer = make_mixer(qp.x, qp.y, qp.spin);
        cam_dist = 1.4 * std::max(0.5, knobs.arm_m / knobs_file.arm_m);   // a bigger drone is looked at from further away
        for (int i = 0; i < 4; ++i) { rig.mx[i] = qp.x[i];  rig.my[i] = qp.y[i];  rig.spin[i] = qp.spin[i]; }
        const double tw = 4 * knobs.max_thrust_n / (knobs.mass_kg * 9.80665);
        if (say) std::printf("vehicle: arm %.3f m, weight %.3f kg, %.0f rpm, %.2f N per motor  ->  thrust/weight %.2f, hover throttle %.3f%s\n",
                    knobs.arm_m, knobs.mass_kg, knobs.max_rpm, knobs.max_thrust_n, tw, fp.hover_throttle, tw < 1 ? "   CANNOT LIFT OFF" : "");
    };

    auto do_drop = [&]() {                          // let the load go (key F9 or the DROP NOW button)
        if (prig.payload_kg <= 0) { std::printf("drop: no load fitted. Set a payload in the BUILD tab and press FLY THIS BUILD\n");  return; }
        if (std::fabs(prig.bare_kg + prig.payload_kg - knobs.mass_kg) > 1e-6) { std::printf("drop: the weight was changed after FLY THIS BUILD. Press FLY THIS BUILD again\n");  return; }
        if (!prig.held) { std::printf("drop: the load is already gone (Space restarts)\n");  return; }
        const QuadState& q0 = hal->sim().s;
        const Vec3 off = rotate(q0.q, Vec3{prig.off_forward_m, prig.off_right_m, 0.05}), at = q0.pos + off, wnd = hal->sim().wind_now();
        const double h = -at.z;
        if (h <= 0.05) { std::printf("drop: the drone is on the ground, nothing to let fall\n");  return; }
        prig.release();  hal->sim().set_mass(prig.mass_kg());
        pdrop.start(at.x, at.y, h, q0.vel.x, q0.vel.y, q0.vel.z, prig.payload_kg, pcda);
        const payload::Fall f = payload::fall(h, q0.vel.x, q0.vel.y, q0.vel.z, wnd.x, wnd.y, prig.payload_kg, pcda);
        pdrop.pred_ok = f.ok;  pdrop.pred_n = at.x + f.north_m;  pdrop.pred_e = at.y + f.east_m;
        std::printf("drop: %.0f g let go at %.1f m, ground speed %.1f m/s. Predicted: %.1f s, lands at north %.1f east %.1f. The drone is now %.3f kg. The stick still holds the old hover throttle, so it climbs until you press X (like any aircraft with no altitude hold)\n",
                    prig.payload_kg * 1000, h, std::hypot(q0.vel.x, q0.vel.y), f.time_s, pdrop.pred_n, pdrop.pred_e, prig.mass_kg());
    };

    bool was_down[GLFW_KEY_LAST + 1] = {};
    auto pressed_once = [&](int key) {              // true only on the frame the key goes down
        bool now_down = !ImGui::GetIO().WantTextInput && glfwGetKey(win, key) == GLFW_PRESS;   // not while a number is being typed into a panel
        bool fire = now_down && !was_down[key];
        was_down[key] = now_down;
        return fire;
    };
    auto held = [&](int key) { return !ImGui::GetIO().WantTextInput && glfwGetKey(win, key) == GLFW_PRESS; };

    auto toggle_fullscreen = [&win] {                  // F11
        static int sx = 0, sy = 0, sw = 1280, sh = 800;
        if (glfwGetWindowMonitor(win)) { glfwSetWindowMonitor(win, nullptr, sx, sy, sw, sh, 0);  return; }
        glfwGetWindowPos(win, &sx, &sy);  glfwGetWindowSize(win, &sw, &sh);
        GLFWmonitor* m = glfwGetPrimaryMonitor();
        const GLFWvidmode* vm = m ? glfwGetVideoMode(m) : nullptr;
        if (vm) glfwSetWindowMonitor(win, m, 0, 0, vm->width, vm->height, vm->refreshRate);
    };
    // The command palette (Ctrl+K): everything that can be done, by name.
    gui::Palette palette;
    std::vector<gui::Command> commands;
    {
        using gui::Command;
        const char* const page_hint[8] = {"", "", "", "", "", "", "", ""};
        (void)page_hint;
        for (int i = 0; i < gui::N_PAGES; ++i) {
            const int pg = gui::RAIL_ORDER[i];
            commands.push_back({std::string("Go to ") + gui::page_name(pg), pg < 4 ? "F" + std::to_string(5 + pg) : "", [&pager, pg] { pager.go(pg); }, {}});
        }
        commands.push_back({"Restart the flight", "Space", [&] { restart();  gui::toast("Flight restarted", gui::Level::Info); }, {}});
        commands.push_back({"Pause or resume the simulation", "", [&] { simbar.clock.paused = !simbar.clock.paused; }, {}});
        commands.push_back({"Normal speed (1x)", "", [&] { simbar.clock.speed = 1; }, {}});
        commands.push_back({"Arm", "Z", [&] { gui::try_arm(*flight); }, [&] { return !flight->armed(); }});
        commands.push_back({"Disarm", "", [&] { flight->disarm(); }, [&] { return flight->armed(); }});
        commands.push_back({"Take off", "Z, Z", [&] { flight->takeoff_to(START_HEIGHT); }, [&] { return flight->armed(); }});
        commands.push_back({"Hold height", "", [&] { flight->hold_height(START_HEIGHT); }, [&] { return flight->armed(); }});
        commands.push_back({"Land", "", [&] { flight->land(); }, [&] { return flight->armed(); }});
        commands.push_back({"Return home", "", [&] { if (!flight->return_home()) gui::toast("Cannot return home yet (no GPS fix)", gui::Level::Warn); }, [&] { return flight->armed(); }});
        commands.push_back({"Toggle bench mode (arm without checks)", "", [&] { gui::safety().bench = !gui::safety().bench;  gui::toast(gui::safety().bench ? "Bench mode on: arming is not blocked" : "Bench mode off", gui::Level::Warn); }, {}});
        commands.push_back({"Toggle simulated link loss", "", [&] { gui::safety().link_lost = !gui::safety().link_lost; }, {}});
        commands.push_back({"Toggle fullscreen", "F11", toggle_fullscreen, {}});
        commands.push_back({"Toggle heads-up display", "", [&] { show_hud = !show_hud; }, {}});
        commands.push_back({"Toggle animations", "", [&] { gui::settings().motion = !gui::settings().motion;  gui::settings_save(); }, {}});
        int na = 0;
        const gui::Accent* ac = gui::accents(na);
        for (int i = 0; i < na; ++i)
            commands.push_back({std::string("Accent colour: ") + ac[i].name, "", [i] { gui::settings().accent = i;  gui::restyle();  gui::settings_save(); }, {}});
        commands.push_back({"Quit", "Esc", [&win] { glfwSetWindowShouldClose(win, GLFW_TRUE); }, {}});
    }

    gui::Script script;                              // VIEWER_SCRIPT=file: scripted input for tests (see script.h)
    if (const char* sp = std::getenv("VIEWER_SCRIPT")) {
        if (!script.load(sp)) std::fprintf(stderr, "VIEWER_SCRIPT: cannot read %s\n", sp);
        script.state = [&] {
            char b[400];
            const gui::Toast* t = gui::toasts().empty() ? nullptr : &gui::toasts().back();
            std::snprintf(b, sizeof b, "page=%d armed=%d bench=%d link_lost=%d roll_angle_p=%.3f roll_rate_p=%.4f pitch_rate_p=%.4f undo=%d redo=%d profiles=%d active=%s palette=%d mouse=%.0f,%.0f,%d active_id=%u mode=%d height=%.1f returning=%d alarm=%d fs=\"%s\" toast=\"%s\"",
                          pager.cur, flight->armed() ? 1 : 0, gui::safety().bench ? 1 : 0, gui::safety().link_lost ? 1 : 0, flight->params().att.roll_angle_p,
                          flight->params().rate.roll_rate_p, flight->params().rate.pitch_rate_p, (int)pid.undo.size(), (int)pid.redo.size(), (int)pid.plist.size(),
                          pid.active.c_str(), palette.open ? 1 : 0, ImGui::GetIO().MousePos.x, ImGui::GetIO().MousePos.y, ImGui::GetIO().MouseDown[0] ? 1 : 0, (unsigned)ImGui::GetActiveID(), (int)flight->mode(), flight->height_m(), flight->returning_home() ? 1 : 0, gui::safety().alarm > 0.01f ? 1 : 0, flight->failsafe_text() ? flight->failsafe_text() : "", t ? t->text.c_str() : "");
            return std::string(b);
        };
        script.sim_time = [&] { return sim_time; };
        script.go_page = [&](int n) { pager.cur = n;  pager.prev = -1;  pager.t = 1;  pager.underline_x = -1; };
        gui::frame_hook() = [&] { script.step(); };
    }

    double last = glfwGetTime();
    double roll_t = 0, pitch_t = 0, throttle = fp.hover_throttle;      // what we are asking for right now
    while (!glfwWindowShouldClose(win)) {
        if (script.quit) break;
        if (!palette.open && glfwGetKey(win, GLFW_KEY_ESCAPE) == GLFW_PRESS) break;      // Esc closes the palette first
        double now = glfwGetTime();
        double dt = now - last;
        last = now;
        if (pressed_once(GLFW_KEY_SPACE)) { restart();  gui::toast("Flight restarted", gui::Level::Info); }
        if (pressed_once(GLFW_KEY_F9) || bui.drop_clicked) { bui.drop_clicked = false;  do_drop(); }
        if (pressed_once(GLFW_KEY_C)) follow = !follow;
        {   // the sensor menu
            bool menu_changed = false;
            if (pressed_once(GLFW_KEY_F2)) {
                hud_mode = (hud_mode + 1) % 3;
                std::printf("head-up display: %s\n", hud_mode == 0 ? "auto (appears when you start flying)" : hud_mode == 1 ? "always on" : "off");
            }
            if (sim_time < 0.05) hud_woken = false;                                // a restart hides the display again
            if (flight->mode() != Flight::Mode::Stick || held(GLFW_KEY_J) || held(GLFW_KEY_L) || held(GLFW_KEY_I) || held(GLFW_KEY_K) ||
                held(GLFW_KEY_U) || held(GLFW_KEY_O) || held(GLFW_KEY_Z) || held(GLFW_KEY_X)) hud_woken = true;      // a key on the stick, or take off, hold, land
            show_hud = hud_mode == 1 || (hud_mode == 0 && hud_woken);
            if (pressed_once(GLFW_KEY_F3)) neon_scene = !neon_scene;
            if (pressed_once(GLFW_KEY_F4)) gui::rail_open() = !gui::rail_open();
            if (pressed_once(GLFW_KEY_F11)) toggle_fullscreen();
            {   // moving between the pages
                const bool shift = glfwGetKey(win, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(win, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
                if (pressed_once(GLFW_KEY_F5)) pager.go(0);
                if (pressed_once(GLFW_KEY_F6)) pager.go(1);
                if (pressed_once(GLFW_KEY_F7)) pager.go(2);
                if (pressed_once(GLFW_KEY_F8)) pager.go(3);
                if (pressed_once(GLFW_KEY_PERIOD)) pager.step(+1);
                if (pressed_once(GLFW_KEY_COMMA)) pager.step(-1);
                if (pressed_once(GLFW_KEY_TAB) && !menu.visible) pager.step(shift ? -1 : +1);
            }
            const bool mk = menu.visible;                       // the keyboard menu's keys only act while that menu is on screen
            if (pressed_once(GLFW_KEY_TAB) && mk) menu.next_group();
            if (mk && (pressed_once(GLFW_KEY_LEFT_BRACKET) || pressed_once(GLFW_KEY_PAGE_UP))) menu.move(-1);
            if (mk && (pressed_once(GLFW_KEY_RIGHT_BRACKET) || pressed_once(GLFW_KEY_PAGE_DOWN))) menu.move(+1);
            if (mk && (pressed_once(GLFW_KEY_EQUAL) || pressed_once(GLFW_KEY_KP_ADD))) menu_changed = menu.change(+1) || menu_changed;
            if (mk && (pressed_once(GLFW_KEY_MINUS) || pressed_once(GLFW_KEY_KP_SUBTRACT))) menu_changed = menu.change(-1) || menu_changed;
            if (mk && pressed_once(GLFW_KEY_BACKSPACE)) menu_changed = menu.reset() || menu_changed;
            if (mk && pressed_once(GLFW_KEY_ENTER)) {
                menu.print_all();
                std::printf("# arm and weight (with the inertia that goes with them) go into vehicle.cfg with:  ./build/frame_calc --arm %.4g --mass %.4g --apply\n", knobs.arm_m, knobs.mass_kg);
            }
            if (menu_changed && std::strcmp(menu.selected().group, "VEHICLE") == 0) apply_vehicle(menu.selected().value, true);      // new vehicle numbers first, then the restart below uses them
            if (menu_changed && menu.selected_restarts()) restart();
            if (pressed_once(GLFW_KEY_V)) look_model = (double)(((int)look_model + 1) % dm::N_MODELS);
            if (pressed_once(GLFW_KEY_P)) look_theme = (double)(((int)look_theme + 1) % dm::N_THEMES);
        }
        {   // edit the barometer numbers (in memory only; your files are never changed)
            bool baro_changed = false;
            if (pressed_once(GLFW_KEY_2)) { baro_up(rs.baro.noise_pa, 0.1);  baro_changed = true; }
            if (pressed_once(GLFW_KEY_1)) { baro_down(rs.baro.noise_pa, 0.1);  baro_changed = true; }
            if (pressed_once(GLFW_KEY_4)) { baro_up(rs.baro.drift_pa_per_sqrt_s, 0.05);  baro_changed = true; }
            if (pressed_once(GLFW_KEY_3)) { baro_down(rs.baro.drift_pa_per_sqrt_s, 0.05);  baro_changed = true; }
            if (pressed_once(GLFW_KEY_6)) { baro_up(rs.baro.delay_s, 0.005);  rs.baro.delay_s = std::min(rs.baro.delay_s, 1.0);  baro_changed = true; }
            if (pressed_once(GLFW_KEY_5)) { baro_down(rs.baro.delay_s, 0.005);  baro_changed = true; }
            if (pressed_once(GLFW_KEY_9)) { rs.baro = baro_from_file;  baro_changed = true; }
            if (pressed_once(GLFW_KEY_8)) show_baro = !show_baro;
            if (pressed_once(GLFW_KEY_7))
                std::printf("baro.noise_pa = %.3f\nbaro.drift_pa_per_sqrt_s = %.3f\nbaro.delay_s = %.4f\n", rs.baro.noise_pa, rs.baro.drift_pa_per_sqrt_s, rs.baro.delay_s);
            if (baro_changed) restart();
        }
        {   // edit the compass numbers (in memory only)
            bool mag_changed = false;
            if (pressed_once(GLFW_KEY_N)) { rs.mag.noise_ut = rs.mag.noise_ut <= 0 ? 0.05 : rs.mag.noise_ut * 1.5;  mag_changed = true; }
            if (pressed_once(GLFW_KEY_B)) { rs.mag.noise_ut /= 1.5;  if (rs.mag.noise_ut < 0.05) rs.mag.noise_ut = 0;  mag_changed = true; }
            if (pressed_once(GLFW_KEY_T)) { metal_scale(1.5);  mag_changed = true; }
            if (pressed_once(GLFW_KEY_Y)) { metal_scale(1.0 / 1.5);  mag_changed = true; }
            if (pressed_once(GLFW_KEY_G)) { rs.mag = mag_from_file;  mag_changed = true; }
            if (pressed_once(GLFW_KEY_E)) show_mag = !show_mag;
            if (pressed_once(GLFW_KEY_H))
                std::printf("mag.noise_ut = %.3f\nmag.hard_iron_x_ut = %.3f\nmag.hard_iron_y_ut = %.3f\nmag.hard_iron_z_ut = %.3f\n",
                            rs.mag.noise_ut, rs.mag.hard_iron_ut.x, rs.mag.hard_iron_ut.y, rs.mag.hard_iron_ut.z);
            if (mag_changed) restart();
        }
        if (!follow) step_camera(cam, read_keys(win), (float)dt);

        // The "stick": keys held now = what we ask the flight code for. Released = level, same heading, hover throttle.
        roll_t  = (held(GLFW_KEY_L) ? STICK : 0) - (held(GLFW_KEY_J) ? STICK : 0);       // L right side down, J left side down
        pitch_t = (held(GLFW_KEY_K) ? STICK : 0) - (held(GLFW_KEY_I) ? STICK : 0);       // I nose down (forward), K nose up (back)
        double yaw_rate = ((held(GLFW_KEY_O) ? 1 : 0) - (held(GLFW_KEY_U) ? 1 : 0)) * (30.0 / R2D);   // O turn right, U turn left
        gui::pid_step_command(pid, sim_time, roll_t, pitch_t);      // a PID step test takes over roll or pitch while it runs
        const bool pad_moved = play.gamepad(roll_t, pitch_t, yaw_rate, STICK);
        {   const bool up = held(GLFW_KEY_Z) || play.pad_throttle > 0.02;
            if (up && !z_wait && !flight->armed()) { gui::try_arm(*flight);  z_wait = true; }                // first press: arm, motors idle
            else if (up && !z_wait && flight->waiting()) { flight->takeoff_to(START_HEIGHT);  z_wait = true; }   // second press: take off
            if (!up) z_wait = false; }
        if (pad_moved && !z_wait) flight->fly_by_stick();
        // Z and X still work, but only while nobody has asked the drone to fly itself (piece 38).
        if ((held(GLFW_KEY_Z) && !z_wait) || held(GLFW_KEY_X)) flight->fly_by_stick();
        throttle = fp.hover_throttle + (held(GLFW_KEY_Z) ? 0.04 : 0) - (held(GLFW_KEY_X) ? 0.04 : 0) + play.pad_throttle;   // Z more, X less
        // Tilt compensation: a tilted drone points part of its thrust sideways, so it would sink. Push a little harder when
        // tilted. (Thrust grows with the square of the motor command, hence the square root.) Real height control comes later.
        // We use the tilt the drone really has (the estimate), not the tilt we asked for, so the two stay in step.
        Euler tilt = to_euler(flight->attitude());
        throttle /= std::sqrt(std::max(0.5, std::cos(tilt.roll) * std::cos(tilt.pitch)));

        // Run the simulator and the flight code in lockstep for the real time that passed (hold M for slow motion).
        accumulator += simbar.clock.take(dt, held(GLFW_KEY_M));
        if (play.replaying) accumulator = 0;              // the flight waits while you watch
        while (accumulator >= LOOP && !frozen && !play.replaying) {
            yaw_target += yaw_rate * LOOP;
            flight->set_attitude_target(throttle, roll_t, pitch_t, yaw_target);
            hal->vib = labui.vib();
            play.before_tick(hal->sim());
            hal->tick();                            // the world moves one flight tick and makes a new IMU sample
            {   const ImuSample is = hal->read_imu();  labui.record(is.accel.x, is.accel.y, is.accel.z); }
            flight->step(*hal);                     // the flight code reads it and writes the motors
            hitlui.tick(*hal, *flight, throttle, roll_t, pitch_t, yaw_target);   // HITL: the board's motors instead
            play.after_tick(hal->sim().s, sim_time + LOOP);
            gui::pid_record(pid, sim_time + LOOP, roll_t, pitch_t, yaw_target, flight->attitude(), hal->sim().s.q, hal->sim().s.omega, flight->params().att);
            gui::kal_record(kal, sim_time + LOOP, hal->sim().s.q, *flight);
#ifdef HAVE_MAVLINK
            mav.service(*flight, *hal, extras_from_sim(*hal, mav_home, qp));   // telemetry out, commands in
#endif
            {   // the barometer reader sees the same readings the flight code could see
                const BaroSample bs = hal->read_baro();
                baro_reader.update(bs);
                if (baro_reader.ready() && bs.t_us != baro_last_t) {
                    baro_last_t = bs.t_us;
                    baro_pts.push_back({(float)(sim_time + LOOP), (float)(-hal->sim().s.pos.z - START_HEIGHT), (float)baro_reader.height_m()});
                    while (baro_pts.front().t < (float)(sim_time + LOOP) - 20.0f) baro_pts.erase(baro_pts.begin());
                }
            }
            {   // the heading readers see the same compass readings the flight code could see
                const MagSample ms = hal->read_mag();
                mag_raw.update(ms);  mag_cal.update(ms);
                if (ms.valid && ms.t_us != mag_last_t) {
                    mag_last_t = ms.t_us;
                    const Euler tq = to_euler(hal->sim().s.q);
                    const double truth = tq.yaw - rs.mag.declination_deg / RAD2DEG;             // the heading from MAGNETIC north
                    mag_pts.push_back({(float)(sim_time + LOOP),
                                       (float)(wrap_pi(mag_raw.heading_rad(tq.roll, tq.pitch) - truth) * RAD2DEG),
                                       (float)(wrap_pi(mag_cal.heading_rad(tq.roll, tq.pitch) - truth) * RAD2DEG)});
                    while (mag_pts.front().t < (float)(sim_time + LOOP) - 20.0f) mag_pts.erase(mag_pts.begin());
                }
            }
            sim_time += LOOP;
            if (pdrop.active && !pdrop.landed) {        // the load falls in the same air as the drone
                const Vec3 w = hal->sim().wind_now();
                pdrop.step(LOOP, w.x, w.y);
                if (pdrop.landed) std::printf("drop: the load landed after %.1f s at north %.1f east %.1f (predicted north %.1f east %.1f, %.1f m apart)\n",
                                              pdrop.t, pdrop.n, pdrop.e, pdrop.pred_n, pdrop.pred_e, std::hypot(pdrop.n - pdrop.pred_n, pdrop.e - pdrop.pred_e));
            }
            accumulator -= LOOP;
            // The ground is part of the physics now (piece 31a): the feet hold the drone up, so the simulator
            // keeps running and you can take off again. A drone with no feet in its file still gets stopped
            // at ground level, the way the viewer always did it.
            if (qp.leg_drop_m > 0) {
                const double foot_height = -hal->sim().s.pos.z - qp.leg_drop_m - play.height_at(hal->sim().s.pos.x, hal->sim().s.pos.y);   // how far the feet are above the ground
                on_ground = foot_height < 0.005;
                if (on_ground && !was_touching && hal->sim().s.vel.z > 0.3)
                    std::printf("touchdown at %.2f m/s\n", hal->sim().s.vel.z);
                was_touching = on_ground;
            } else if (hal->sim().s.pos.z > 0) {
                hal->sim().s.pos.z = 0;  on_ground = true;  frozen = true;
            }
        }

        const QuadState s = play.shown(hal->sim().s, dt);
        play.sense(hal->sim().obstacles, s);
        Euler te = to_euler(s.q), ee = to_euler(flight->attitude());
        char title[700];
        std::snprintf(title, sizeof title,
                      "flight code | t %.1f s | height %.1f m | TARGET r %.0f p %.0f y %.0f | TRUE r %.1f p %.1f y %.1f | ESTIMATED r %.1f p %.1f y %.1f | BARO noise %.2f Pa (%.2f m) wander %.2f delay %.3f s  [1/2 3/4 5/6 9 file 7 print 8 hide] | COMPASS noise %.2f uT metal %.1f uT [B/N T/Y G file H print E hide]%s%s",
                      sim_time, -s.pos.z, roll_t * R2D, pitch_t * R2D, yaw_target * R2D,
                      te.roll * R2D, te.pitch * R2D, te.yaw * R2D, ee.roll * R2D, ee.pitch * R2D, ee.yaw * R2D,
                      rs.baro.noise_pa, rs.baro.noise_pa / baro_slope, rs.baro.drift_pa_per_sqrt_s, rs.baro.delay_s,
                      rs.mag.noise_ut, metal_strength(),
                      simbar.clock.paused ? " [PAUSED]" : (held(GLFW_KEY_M) || simbar.clock.speed < 0.95f) ? " [SLOW MOTION]" : "", on_ground ? (frozen ? " | ON THE GROUND (Space = restart)" : " | ON THE GROUND (Z = take off)") : "");
        glfwSetWindowTitle(win, title);

        if (follow) {                               // stay 2.5 m behind (south of) the drone and 0.9 m above it, looking at it
            GlPoint g = ned_to_gl(s.pos);
            cam.x = g.x;  cam.z = g.z + (float)cam_dist;  cam.y = std::max(0.5f, g.y + 0.5f);  cam.yaw = 0;  cam.pitch = -20;
        }

        int w, h;
        glfwGetFramebufferSize(win, &w, &h);
        if (pager.cur == 4 && sub_world == 2) gui::world_editor_camera(wed, cam, (double)w / (double)h);      // the map: straight down from above
        glViewport(0, 0, w, h);
        const bool neon_on = neon_scene && (int)look_model != dm::WIRE;
        if (neon_on) glClearColor(0.004f, 0.010f, 0.028f, 1.0f);  else glClearColor(0.53f, 0.81f, 0.92f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        if (neon_on) neon::sky();
        if (!neon_on && wui.on && (int)look_model != dm::WIRE) wd::day_sky(world);     // the daylight sky follows the hour

        const double fov_deg = 60, near_d = 0.1, far_d = 400;
        double top = near_d * std::tan(fov_deg * 3.14159265358979 / 360.0);
        double right = top * (double)w / (double)h;
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glFrustum(-right, right, -top, top, near_d, far_d);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glRotatef(-cam.pitch, 1, 0, 0);
        glRotatef(-cam.yaw,   0, 1, 0);
        glTranslatef(-cam.x, -cam.y, -cam.z);

        const bool hd_on = !neon_on && (int)look_model != dm::WIRE && hd::renderer().init();     // the realistic view (F3 switches to neon)
        if (hd_on) {
            const hd::View hv{cam.x, cam.y, cam.z, cam.yaw, cam.pitch, w, h};
            play.before_scene();
            hd::scene(hv, world, wui.on, scenery, rig, (int)look_model, (int)look_theme, s.pos, s.q, wui.time, wui.fog, (float)glfwGetTime());
        }
        else if (neon_on) { neon::grid(cam.x, cam.z);  neon::origin_marks(glfwGetTime()); }
        else {
            if (wui.on) wd::fog_on(world);
            if ((int)look_model != dm::WIRE) { if (wui.on) wd::day_ground(world);  else dm::draw_ground(); }     // a filled ground under the grid lines
            draw_grid(40);
            draw_axes();
        }
        if (wui.on) {                                           // the town, and the arena (fence, home, mission route)
            world.time_h = wui.time;  world.fog = wui.fog;  world.rain = wui.rain;
            const bool style_neon = neon_on || (int)look_model == dm::WIRE;
            if (!hd_on) wd::draw_world(world, style_neon, glfwGetTime());
            wd::fog_off();
            if (wui.arena) {
                static std::vector<wd::Waypt> path;
                path.clear();
                for (const Waypoint& wp : flight->mission()) {
                    double n = 0, e = 0;
                    if (wp.land && wp.lat_deg == 0 && wp.lon_deg == 0) { if (!path.empty()) { n = path.back().north;  e = path.back().east; } }
                    else { const Vec3 l = geo::to_local(wp.lat_deg, wp.lon_deg, 0, arena_origin);  n = l.x;  e = l.y; }
                    path.push_back({n, e, wp.land ? 0.3 : START_HEIGHT + wp.height_m, wp.land});
                }
                wd::draw_arena(style_neon, glfwGetTime(), fp.fence_radius, fp.fence_alt, path, flight->mission_index(), flight->mission_running(), fp.wp_radius);
            }
        }
        if ((int)look_model == dm::WIRE) draw_drone(qp, s.pos, s.q);
        else {
            const double now_t = glfwGetTime(), dt_draw = std::min(0.1, now_t - prop_clock);  prop_clock = now_t;
            for (int i = 0; i < 4; ++i) {
                rig.w[i] = s.motor_w[i];
                rig.angle[i] += -rig.spin[i] * rig.w[i] * 0.03 * dt_draw;           // slowed down about 30 times, or it would only flicker; sign: + spin = counter-clockwise
            }
            if (!hd_on) dd::draw_any((int)look_model, (int)look_theme, rig, s.pos, s.q);
            if (neon_on) neon::beacon(s.pos, glfwGetTime());
        }

        if (prig.payload_kg > 0) {                  // the load: a green cross on its hook, an orange one falling; a white cross on the ground where the maths says it lands
            glDisable(GL_LIGHTING);  glDisable(GL_BLEND);  glDisable(GL_TEXTURE_2D);  glDisable(GL_DEPTH_TEST);  glLineWidth(3);      // on top of the model, so a load inside it can be seen
            auto cross = [](Vec3 at, double half, float r, float g, float b) {
                const GlPoint c = ned_to_gl(at);  const float h = (float)half;
                glColor3f(r, g, b);  glBegin(GL_LINES);
                glVertex3f(c.x - h, c.y, c.z);  glVertex3f(c.x + h, c.y, c.z);  glVertex3f(c.x, c.y - h, c.z);  glVertex3f(c.x, c.y + h, c.z);  glVertex3f(c.x, c.y, c.z - h);  glVertex3f(c.x, c.y, c.z + h);
                glEnd();
            };
            if (prig.held) cross(s.pos + rotate(s.q, Vec3{prig.off_forward_m, prig.off_right_m, 0.08}), 0.10, 0.6f, 1.0f, 0.2f);
            else if (pdrop.active) cross(Vec3{pdrop.n, pdrop.e, -pdrop.h}, 0.15, 1.0f, 0.55f, 0.1f);
            if (pdrop.active && pdrop.pred_ok) cross(Vec3{pdrop.pred_n, pdrop.pred_e, -0.03}, 0.4, 1.0f, 1.0f, 1.0f);
            glLineWidth(1);  glEnable(GL_DEPTH_TEST);
        }
        if (pager.cur == 4 && sub_world == 2) gui::world_editor_overlay(wed, world, glfwGetTime());      // outlines, selection, mouse point
        play.draw3d();
        wd::draw_props(props, pui.sel, neon_on || (int)look_model == dm::WIRE, glfwGetTime(), world);       // movable objects (piece 49)
        if (wui.on) wd::rain(world, neon_on || (int)look_model == dm::WIRE, glfwGetTime(), cam.x, cam.z);

        if (hd_on) play.inset(w, h, world, wui.on, scenery, rig, (int)look_model, (int)look_theme, s, wui.time, wui.fog, (float)glfwGetTime());
        if (false) {                                // piece 37: the hand-drawn panels are gone, see the Sensors window
            glDisable(GL_DEPTH_TEST);
            glMatrixMode(GL_PROJECTION);  glLoadIdentity();  glOrtho(0, w, 0, h, -1, 1);
            glMatrixMode(GL_MODELVIEW);   glLoadIdentity();
            const float X0 = 10, Y0 = 10, PW = 340, PH = 170;                // the box
            glColor3f(0.08f, 0.08f, 0.10f);  glBegin(GL_QUADS);
            glVertex2f(X0, Y0);  glVertex2f(X0 + PW, Y0);  glVertex2f(X0 + PW, Y0 + PH);  glVertex2f(X0, Y0 + PH);
            glEnd();
            glColor3f(0.25f, 0.25f, 0.30f);  glBegin(GL_LINES);               // a line every 0.5 m, the zero line is brighter
            for (int i = 0; i <= 4; ++i) { float y = Y0 + PH * i / 4; glVertex2f(X0, y);  glVertex2f(X0 + PW, y); }
            glEnd();
            glColor3f(0.7f, 0.7f, 0.75f);  glBegin(GL_LINES);  glVertex2f(X0, Y0 + PH / 2);  glVertex2f(X0 + PW, Y0 + PH / 2);  glEnd();
            const float left = sim_time < 20 ? 0.0f : (float)sim_time - 20.0f;     // the picture shows the last 20 s
            auto BX = [&](float t) { return X0 + PW * (t - left) / 20.0f; };
            auto BY = [&](float v) { return Y0 + PH * (std::max(-1.0f, std::min(1.0f, v)) + 1.0f) / 2.0f; };   // -1 m to +1 m
            glLineWidth(3);  glColor3f(0.6f, 0.6f, 0.6f);  glBegin(GL_LINE_STRIP);                 // grey: true height change
            for (const auto& q : baro_pts) glVertex2f(BX(q.t), BY(q.truth));
            glEnd();
            glLineWidth(1.5f);  glColor3f(1.0f, 0.85f, 0.2f);  glBegin(GL_LINE_STRIP);             // yellow: what the barometer reads
            for (const auto& q : baro_pts) glVertex2f(BX(q.t), BY(q.reading));
            glEnd();
            glLineWidth(1);
            glEnable(GL_DEPTH_TEST);
        }

        // solids and zones (piece 48): a bump, a no-fly circle, a wind column
        const char* world_warn = "";
        char world_status[96] = "clear";
        {   const double depth = hal->sim().obstacle_depth();
            const double speed3 = std::sqrt(s.vel.x * s.vel.x + s.vel.y * s.vel.y + s.vel.z * s.vel.z);
            if (depth > 0.002 && !was_hit && speed3 > 0.3) std::printf("touching a solid at %.1f m/s (sunk %.0f mm)\n", speed3, depth * 1000);
            was_hit = depth > 0.002;
            bool in_nofly = false, in_wind = false;
            if (wui.on) {
                for (const Circle& c : world.nofly) if (std::hypot(s.pos.x - c.n, s.pos.y - c.e) < c.r) in_nofly = true;
                const Vec3 ww = hal->sim().obstacles.wind_at(s.pos);
                in_wind = ww.x != 0 || ww.y != 0 || ww.z != 0;
            }
            if (depth > 0.01 && speed3 > 1.0) { world_warn = "COLLISION";  std::snprintf(world_status, sizeof world_status, "COLLISION at %.1f m/s", speed3); }
            else if (in_nofly) { world_warn = "NO-FLY ZONE";  std::snprintf(world_status, sizeof world_status, "inside a no-fly zone"); }
            else if (in_wind) { world_warn = "WIND COLUMN";  std::snprintf(world_status, sizeof world_status, "inside a wind column"); }
            else if (depth > 0.002) std::snprintf(world_status, sizeof world_status, "touching a solid (%.0f mm)", depth * 1000);
        }
        {   // movable objects (piece 49): move them, hand the solid ones to the simulator (with their speed), read the rover's controls
            static double last_sim_time = 0;
            const double pdt = std::max(0.0, std::min(0.1, sim_time - last_sim_time));  last_sim_time = sim_time;      // sim time, so a pause or a restart does not make them jump
            const bool kb = !ImGui::GetIO().WantTextInput;
            double drive = pui.drive, turn = pui.turn;
            if (kb) {
                if (glfwGetKey(win, GLFW_KEY_KP_8) == GLFW_PRESS) drive += 1;
                if (glfwGetKey(win, GLFW_KEY_KP_5) == GLFW_PRESS) drive -= 1;
                if (glfwGetKey(win, GLFW_KEY_KP_6) == GLFW_PRESS) turn += 1;
                if (glfwGetKey(win, GLFW_KEY_KP_4) == GLFW_PRESS) turn -= 1;
            }
            for (Prop& p : props) p.update(pdt, drive, turn);
            Obstacles merged = wui.on ? world.solid : Obstacles{};
            props_to_obstacles(props, merged);
            hal->sim().obstacles = merged;
        }
        if (false) {                                // piece 37: replaced by the Sensors window
            glDisable(GL_DEPTH_TEST);
            glMatrixMode(GL_PROJECTION);  glLoadIdentity();  glOrtho(0, w, 0, h, -1, 1);
            glMatrixMode(GL_MODELVIEW);   glLoadIdentity();
            const float X0 = 360, Y0 = 10, PW = 340, PH = 170;
            glColor3f(0.08f, 0.08f, 0.10f);  glBegin(GL_QUADS);
            glVertex2f(X0, Y0);  glVertex2f(X0 + PW, Y0);  glVertex2f(X0 + PW, Y0 + PH);  glVertex2f(X0, Y0 + PH);
            glEnd();
            glColor3f(0.25f, 0.25f, 0.30f);  glBegin(GL_LINES);               // a line every 5 degrees, the zero line is brighter
            for (int i = 0; i <= 4; ++i) { float y = Y0 + PH * i / 4; glVertex2f(X0, y);  glVertex2f(X0 + PW, y); }
            glEnd();
            glColor3f(0.7f, 0.7f, 0.75f);  glBegin(GL_LINES);  glVertex2f(X0, Y0 + PH / 2);  glVertex2f(X0 + PW, Y0 + PH / 2);  glEnd();
            const float left = sim_time < 20 ? 0.0f : (float)sim_time - 20.0f;
            auto MX = [&](float t) { return X0 + PW * (t - left) / 20.0f; };
            auto MY = [&](float v) { return Y0 + PH * (std::max(-10.0f, std::min(10.0f, v)) + 10.0f) / 20.0f; };
            glLineWidth(1.5f);  glColor3f(1.0f, 0.35f, 0.3f);  glBegin(GL_LINE_STRIP);              // red: without calibration
            for (const auto& q : mag_pts) glVertex2f(MX(q.t), MY(q.err_raw));
            glEnd();
            glColor3f(0.3f, 0.9f, 0.4f);  glBegin(GL_LINE_STRIP);                                   // green: with a perfect calibration
            for (const auto& q : mag_pts) glVertex2f(MX(q.t), MY(q.err_cal));
            glEnd();
            glLineWidth(1);
            glEnable(GL_DEPTH_TEST);
        }

        gui::frame_begin();                             // the new interface goes over the old menu
        {
            const ImVec2 DS = ImGui::GetIO().DisplaySize;
            const float dtf = (float)std::min(dt, 0.1);
            pager.update(dtf);
            {   gui::Status& stt = gui::status();
                stt.paused = simbar.clock.paused;  stt.speed = simbar.clock.speed;  stt.board = hitlui.host.connected();  stt.armed = flight->armed();
            }
            const int clicked = gui::rail_bar(pager, DS.x, dtf, sim_time, ImGui::GetIO().Framerate, flight->armed());
            if (clicked >= 0) pager.go(clicked);
            pager.draw([&](int page, bool live) {
                const float fade = ImGui::GetStyle().Alpha;     // the page transition's fade, for what is not a panel
                if (page == 0) {                                // ---- FLIGHT: head-up display and the pilot's buttons
                    if (show_hud) {
                        gui::Hud hud;
                        hud.roll_rad = te.roll;  hud.pitch_rad = te.pitch;  hud.yaw_rad = te.yaw;
                        hud.height_m = std::max(0.0, -s.pos.z - qp.leg_drop_m);  hud.climb_mps = -s.vel.z;  hud.speed_mps = std::hypot(s.vel.x, s.vel.y);
                        hud.volts = hal->sim().volts();
                        hud.charge_frac = qp.battery.capacity_ah > 0 ? std::max(0.0, s.charge_ah) / qp.battery.capacity_ah : 1.0;
                        hud.armed = flight->armed();
                        switch (flight->mode()) {
                            case Flight::Mode::TakingOff: hud.mode = "TAKEOFF";  break;
                            case Flight::Mode::Hold:      hud.mode = "HOLD";     break;
                            case Flight::Mode::Landing:   hud.mode = "LAND";     break;
                            case Flight::Mode::Landed:    hud.mode = "LANDED";   break;
                            default:                      hud.mode = "STICK";    break;
                        }
                        hud.alpha = fade;
                        gui::hud_draw(hud, DS.x, DS.y);
                    }
                    gui::flight_panel(*flight, -s.pos.z, DS.x);
                    gui::preflight_panel(*flight);
                } else if (page == 1) {                         // ---- VEHICLE: the numbers of the drone, how it looks, the weather
                    const char* const vtabs[6] = {"SELECT", "DESIGN", "BUILD", "LOOK", "NUMBERS", "LAB"};
                    if (live) gui::sub_tabs(vtabs, 6, sub_vehicle, DS.x);
                    if (sub_vehicle == 5) { gui::lab_panel(labui, bui);  gui::lab_look(labui, bui); }
                    if (sub_vehicle == 0) {                                  // tab SELECT: pick a drone
                        const int pick = gui::drone_select_panel(dui, knobs);
                        if (pick >= 0 && live) { knobs = dui.list[pick].k;  apply_vehicle(nullptr, true);  restart(); }
                    }
                    if (sub_vehicle == 1) {                                  // tab DESIGN: change the drone, see it, save it
                        const gui::Event dev = gui::drone_design_panel(dui, knobs, knobs_file);
                        if (live) {
                            if (dev.reset) { knobs = knobs_file;  apply_vehicle(nullptr, true);  restart(); }
                            else if (dev.changed) { apply_vehicle(dev.changed, dev.released);  if (dev.released) restart(); }
                        }
                    }
                    if (sub_vehicle == 2) {                                  // tab BUILD: pick parts, see the totals, fly the result
                        VehicleKnobs fly_knobs;
                        if (gui::build_panel(bui, knobs, &fly_knobs) && live) {
                            knobs = fly_knobs;  apply_vehicle(nullptr, true);
                            prig.payload_kg = bui.bf.in.payload_mass_g / 1000;  prig.bare_kg = knobs.mass_kg - prig.payload_kg;      // the drop works on this build
                            prig.off_forward_m = bui.p_fwd;  prig.off_right_m = bui.p_right;  pcda = payload::cda(bui.p_cd, bui.p_area);
                            restart();
                        }
                    }
                    if (sub_vehicle == 3) {                                  // tab LOOK
                    if (gui::panel_begin("APPEARANCE", ImVec2(24, gui::top_margin()), ImVec2(0, 0), 440)) {
                        gui::heading("DRONE MODEL");
                        ImGui::Separator();
                        gui::menu_group_rows(menu, "LOOK");           // a look only: nothing to restart
                        ImGui::Spacing();
                        ImGui::TextDisabled("V / P change these from the keyboard");
                        ImGui::TextDisabled("F2 head-up display   F3 neon / daylight");
                        ImGui::SetNextItemWidth(150 * gui::fonts().scale);
                        ImGui::Combo("Head-up display", &hud_mode, "auto\0always on\0off\0");
                        ImGui::SameLine();
                        ImGui::Checkbox("Neon scene", &neon_scene);
                    }
                    ImGui::End();
                    }
                    if (sub_vehicle == 4) {                                  // tab NUMBERS AND WEATHER
                    gui::Live liv;
                    liv.volts = hal->sim().volts();  liv.amps = hal->sim().amps();
                    liv.charge_ah = std::max(0.0, hal->sim().s.charge_ah);  liv.capacity_ah = qp.battery.capacity_ah;
                    const gui::Event ev = gui::vehicle_panel(knobs, knobs_file, fp.hover_throttle, liv,
                                                             &weather, hal->sim().wind_now() - steady_wind(weather));
                    if (live) {
                        if (ev.weather_touched) hal->sim().wind = weather;     // the air can change without restarting the flight
                        if (ev.reset) { knobs = knobs_file;  apply_vehicle(nullptr, true);  restart(); }
                        else if (ev.changed) { apply_vehicle(ev.changed, ev.released);  if (ev.released) restart(); }
                    }
                    }                                           // end of the tab NUMBERS AND WEATHER
                } else if (page == 2) {                         // ---- SENSORS: live graphs on the left, the sensor numbers on the right
                    const char* const stabs[4] = {"OVERVIEW", "BAROMETER", "COMPASS", "IMU"};
                    if (live) gui::sub_tabs(stabs, 4, sub_sensors, DS.x);
                    if (gui::panel_begin("LIVE SENSORS", ImVec2(24, gui::top_margin()), ImVec2(0, 0), 560)) {
                        if (sub_sensors == 0) { ImGui::Checkbox("Barometer", &show_baro);  ImGui::SameLine();  ImGui::Checkbox("Compass", &show_mag); }
                        if ((sub_sensors == 0 ? show_baro : sub_sensors == 1) && !baro_pts.empty())
                            gui::sensor_plot("Height above the start", &baro_pts[0].t, &baro_pts[0].truth, &baro_pts[0].reading,
                                             (int)baro_pts.size(), (int)sizeof(BaroPt), sim_time, 20.0,
                                             -1.5, 1.5, "m", "really", "barometer",
                                             ImVec4(0.60f, 0.72f, 0.78f, 1), ImVec4(1.00f, 0.71f, 0.20f, 1), 170 * gui::fonts().scale);
                        if ((sub_sensors == 0 ? show_mag : sub_sensors == 2) && !mag_pts.empty())
                            gui::sensor_plot("Compass heading error", &mag_pts[0].t, &mag_pts[0].err_raw, &mag_pts[0].err_cal,
                                             (int)mag_pts.size(), (int)sizeof(MagPt), sim_time, 20.0,
                                             -12, 12, "deg", "raw", "calibrated",
                                             ImVec4(1.00f, 0.25f, 0.30f, 1), ImVec4(0.30f, 1.00f, 0.65f, 1), 170 * gui::fonts().scale);
                        if (sub_sensors == 3) ImGui::TextWrapped("The inertial sensor has no graph yet. Its gyro and accelerometer traces come with the PID page. Its noise and bias numbers are on the right.");
                    }
                    ImGui::End();
                    if (gui::panel_begin("SENSOR TUNING", ImVec2(DS.x - 24, gui::top_margin()), ImVec2(1, 0), 460)) {
                        bool changed = false;
                        const char* groups[3] = {"BARO", "COMPASS", "IMU"};
                        const char* titles[3] = {"BAROMETER", "COMPASS", "INERTIAL SENSOR"};
                        for (int g = 0; g < 3; ++g) {
                            if (sub_sensors > 0 && g != sub_sensors - 1) continue;            // a tab shows one sensor
                            gui::heading(titles[g]);
                            ImGui::Separator();
                            changed = gui::menu_group_rows(menu, groups[g]) || changed;
                            ImGui::Spacing();
                        }
                        ImGui::TextDisabled("Amber = different from your config file. Memory only.");
                        if (changed && live) restart();
                    }
                    ImGui::End();
                } else if (page == 4) {                          // ---- WORLD: the town and the weather, the movable objects (the editor comes next)
                    const char* const wtabs[5] = {"ENVIRONMENT", "OBJECTS", "EDITOR", "PLAY", "EYES"};
                    if (live) gui::sub_tabs(wtabs, 5, sub_world, DS.x);
                    if (sub_world == 3) play.play_panel(qp);
                    if (sub_world == 4) play.eyes_panel();
                    if (sub_world == 0 && gui::world_panel(wui, neon_scene, world_status, world_warn[0] != 0, true) && live) restart();      // the town on or off restarts the run
                    if (sub_world == 1) gui::props_panel(props, pui, s.pos, props_path, true);
                    if (sub_world == 2) {
                        gui::world_editor_mouse(wed, world, live);
                        gui::world_editor_panel(wed, world, world_path, wui.on, s.pos.x, s.pos.y);
                        play.scene_panel(wed, world);
                    }
                } else if (page == 5) {                          // ---- PID: the two loops, their gains, a step test
                    const char* const ptabs[4] = {"TUNE", "HOW IT WORKS", "CODE", "SCORE"};
                    if (live) gui::sub_tabs(ptabs, 4, pid.tab, DS.x);
                    if (pid.tab == 0) {
                        Params live_p = flight->params();
                        if (gui::pid_tune_panel(pid, live_p)) { flight->set_params(live_p);  fp.rate = live_p.rate;  fp.att = live_p.att; }
                    } else if (pid.tab == 1) {
                        gui::pid_how_panel(pid, flight->params());
                    } else if (pid.tab == 2) {
                        if (gui::code_panel(pid, cui, uced, *flight)) flight->set_user_hooks(uced.hooks<Flight::UserHooks>());   // typed code was built or switched
                    } else if (gui::score_panel(sui, uced, qp, rs, imu_cfg, flight->params(), ImGui::GetIO().DisplaySize.x)) {
                        flight->set_user_hooks(uced.hooks<Flight::UserHooks>());    // the tests used the typed loops' memory: start them fresh
                    }
                    if (pid.tab != 3) gui::pid_response_panel(pid, sim_time, ImGui::GetIO().DisplaySize.x, pid.tab == 2 ? 560.0f : 400.0f);
                } else if (page == 6) {                          // ---- KALMAN: truth against the estimates
                    gui::kalman_panel(kal, *flight, sim_time, ImGui::GetIO().DisplaySize.x);
                } else if (page == 7) {                          // ---- HITL
                    hitlui.panel(fp, DS.x);
                } else {                                        // ---- HELP
                    gui::help_panel(DS.x);
                }
            });
            gui::scan_sweep(pager, DS.x, DS.y);
        }
        if (world_warn[0] && std::fmod(glfwGetTime(), 1.0) < 0.65) {          // the flashing warning, big, in the upper middle
            const ImVec2 dsz = ImGui::GetIO().DisplaySize;  const float fs = 34.0f;
            const ImVec2 tsz = ImGui::GetFont()->CalcTextSizeA(fs, 1e9f, 0.0f, world_warn);
            ImGui::GetForegroundDrawList()->AddText(ImGui::GetFont(), fs, ImVec2(dsz.x * 0.5f - tsz.x * 0.5f, dsz.y * 0.20f), IM_COL32(255, 64, 77, 255), world_warn);
        }
        // (the World settings are on the WORLD page now)      // the town on or off restarts the run
        if (!(pager.cur == 4 && sub_world == 1)) pui.drive = pui.turn = 0;      // the rover only drives while its buttons are on the screen
        if (simbar.draw()) { restart();  gui::toast("Flight restarted", gui::Level::Info); }
        {   // the toasts: what just happened, whatever page you are on
            static bool was_linked = false, was_paused = false, was_armed = false;
            const bool linked = hitlui.host.connected(), armed_now = flight->armed();
            if (linked != was_linked) gui::toast(linked ? "Board connected: it is flying the drone" : "Board disconnected: the PC flies again", linked ? gui::Level::Ok : gui::Level::Warn);
            if (armed_now != was_armed) gui::toast(armed_now ? "Armed" : "Disarmed", armed_now ? gui::Level::Warn : gui::Level::Info);
            if (simbar.clock.paused != was_paused) gui::toast(simbar.clock.paused ? "Simulation paused" : "Simulation running", gui::Level::Info);
            was_linked = linked;  was_armed = armed_now;  was_paused = simbar.clock.paused;
            gui::safety().batt_pct = qp.battery.on() ? 100.0 * std::max(0.0, s.charge_ah) / qp.battery.capacity_ah : -1;         // only a real (switched on) pack
            gui::safety_tick(*flight, (float)std::min(dt, 0.1));
            gui::alarm_overlay(ImGui::GetIO().DisplaySize.x, ImGui::GetIO().DisplaySize.y);
            gui::palette_draw(palette, commands, ImGui::GetIO().DisplaySize.x, ImGui::GetIO().DisplaySize.y);
            gui::toasts_draw(ImGui::GetIO().DisplaySize.x);
        }
        gui::frame_end();

        if (const char* shot = std::getenv("VIEWER_SHOT")) {      // test helper: VIEWER_SHOT=file.ppm saves one picture and quits.
            static int frames = 0;                                  // VIEWER_PAGE=n starts on page n; VIEWER_GO=n moves to page n at frame 100 (the picture then shows the move)
            const char* go = std::getenv("VIEWER_GO");
            if (frames == 0 && std::getenv("VIEWER_SUB")) { sub_world = sub_vehicle = std::atoi(std::getenv("VIEWER_SUB")); }
            if (frames == 0 && std::getenv("VIEWER_PAGE")) { pager.cur = std::atoi(std::getenv("VIEWER_PAGE"));  pager.underline_x = -1; }
            if (go && frames == 100) pager.go(std::atoi(go));
            if (std::getenv("VIEWER_TOAST") && frames == 120) { gui::toast("Vehicle change refused: thrust below weight", gui::Level::Error);  gui::toast("Board connected: it is flying the drone", gui::Level::Ok); }
            if (const char* pq = std::getenv("VIEWER_PALETTE")) { if (frames == 100) { palette.open = true;  palette.focus = true;  std::snprintf(palette.query, sizeof palette.query, "%s", pq); } }
            if (std::getenv("VIEWER_ALARM") && frames == 120) { gui::safety().alarm_text = "LINK LOST - RETURNING HOME";  gui::safety().alarm = 1;  gui::safety().alarm_hold = 6; }
            if (++frames == (go ? 112 : (std::getenv("VIEWER_FRAMES") ? std::atoi(std::getenv("VIEWER_FRAMES")) : 150))) {
                std::vector<unsigned char> px((size_t)w * h * 3), flip((size_t)w * h * 3);
                glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
                for (int y = 0; y < h; ++y) std::memcpy(&flip[(size_t)y * w * 3], &px[(size_t)(h - 1 - y) * w * 3], (size_t)w * 3);
                if (FILE* f = std::fopen(shot, "wb")) { std::fprintf(f, "P6\n%d %d\n255\n", w, h);  std::fwrite(flip.data(), 1, flip.size(), f);  std::fclose(f); }
                break;
            }
        }
        glfwSwapBuffers(win);
        glfwPollEvents();
    }
    gui::plots_shutdown();
    gui::shutdown();
    glfwTerminate();
    return 0;
}
