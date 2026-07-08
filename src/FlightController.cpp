#include "FlightController.h"
#include "Config.h"
#include "Telemetry.h"
#include "RCOverride.h"
#include "Utils.h"
#include <iostream>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <signal.h>
#include <fcntl.h>
#include <mavsdk/mavsdk.h>
#include <mavsdk/plugins/action/action.h>
#include <mavsdk/plugins/mavlink_passthrough/mavlink_passthrough.h>

using namespace mavsdk;
using std::this_thread::sleep_for;
using std::chrono::seconds;

FlightController::FlightController()
    : pid_alt_(Config::ALT_KP, Config::ALT_KI, Config::ALT_KD, Config::ALT_MIN, Config::ALT_MAX),
      pid_yaw_(Config::YAW_KP, Config::YAW_KI, Config::YAW_KD, Config::YAW_MIN, Config::YAW_MAX),
      pid_pitch_(Config::PITCH_KP, Config::PITCH_KI, Config::PITCH_KD, Config::PITCH_MIN, Config::PITCH_MAX) {
    
    std::cout << "FlightController initialized." << std::endl;
}

FlightController::~FlightController() {
    stop_sitl();
}

void FlightController::start_sitl() {
    std::cout << "Launching ArduPilot SITL..." << std::endl;
    const char* path_env = std::getenv("PATH");
    std::cout << "PATH environment variable: " << (path_env ? path_env : "NOT FOUND") << std::endl;
    
    sitl_pid_ = fork();
    if (sitl_pid_ < 0) {
        std::cerr << "Fork failed to start SITL!" << std::endl;
        return;
    }
    
    if (sitl_pid_ == 0) {
        // Create a new process group for SITL so we can terminate it completely later
        setpgid(0, 0);
        
        // Redirect stdin to /dev/null to prevent SIGTTIN suspension in background
        int null_fd = open("/dev/null", O_RDONLY);
        if (null_fd >= 0) {
            dup2(null_fd, STDIN_FILENO);
            close(null_fd);
        }

        // Redirect stdout/stderr to a log file
        // Since we are changing directory to Config::VEHICLE_DIR,
        // we should write sitl.log to an absolute path so we can access it reliably.
        // Let's use "/Users/mykolazhylka/dev/cpp/dronecontroller/logs/sitl.log"!
        int log_fd = open("/Users/mykolazhylka/dev/cpp/dronecontroller/logs/sitl.log", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (log_fd >= 0) {
            dup2(log_fd, STDOUT_FILENO);
            dup2(log_fd, STDERR_FILENO);
            close(log_fd);
        }
        
        // Change working directory to the vehicle directory (ArduCopter)
        if (chdir(Config::VEHICLE_DIR) != 0) {
            std::cerr << "chdir failed to enter vehicle directory!" << std::endl;
            exit(1);
        }
        
        // Execute sim_vehicle.py via /bin/sh to ensure full shell environment resolution
        std::string cmd = "export PYTHONUNBUFFERED=1; python3 -u " + std::string(Config::SIM_VEHICLE_PATH) + " -v " + Config::VEHICLE_TYPE + " -f " + Config::VEHICLE_FRAME + " -N --out=127.0.0.1:14540 --mavproxy-args=\"--daemon\"";
        execl("/bin/sh", "sh", "-c", cmd.c_str(), nullptr);
              
        // If execl returns, it failed
        std::cerr << "execl failed to launch sim_vehicle.py!" << std::endl;
        exit(1);
    }
    
    // Parent process: Wait for SITL to warm up
    std::cout << "SITL child process PID: " << sitl_pid_ << ". Waiting for simulator boot..." << std::endl;
    sleep_for(seconds(8));
}

void FlightController::stop_sitl() {
    if (sitl_pid_ > 0) {
        std::cout << "Terminating SITL process group: " << sitl_pid_ << std::endl;
        // Negative PID signals the entire process group
        kill(-sitl_pid_, SIGINT);
        sleep_for(seconds(2));
        kill(-sitl_pid_, SIGTERM);
        
        int status;
        waitpid(sitl_pid_, &status, 0);
        sitl_pid_ = -1;
        std::cout << "SITL process group cleaned up." << std::endl;
    }
}

bool FlightController::connect_mavsdk() {
    std::cout << "Connecting MAVSDK Ground Station to: " << Config::CONNECTION_URL << std::endl;
    
    mavsdk_ = std::make_unique<Mavsdk>(Mavsdk::Configuration{ComponentType::GroundStation});
    ConnectionResult conn_result = mavsdk_->add_any_connection(Config::CONNECTION_URL);
    if (conn_result != ConnectionResult::Success) {
        std::cerr << "Connection failed: " << conn_result << std::endl;
        return false;
    }
    
    std::cout << "Waiting for system discovery..." << std::endl;
    auto system_opt = mavsdk_->first_autopilot(12.0);
    if (!system_opt) {
        std::cerr << "SITL connection timeout. Could not discover system." << std::endl;
        return false;
    }
    system_ = system_opt.value();
    
    std::cout << "Discovered system with ID: " << system_->get_system_id() << std::endl;
    
    // Instantiate plugins
    action_ = std::make_unique<Action>(system_);
    telemetry_tracker_ = std::make_unique<TelemetryTracker>(system_);
    rc_override_ = std::make_unique<RCOverride>(system_);
    
    return true;
}

bool FlightController::arm_vehicle() {
    std::cout << "Waiting for GPS 3D lock & telemetry..." << std::endl;
    
    // Wait until we receive a valid non-zero GPS coordinate and the EKF position filters are fully healthy and home is set
    while (true) {
        auto pos = telemetry_tracker_->get_gps_position();
        if (pos.latitude_deg != 0.0 && pos.longitude_deg != 0.0 && telemetry_tracker_->is_position_ok()) {
            std::cout << "GPS Lock achieved and EKF position filter healthy: Lat: " << pos.latitude_deg 
                      << ", Lon: " << pos.longitude_deg << ", AbsAlt: " << pos.absolute_altitude_m << "m" << std::endl;
            std::cout << "Waiting 35 seconds for EKF filter to fully converge and start using GPS..." << std::endl;
            sleep_for(seconds(35));
            break;
        }
        sleep_for(seconds(1));
    }
    
    std::cout << "Arming vehicle..." << std::endl;
    const Action::Result arm_res = action_->arm();
    if (arm_res != Action::Result::Success) {
        std::cerr << "Arming failed: " << arm_res << std::endl;
        return false;
    }
    
    std::cout << "Vehicle armed successfully!" << std::endl;
    return true;
}

bool FlightController::takeoff_vehicle() {
    std::cout << "Commanding automated takeoff to " << Config::HOVER_ALTITUDE_M << "m..." << std::endl;
    
    const Action::Result takeoff_res = action_->takeoff();
    if (takeoff_res != Action::Result::Success) {
        std::cerr << "Takeoff command failed: " << takeoff_res << std::endl;
        return false;
    }
    
    // Wait until vehicle reaches target altitude
    while (true) {
        double current_alt = telemetry_tracker_->get_relative_altitude_m();
        std::cout << "Taking off... Current altitude: " << current_alt << "m" << std::endl;
        if (std::abs(current_alt - Config::HOVER_ALTITUDE_M) < 0.8) {
            std::cout << "Takeoff target altitude reached!" << std::endl;
            break;
        }
        sleep_for(seconds(1));
    }
    
    std::cout << "Hovering for 3 seconds..." << std::endl;
    sleep_for(seconds(3));
    return true;
}

void FlightController::run_waypoint_nav_auto() {
    std::cout << "\n--- Starting WAYPOINT_NAV_AUTO State ---\n";
    
    auto home_pos = telemetry_tracker_->get_gps_position();
    double target_abs_alt = home_pos.absolute_altitude_m + Config::HOVER_ALTITUDE_M;
    
    // Build waypoints for AUTO phase: Waypoint 1 (20m North) & Waypoint 2 (20m North, 20m East)
    auto wp1 = Utils::add_offset(home_pos, 20.0, 0.0);
    auto wp2 = Utils::add_offset(home_pos, 20.0, 20.0);
    
    nav_.clear_waypoints();
    nav_.add_waypoint(wp1);
    nav_.add_waypoint(wp2);
    
    while (nav_.has_waypoints()) {
        auto target_wp = nav_.get_current_waypoint();
        std::cout << "Navigating to Waypoint " << nav_.get_current_waypoint_index() + 1 
                  << " (Auto Action) -> Lat: " << target_wp.latitude_deg 
                  << ", Lon: " << target_wp.longitude_deg << std::endl;
                  
        Action::Result goto_res = action_->goto_location(target_wp.latitude_deg, target_wp.longitude_deg, target_abs_alt, 0.0f);
        if (goto_res != Action::Result::Success) {
            std::cerr << "goto_location failed: " << goto_res << std::endl;
            return;
        }
        
        // Wait until acceptance radius is reached
        while (true) {
            auto current_pos = telemetry_tracker_->get_gps_position();
            double dist = Utils::calculate_distance(current_pos, target_wp);
            std::cout << "Distance to waypoint: " << dist << "m, Alt: " << telemetry_tracker_->get_relative_altitude_m() << "m" << std::endl;
            
            if (nav_.is_waypoint_reached(current_pos, Config::WAYPOINT_ACCEPTANCE_RADIUS_M)) {
                std::cout << "--- Waypoint " << nav_.get_current_waypoint_index() + 1 << " Reached! ---\n";
                nav_.advance_waypoint();
                break;
            }
            sleep_for(seconds(1));
        }
    }
    
    std::cout << "Hovering for 2 seconds before RC override phase..." << std::endl;
    sleep_for(seconds(2));
}

void FlightController::run_waypoint_nav_rc_override() {
    std::cout << "\n--- Starting WAYPOINT_NAV_RC_OVERRIDE State ---\n";
    
    // Switch to STABILIZE mode using MavlinkPassthrough
    MavlinkPassthrough mavlink_passthrough(system_);
    MavlinkPassthrough::CommandLong cmd{};
    cmd.target_sysid = mavlink_passthrough.get_target_sysid();
    cmd.target_compid = mavlink_passthrough.get_target_compid();
    cmd.command = 176; // MAV_CMD_DO_SET_MODE
    cmd.param1 = 1.0f; // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
    cmd.param2 = 0.0f; // 0 for Copter STABILIZE
    
    MavlinkPassthrough::Result result = mavlink_passthrough.send_command_long(cmd);
    if (result != MavlinkPassthrough::Result::Success) {
        std::cerr << "Failed to set flight mode to STABILIZE: " << static_cast<int>(result) << std::endl;
        return;
    }
    std::cout << "Successfully switched flight mode to STABILIZE. Controller is now manual override." << std::endl;
    
    // Clear and build waypoints for RC override phase: Waypoint 3 (20m East of home) & Waypoint 4 (Home)
    nav_.clear_waypoints();
    auto home_pos = telemetry_tracker_->get_gps_position();
    auto wp3 = Utils::add_offset(home_pos, 0.0, 20.0);
    auto wp4 = home_pos;
    nav_.add_waypoint(wp3);
    nav_.add_waypoint(wp4);
    
    pid_alt_.reset();
    pid_yaw_.reset();
    pid_pitch_.reset();
    
    auto last_time = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);
    double target_alt = telemetry_tracker_->get_relative_altitude_m();
    std::cout << "Starting RC override phase. Maintaining hover altitude: " << target_alt << "m" << std::endl;
    
    while (nav_.has_waypoints()) {
        auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_time).count();
        last_time = now;
        
        auto current_pos = telemetry_tracker_->get_gps_position();
        double current_heading = telemetry_tracker_->get_heading_deg();
        double current_alt = telemetry_tracker_->get_relative_altitude_m();
        
        auto target_wp = nav_.get_current_waypoint();
        double distance_to_wp = Utils::calculate_distance(current_pos, target_wp);
        
        std::cout << "RC WP " << nav_.get_current_waypoint_index() + 3
                  << " -> Distance: " << distance_to_wp << "m | Heading: " << current_heading 
                  << "deg | Alt: " << current_alt << "m" << std::endl;
                  
        if (nav_.is_waypoint_reached(current_pos, Config::WAYPOINT_ACCEPTANCE_RADIUS_M)) {
            std::cout << "--- Waypoint " << nav_.get_current_waypoint_index() + 3 << " Reached! ---\n";
            nav_.advance_waypoint();
            if (!nav_.has_waypoints()) {
                break;
            }
            target_wp = nav_.get_current_waypoint();
            pid_yaw_.reset();
            pid_pitch_.reset();
        }
        
        // 1. Altitude (Throttle channel 3) control
        double throttle_effort = pid_alt_.calculate(target_alt, current_alt, dt);
        uint16_t throttle_pwm = static_cast<uint16_t>(1500.0 + throttle_effort);
        
        // 2. Heading (Yaw channel 4) control
        double target_bearing = Utils::calculate_bearing(current_pos, target_wp);
        double heading_error = target_bearing - current_heading;
        while (heading_error > 180.0) heading_error -= 360.0;
        while (heading_error < -180.0) heading_error += 360.0;
        
        double yaw_effort = pid_yaw_.calculate(heading_error, 0.0, dt);
        uint16_t yaw_pwm = static_cast<uint16_t>(1500.0 + yaw_effort);
        
        // 3. Forward Speed (Pitch channel 2) control
        // Pitch forward only if facing the target waypoint (heading error < 35 degrees)
        uint16_t pitch_pwm = 1500;
        if (std::abs(heading_error) < 35.0) {
            double pitch_effort = pid_pitch_.calculate(distance_to_wp, 0.0, dt);
            pitch_pwm = static_cast<uint16_t>(1500.0 + pitch_effort);
        }
        
        // Keep Roll channel 1 neutral
        uint16_t roll_pwm = 1500;
        
        std::cout << "RC Override inputs -> Roll: " << roll_pwm 
                  << " | Pitch: " << pitch_pwm 
                  << " | Throttle: " << throttle_pwm 
                  << " | Yaw: " << yaw_pwm << std::endl;
        
        rc_override_->send_override(roll_pwm, pitch_pwm, throttle_pwm, yaw_pwm);
        
        // Command loop rate is 10Hz
        sleep_for(std::chrono::milliseconds(100));
    }
    
    std::cout << "Releasing RC override control back to autopilot..." << std::endl;
    rc_override_->release_override();
}

bool FlightController::land_vehicle() {
    std::cout << "Switching flight mode to LAND..." << std::endl;
    
    const Action::Result land_res = action_->land();
    if (land_res != Action::Result::Success) {
        std::cerr << "Landing failed: " << land_res << std::endl;
        return false;
    }
    
    while (telemetry_tracker_->is_in_air()) {
        std::cout << "Landing... Altitude: " << telemetry_tracker_->get_relative_altitude_m() << "m" << std::endl;
        sleep_for(seconds(1));
    }
    
    std::cout << "Landed successfully!" << std::endl;
    return true;
}

void FlightController::run() {
    try {
        start_sitl();
        
        if (!connect_mavsdk()) {
            state_ = FlightState::FINISHED;
            return;
        }
        
        state_ = FlightState::ARMING;
        if (!arm_vehicle()) {
            state_ = FlightState::FINISHED;
            return;
        }
        
        state_ = FlightState::TAKEOFF;
        if (!takeoff_vehicle()) {
            state_ = FlightState::FINISHED;
            return;
        }
        
        state_ = FlightState::WAYPOINT_NAV_AUTO;
        run_waypoint_nav_auto();
        
        state_ = FlightState::WAYPOINT_NAV_RC_OVERRIDE;
        run_waypoint_nav_rc_override();
        
        state_ = FlightState::LANDING;
        land_vehicle();
        
        state_ = FlightState::FINISHED;
        std::cout << "Mission Finished successfully!" << std::endl;
        
    } catch (const std::exception& e) {
        std::cerr << "Unhandle exception in FlightController: " << e.what() << std::endl;
    }
}
