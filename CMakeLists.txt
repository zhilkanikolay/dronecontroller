cmake_minimum_required(VERSION 3.10)
project(DroneController VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(MAVSDK REQUIRED)

set(SOURCES
    src/main.cpp
    src/FlightController.cpp
    src/Navigation.cpp
    src/RCOverride.cpp
    src/PID.cpp
    src/Telemetry.cpp
    src/Utils.cpp
)

add_executable(drone_controller ${SOURCES})
target_link_libraries(drone_controller PRIVATE MAVSDK::mavsdk)
