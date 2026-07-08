#include "FlightController.h"
#include <iostream>

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "      DroneController E2E Autopilot     " << std::endl;
    std::cout << "========================================" << std::endl;

    FlightController controller;
    controller.run();

    std::cout << "========================================" << std::endl;
    std::cout << "          Mission Execution End         " << std::endl;
    std::cout << "========================================" << std::endl;
    
    return 0;
}
