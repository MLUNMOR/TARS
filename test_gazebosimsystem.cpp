#include <gz_ros2_control/gz_system.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <iostream>

int main() {
    std::cout << "Testing GazeboSimSystem instantiation..." << std::endl;

    try {
        gz_ros2_control::GazeboSimSystem system;
        std::cout << "SUCCESS: GazeboSimSystem instantiated!" << std::endl;

        hardware_interface::HardwareInfo info;
        info.hardware_parameters["plugin"] = "test";

        auto ret = system.on_init(info);
        std::cout << "on_init returned: " << static_cast<int>(ret) << std::endl;

        return 0;
    } catch (const std::exception& e) {
        std::cerr << "EXCEPTION: " << e.what() << std::endl;
        return 1;
    } catch (...) {
        std::cerr << "UNKNOWN EXCEPTION" << std::endl;
        return 1;
    }
}