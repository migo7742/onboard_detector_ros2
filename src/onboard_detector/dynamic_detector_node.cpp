#include <rclcpp/rclcpp.hpp>
#include <onboard_detector/dynamicDetector.h>


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    auto detector = std::make_shared<onboardDetector::dynamicDetector>();
    detector->init();  // Initialize callbacks after shared_ptr is fully constructed

    RCLCPP_INFO(detector->get_logger(), "[dynamic_detector] node started");
    
    rclcpp::spin(detector);
    rclcpp::shutdown();

    return 0;
}
