#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/twist.hpp>


namespace:

class XboxNode : rclcpp::Node 
{
public:
    explicit XboxNode(
        const std::string& controller = "/joy"
    ) ::rclcpp::Node("xbox_node");
private:
    

    
};



