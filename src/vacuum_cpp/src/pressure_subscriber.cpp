#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    auto node = rclcpp::Node::make_shared("pressure_subscriber");
    auto logger = node->get_logger();

    auto subscription =
        node->create_subscription<std_msgs::msg::Float32>(
            "/vacuum_1",
            10,
            [logger](std_msgs::msg::Float32::ConstSharedPtr msg)
            {
                RCLCPP_INFO(
                    logger,
                    "Basinc: %.1f Pa",
                    static_cast<double>(msg->data)
                );
            }
        );

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
