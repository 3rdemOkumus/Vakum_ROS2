#include <chrono>
#include <cmath>
#include <optional>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("pressure_difference_node");
    auto logger = node->get_logger();

    // Bos optional: bu sensor henuz veri gondermedi.
    std::optional<float> p1;
    std::optional<float> p2;

    auto publisher = node->create_publisher<std_msgs::msg::Float32>(
        "/pressure_difference", 10);

    auto sub1 = node->create_subscription<std_msgs::msg::Float32>(
        "/vacuum_1", 10,
        [&p1](std_msgs::msg::Float32::ConstSharedPtr msg) {
            if (std::isfinite(msg->data) && msg->data >= 0.0f) {
                p1 = msg->data;
            } else {
                p1.reset();
            }
        });

    auto sub2 = node->create_subscription<std_msgs::msg::Float32>(
        "/vacuum_2", 10,
        [&p2](std_msgs::msg::Float32::ConstSharedPtr msg) {
            if (std::isfinite(msg->data) && msg->data >= 0.0f) {
                p2 = msg->data;
            } else {
                p2.reset();
            }
        });

    // Egitim ornegi: son alinan iki deger, 2 Hz hesaplama.
    // Veri yasini kontrol ETMEZ; gercek guvenlik kontrolu degildir.
    auto timer = node->create_wall_timer(
        std::chrono::milliseconds(500),
        [&p1, &p2, publisher, logger]() {
            if (!p1 || !p2) {
                RCLCPP_INFO(logger, "Iki sensorden de veri bekleniyor.");
                return;
            }

            std_msgs::msg::Float32 msg;
            msg.data = std::abs(*p1 - *p2);
            publisher->publish(msg);

            RCLCPP_INFO(logger, "P1: %.1f Pa | P2: %.1f Pa | Fark: %.1f Pa",
                static_cast<double>(*p1),
                static_cast<double>(*p2),
                static_cast<double>(msg.data));
        });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
