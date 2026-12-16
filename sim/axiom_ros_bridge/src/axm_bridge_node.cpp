#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <actuator_msgs/msg/actuators.hpp>

extern "C" {
  // Tes headers C purs seront inclus ici dès qu'on connecte les structs
  // #include "axm_types.h"
}

class AxiomBridgeNode : public rclcpp::Node {
public:
  AxiomBridgeNode() : Node("axiom_bridge_node") {
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/axiom/imu", rclcpp::SensorDataQoS(),
      std::bind(&AxiomBridgeNode::imu_callback, this, std::placeholders::_1));

    motor_pub_ = this->create_publisher<actuator_msgs::msg::Actuators>(
      "/axiom/motor_speed", 10);

    RCLCPP_INFO(this->get_logger(), "Axiom-FC prêt : en attente du premier message IMU...");
  }

private:
  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // Mémoriser le temps de départ de la simulation
    if (!started_) {
      start_time_ = rclcpp::Time(msg->header.stamp);
      started_ = true;
    }

    double elapsed = (rclcpp::Time(msg->header.stamp) - start_time_).seconds();
    double speed = 0.0;

    if (elapsed < 2.0) {
      speed = 300.0; // Phase 1 : Ralenti au sol
    } else if (elapsed < 4.5) {
      speed = 850.0; // Phase 2 : Décollage vertical
    } else if (elapsed < 7.0) {
      speed = 730.0; // Phase 3 : Descente contrôlée
    } else {
      speed = 0.0;   // Phase 4 : Coupure moteurs
    }

    // Affichage télémétrie toutes les ~0.5s (125 itérations à 250 Hz)
    if (++tick_ % 125 == 0) {
      RCLCPP_INFO(this->get_logger(),
        "t=%.2fs | cmd=%.0f rad/s | accel_z=%.2f m/s² | gyro=(%.2f, %.2f, %.2f)",
        elapsed, speed,
        msg->linear_acceleration.z,
        msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    }

    actuator_msgs::msg::Actuators cmd;
    cmd.velocity = {speed, speed, speed, speed};
    motor_pub_->publish(cmd);
  }

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<actuator_msgs::msg::Actuators>::SharedPtr motor_pub_;
  rclcpp::Time start_time_;
  bool started_ = false;
  size_t tick_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AxiomBridgeNode>());
  rclcpp::shutdown();
  return 0;
}