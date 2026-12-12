#include "feedback.hpp"

#include <mutex>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace front_arm_isaac
{
using JointState = sensor_msgs::msg::JointState;
using Result = hardware_interface::return_type;

class JointTopicSystem : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override
  {
    names_.clear();
    handles_.clear();
    command_ = JointState{};
    for (const auto& joint : get_hardware_info().joints)
    {
      names_.push_back(joint.name);
      handles_.push_back(joint.name + "/position");
    }
    command_.name = names_;
    command_.position.resize(names_.size());
    auto node = get_node();
    publisher_ = node->create_publisher<JointState>("/robot1/joint_command", 1);
    subscriber_ = node->create_subscription<JointState>(
      "/robot1/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](const JointState& message) {
        auto sample = map_feedback(names_, message.name, message.position, Clock::now());
        if (sample)
        {
          const std::scoped_lock lock(mutex_);
          feedback_ = std::move(sample);
        }
      });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override
  {
    const std::scoped_lock lock(mutex_);
    if (!fresh(feedback_, Clock::now()))
    {
      RCLCPP_ERROR(get_logger(), "No fresh robot1 feedback; activate after Isaac enters Play");
      return CallbackReturn::ERROR;
    }
    for (std::size_t i = 0; i < handles_.size(); ++i)
    {
      set_state(handles_[i], feedback_->positions[i]);
      set_command(handles_[i], feedback_->positions[i]);
    }
    return CallbackReturn::SUCCESS;
  }

  Result read(const rclcpp::Time&, const rclcpp::Duration&) override
  {
    const std::scoped_lock lock(mutex_);
    if (!fresh(feedback_, Clock::now()))
    {
      if (get_lifecycle_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        RCLCPP_ERROR(get_logger(), "robot1 feedback stale; deactivating trajectory hardware");
        return Result::ERROR;
      }
      return Result::OK;
    }
    for (std::size_t i = 0; i < handles_.size(); ++i)
      set_state(handles_[i], feedback_->positions[i]);
    return Result::OK;
  }

  Result write(const rclcpp::Time& time, const rclcpp::Duration&) override
  {
    if (get_lifecycle_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      return Result::OK;
    {
      const std::scoped_lock lock(mutex_);
      if (!fresh(feedback_, Clock::now()))
        return Result::ERROR;
    }
    command_.header.stamp = time;
    for (std::size_t i = 0; i < handles_.size(); ++i)
    {
      const double value = get_command<double>(handles_[i]);
      if (!std::isfinite(value))
        return Result::ERROR;
      command_.position[i] = value;
    }
    publisher_->publish(command_);
    return Result::OK;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override
  {
    subscriber_.reset();
    publisher_.reset();
    const std::scoped_lock lock(mutex_);
    feedback_.reset();
    return CallbackReturn::SUCCESS;
  }

private:
  std::vector<std::string> names_;
  std::vector<std::string> handles_;
  std::mutex mutex_;
  std::optional<Feedback> feedback_;
  JointState command_;
  rclcpp::Publisher<JointState>::SharedPtr publisher_;
  rclcpp::Subscription<JointState>::SharedPtr subscriber_;
};
}

PLUGINLIB_EXPORT_CLASS(front_arm_isaac::JointTopicSystem, hardware_interface::SystemInterface)
