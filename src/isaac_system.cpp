#include "feedback.hpp"

#include <atomic>
#include <limits>
#include <mutex>
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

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
    const auto& parameters = get_hardware_info().hardware_parameters;
    timeout_ms_ = parameters.count("feedback_timeout_ms") ?
      std::stoi(parameters.at("feedback_timeout_ms")) : kDefaultTimeoutMs;
    if (timeout_ms_ <= 0)
    {
      RCLCPP_ERROR(get_logger(), "feedback_timeout_ms must be positive");
      return CallbackReturn::ERROR;
    }
    lower_.assign(names_.size(), -std::numeric_limits<double>::infinity());
    upper_.assign(names_.size(), std::numeric_limits<double>::infinity());
    for (std::size_t i = 0; i < names_.size(); ++i)
    {
      const auto limit = get_hardware_info().limits.find(names_[i]);
      if (limit != get_hardware_info().limits.end() && limit->second.has_position_limits)
      {
        lower_[i] = limit->second.min_position;
        upper_[i] = limit->second.max_position;
      }
    }
    last_stamp_.reset();
    arm_cmd_seen_ = false;
    auto node = get_node();
    publisher_ = node->create_publisher<JointState>("/robot1/joint_command", 1);
    subscriber_ = node->create_subscription<JointState>(
      "/robot1/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](const JointState& message) {
        auto sample = map_feedback(names_, message.name, message.position, Clock::now());
        if (!sample)
          return;
        const std::scoped_lock lock(mutex_);
        const std::int64_t stamp = static_cast<std::int64_t>(message.header.stamp.sec) *
          1000000000LL + message.header.stamp.nanosec;
        bool rewound = false;
        if (!is_new_stamp(last_stamp_, stamp, rewound))
          return;  // frozen frame: do not refresh the freshness clock
        if (rewound)
          RCLCPP_WARN(get_logger(), "robot1 feedback stamp went backwards (simulation reset?)");
        feedback_ = std::move(sample);
      });
    // Any /robot1/arm_cmd traffic means the ArmTask path may be moving the same arm.
    arm_cmd_subscriber_ = node->create_subscription<std_msgs::msg::String>(
      "/robot1/arm_cmd", 10, [this](const std_msgs::msg::String&) { arm_cmd_seen_ = true; });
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
    // Our own publisher counts as one.
    if (get_node()->count_publishers("/robot1/joint_command") > 1)
    {
      RCLCPP_ERROR(get_logger(), "Another publisher drives /robot1/joint_command; refusing to activate");
      return CallbackReturn::ERROR;
    }
    if (get_node()->count_publishers("/robot1/arm_cmd") > 0)
      RCLCPP_WARN(get_logger(), "/robot1/arm_cmd has publishers (pick_place_server?). Make sure "
                  "no arm task is running; any arm_cmd message while active stops this hardware");
    arm_cmd_seen_ = false;
    checks_ = 0;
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
    if (get_lifecycle_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
    {
      if (arm_cmd_seen_)
      {
        RCLCPP_ERROR(get_logger(), "/robot1/arm_cmd traffic while trajectory hardware is active");
        return Result::ERROR;
      }
      if (++checks_ % 100 == 0 && get_node()->count_publishers("/robot1/joint_command") > 1)
      {
        RCLCPP_ERROR(get_logger(), "Another publisher on /robot1/joint_command");
        return Result::ERROR;
      }
    }
    if (!fresh(feedback_, Clock::now(), timeout_ms_))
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
      if (!fresh(feedback_, Clock::now(), timeout_ms_))
        return Result::ERROR;
    }
    command_.header.stamp = time;
    for (std::size_t i = 0; i < handles_.size(); ++i)
    {
      const double value = get_command<double>(handles_[i]);
      if (!within_limits(value, lower_[i], upper_[i]))
      {
        RCLCPP_ERROR(get_logger(), "Command %f for %s outside URDF limits [%f, %f] or not finite",
                     value, names_[i].c_str(), lower_[i], upper_[i]);
        return Result::ERROR;
      }
      command_.position[i] = value;
    }
    publisher_->publish(command_);
    return Result::OK;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override
  {
    subscriber_.reset();
    arm_cmd_subscriber_.reset();
    publisher_.reset();
    const std::scoped_lock lock(mutex_);
    feedback_.reset();
    return CallbackReturn::SUCCESS;
  }

private:
  std::vector<std::string> names_;
  std::vector<std::string> handles_;
  std::vector<double> lower_, upper_;
  int timeout_ms_ = kDefaultTimeoutMs;
  std::optional<std::int64_t> last_stamp_;
  std::atomic<bool> arm_cmd_seen_{false};
  unsigned checks_ = 0;
  std::mutex mutex_;
  std::optional<Feedback> feedback_;
  JointState command_;
  rclcpp::Publisher<JointState>::SharedPtr publisher_;
  rclcpp::Subscription<JointState>::SharedPtr subscriber_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arm_cmd_subscriber_;
};
}

PLUGINLIB_EXPORT_CLASS(front_arm_isaac::JointTopicSystem, hardware_interface::SystemInterface)
