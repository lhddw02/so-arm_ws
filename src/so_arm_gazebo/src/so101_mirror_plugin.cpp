// Copyright 2026 SO-ARM simulation contributors
// SPDX-License-Identifier: Apache-2.0

#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/Contact.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_msgs/msg/contacts_state.hpp>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <array>
#include <boost/weak_ptr.hpp>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace so_arm_gazebo
{
class So101MirrorPlugin : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    node_ = gazebo_ros::Node::Get(sdf);
    if (!node_) {
      gzerr << "SO101 mirror could not start its ROS node.\n";
      return;
    }
    for (std::size_t index = 0; index < kJointNames.size(); ++index) {
      joints_[index] = model->GetJoint(kJointNames[index]);
      if (!joints_[index]) {
        RCLCPP_ERROR(node_->get_logger(), "SO101 mirror is missing joint %s", kJointNames[index]);
        return;
      }
    }

    physics_ = sdf->Get<bool>("physics", false).first;
    arm_name_ = model->GetName();
    state_publisher_ = node_->create_publisher<JointState>(
      "/so101/gazebo_joint_states", rclcpp::QoS(1));
    scene_publisher_ = node_->create_publisher<std_msgs::msg::String>(
      "/so101/gazebo_scene", rclcpp::QoS(1).transient_local());
    std_msgs::msg::String scene_id;
    scene_id.data = sdf->Get<std::string>("scene_id", "").first;
    scene_publisher_->publish(scene_id);
    const auto world = model->GetWorld();
    if (physics_) {
      world->Physics()->GetContactManager()->SetNeverDropContacts(true);
      contacts_publisher_ = node_->create_publisher<Contacts>("/so101/contacts", rclcpp::QoS(1));
    }
    input_ = std::make_shared<Input>();
    subscription_ = node_->create_subscription<JointState>(
      "/so101/physical_joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [input = input_](const JointState & message) {
        const auto target = ReadTarget(message);
        if (target) {
          std::lock_guard<std::mutex> lock(input->mutex);
          input->pending = target;
        }
      });
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo &) { ApplyTarget(); });
    publish_ = gazebo::event::Events::ConnectWorldUpdateEnd(
      [this, weak_world = boost::weak_ptr<gazebo::physics::World>(world)]() {
        if (const auto active_world = weak_world.lock()) {
          PublishState(active_world);
        }
      });
    RCLCPP_INFO(node_->get_logger(), "SO101 mirror is listening on /so101/physical_joint_states (%s mode)",
      physics_ ? "collision physics" : "kinematic");
  }

  ~So101MirrorPlugin() override
  {
    publish_.reset();
    update_.reset();
    subscription_.reset();
  }

private:
  using JointState = sensor_msgs::msg::JointState;
  using Contacts = gazebo_msgs::msg::ContactsState;
  static constexpr std::array<const char *, 6> kJointNames{
    "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};
  using Positions = std::array<double, kJointNames.size()>;

  struct Input
  {
    std::mutex mutex;
    std::optional<Positions> pending;
  };

  static std::optional<Positions> ReadTarget(const JointState & message)
  {
    if (message.name.size() != kJointNames.size() ||
      message.position.size() != kJointNames.size())
    {
      return std::nullopt;
    }
    Positions target{};
    std::array<bool, kJointNames.size()> found{};
    for (std::size_t index = 0; index < message.name.size(); ++index) {
      const auto joint = std::find(kJointNames.begin(), kJointNames.end(), message.name[index]);
      if (joint == kJointNames.end()) {
        return std::nullopt;
      }
      const auto slot = joint - kJointNames.begin();
      const auto position = message.position[index];
      if (found[slot] || !std::isfinite(position)) {
        return std::nullopt;
      }
      found[slot] = true;
      target[slot] = position;
    }
    return target;
  }

  void ApplyTarget()
  {
    {
      std::lock_guard<std::mutex> lock(input_->mutex);
      if (input_->pending) {
        target_ = std::exchange(input_->pending, std::nullopt);
      }
    }
    // Keep the last target through a serial dropout. In physics mode, the
    // measured angles guide simulated actuators and the contact solver may
    // stop the arm short; only the legacy kinematic mode sets joint positions.
    if (!target_ && !physics_) {
      return;
    }
    constexpr double pi = 3.141592653589793;
    constexpr Positions stiffness{8.0, 8.0, 6.0, 3.0, 1.0, 0.6};
    constexpr Positions damping{0.1, 0.13, 0.09, 0.045, 0.02, 0.006};
    constexpr Positions max_torque{1.5, 2.0, 1.5, 0.7, 0.4, 0.25};
    for (std::size_t index = 0; index < joints_.size(); ++index) {
      const auto & joint = joints_[index];
      const auto desired = target_ ? (*target_)[index] : 0.0;
      if (physics_) {
        const auto error = std::clamp(desired, -pi, pi) - joint->Position(0);
        const auto torque = stiffness[index] * error - damping[index] * joint->GetVelocity(0);
        joint->SetForce(0, std::clamp(torque, -max_torque[index], max_torque[index]));
      } else if (std::abs(joint->Position(0) - desired) > 1e-9) {
        joint->SetPosition(0, desired, true);
        joint->SetVelocity(0, 0.0);
      }
    }
  }

  static geometry_msgs::msg::Vector3 RosVector(const ignition::math::Vector3d & vector)
  {
    geometry_msgs::msg::Vector3 result;
    result.x = vector.X();
    result.y = vector.Y();
    result.z = vector.Z();
    return result;
  }

  void PublishContacts(const gazebo::physics::WorldPtr & world, const JointState & joints)
  {
    Contacts message;
    message.header = joints.header;
    const auto * manager = world->Physics()->GetContactManager();
    const auto count = manager->GetContactCount();
    for (unsigned int index = 0; index < count; ++index) {
      const auto * contact = manager->GetContact(index);
      if (!contact || !contact->collision1 || !contact->collision2 || contact->count <= 0) {
        continue;
      }
      const auto first_model = contact->collision1->GetModel();
      const auto second_model = contact->collision2->GetModel();
      const bool arm_first = first_model && first_model->GetName() == arm_name_;
      const bool arm_second = second_model && second_model->GetName() == arm_name_;
      if (arm_first == arm_second) {
        continue;
      }
      const auto * arm = arm_first ? contact->collision1 : contact->collision2;
      const auto * other = arm_first ? contact->collision2 : contact->collision1;
      gazebo_msgs::msg::ContactState state;
      state.collision1_name = arm->GetScopedName();
      state.collision2_name = other->GetScopedName();
      ignition::math::Vector3d total_force(0, 0, 0);
      ignition::math::Vector3d total_torque(0, 0, 0);
      for (int point = 0; point < contact->count; ++point) {
        const auto & wrench = contact->wrench[point];
        const auto & force = arm_first ? wrench.body1Force : wrench.body2Force;
        const auto & torque = arm_first ? wrench.body1Torque : wrench.body2Torque;
        geometry_msgs::msg::Wrench ros_wrench;
        ros_wrench.force = RosVector(force);
        ros_wrench.torque = RosVector(torque);
        total_force += force;
        total_torque += torque;
        state.wrenches.push_back(ros_wrench);
        state.contact_positions.push_back(RosVector(contact->positions[point]));
        state.contact_normals.push_back(RosVector(
            arm_first ? contact->normals[point] : -contact->normals[point]));
        state.depths.push_back(contact->depths[point]);
      }
      state.total_wrench.force = RosVector(total_force);
      state.total_wrench.torque = RosVector(total_torque);
      message.states.push_back(std::move(state));
    }
    contacts_publisher_->publish(message);
  }

  void PublishState(const gazebo::physics::WorldPtr & world)
  {
    const auto sim_time = world->SimTime();
    if (sim_time >= last_publish_ && (sim_time - last_publish_).Double() < 0.02) {
      return;
    }
    JointState message;
    message.header.stamp.sec = sim_time.sec;
    message.header.stamp.nanosec = sim_time.nsec;
    message.header.frame_id = "world";
    message.name.assign(kJointNames.begin(), kJointNames.end());
    message.position.reserve(joints_.size());
    for (const auto & joint : joints_) {
      message.position.push_back(joint->Position(0));
    }
    state_publisher_->publish(message);
    if (physics_) {
      PublishContacts(world, message);
    }
    last_publish_ = sim_time;
  }

  std::array<gazebo::physics::JointPtr, kJointNames.size()> joints_;
  std::shared_ptr<Input> input_;
  std::optional<Positions> target_;
  bool physics_{false};
  std::string arm_name_;
  gazebo::common::Time last_publish_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Subscription<JointState>::SharedPtr subscription_;
  rclcpp::Publisher<JointState>::SharedPtr state_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr scene_publisher_;
  rclcpp::Publisher<Contacts>::SharedPtr contacts_publisher_;
  gazebo::event::ConnectionPtr update_;
  gazebo::event::ConnectionPtr publish_;
};

GZ_REGISTER_MODEL_PLUGIN(So101MirrorPlugin)
}  // namespace so_arm_gazebo
