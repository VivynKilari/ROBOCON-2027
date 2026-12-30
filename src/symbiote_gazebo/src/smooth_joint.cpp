// Moves one joint to a commanded position, speeding up and slowing down at a
// limited rate, as a motor with a motion profile does. Gazebo's own position
// controller starts and stops at once, which throws off what the robot carries.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/double.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

namespace symbiote_gazebo
{
class SmoothJoint
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemReset
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    name_ = sdf->Get<std::string>("joint_name");
    max_speed_ = sdf->Get<double>("speed", max_speed_).first;
    max_acceleration_ = sdf->Get<double>("acceleration", max_acceleration_).first;
    const auto topic = sdf->Get<std::string>("topic", "joint/" + name_).first;
    if (!node_.Subscribe(topic, &SmoothJoint::OnTarget, this)) {
      gzerr << "SmoothJoint cannot subscribe to [" << topic << "]\n";
    }
    FindJoint(ecm);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused || (!joint_.Valid(ecm) && !FindJoint(ecm))) {
      return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    const auto position = joint_.Position(ecm);
    if (dt <= 0.0 || !position || position->empty()) {
      return;
    }
    double target;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      target = target_;
    }
    const double error = target - position->front();
    // The fastest speed from which it can still stop at the target.
    const double stopping = std::sqrt(2.0 * max_acceleration_ * std::abs(error));
    const double wanted = std::copysign(
      std::min({max_speed_, stopping, std::abs(error) / dt}), error);
    const double change = max_acceleration_ * dt;
    speed_ += std::clamp(wanted - speed_, -change, change);
    if (std::abs(error) < change * dt) {
      speed_ = error / dt;
    }
    joint_.SetVelocity(ecm, {speed_});
  }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_ = 0.0;
    speed_ = 0.0;
    FindJoint(ecm);
  }

private:
  void OnTarget(const gz::msgs::Double & msg)
  {
    if (std::isfinite(msg.data())) {
      std::lock_guard<std::mutex> lock(mutex_);
      target_ = msg.data();
    }
  }

  bool FindJoint(gz::sim::EntityComponentManager & ecm)
  {
    joint_ = gz::sim::Joint(model_.JointByName(ecm, name_));
    if (!joint_.Valid(ecm)) {
      return false;
    }
    joint_.EnablePositionCheck(ecm);
    return true;
  }

  gz::sim::Model model_;
  gz::sim::Joint joint_;
  std::string name_;
  double max_speed_{0.5};
  double max_acceleration_{1.0};
  double speed_{0.0};

  std::mutex mutex_;
  double target_{0.0};
  // Last, so it stops calling back before the members above are destroyed.
  gz::transport::Node node_;
};
}  // namespace symbiote_gazebo

GZ_ADD_PLUGIN(
  symbiote_gazebo::SmoothJoint, gz::sim::System,
  symbiote_gazebo::SmoothJoint::ISystemConfigure,
  symbiote_gazebo::SmoothJoint::ISystemPreUpdate,
  symbiote_gazebo::SmoothJoint::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(symbiote_gazebo::SmoothJoint, "symbiote_gazebo::SmoothJoint")
