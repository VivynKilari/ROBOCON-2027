// Holonomic drive for a robot without modelled wheel modules.
//
// Follows a body velocity command (x, y, yaw rate) by pushing the robot with a
// limited force, and only while its wheels (the sphere collisions of the model)
// touch something. The push acts at the height of the wheels, below the robot's
// centre of mass, as it would with real wheels. Gravity and
// collisions are left to the physics engine, so the robot cannot fly, climb
// walls or push without limit.

#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/transport/Node.hh>
#include <sdf/Sphere.hh>

namespace symbiote_gazebo
{
using gz::math::Vector3d;

class HolonomicDrive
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
    link_name_ = sdf->Get<std::string>("link", link_name_).first;
    max_force_ = sdf->Get<double>("max_force", max_force_).first;
    max_torque_ = sdf->Get<double>("max_torque", max_torque_).first;
    max_accel_ = sdf->Get<double>("max_acceleration", max_accel_).first;
    max_yaw_accel_ = sdf->Get<double>("max_yaw_acceleration", max_yaw_accel_).first;
    gain_ = sdf->Get<double>("gain", gain_).first;
    timeout_ = sdf->Get<double>("timeout", timeout_).first;
    const auto topic = sdf->Get<std::string>("topic", "cmd_vel").first;
    if (!node_.Subscribe(topic, &HolonomicDrive::OnCommand, this)) {
      gzerr << "HolonomicDrive cannot subscribe to [" << topic << "]\n";
    }
    FindLink(ecm);
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused || (!link_.Valid(ecm) && !FindLink(ecm))) {
      return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (dt <= 0.0) {
      return;
    }
    const auto pose = link_.WorldPose(ecm);
    const auto spin = link_.WorldAngularVelocity(ecm);
    if (!pose || !spin) {
      return;
    }
    const Vector3d up = pose->Rot().RotateVector(Vector3d::UnitZ);

    // The whole robot: mass, centre of mass, and inertia about its up axis.
    double mass = 0.0;
    Vector3d com;
    for (const auto & part : parts_) {
      if (const auto inertial = part.WorldInertial(ecm)) {
        mass += inertial->MassMatrix().Mass();
        com += inertial->MassMatrix().Mass() * inertial->Pose().Pos();
      }
    }
    com /= mass;
    double inertia = 0.0;
    for (const auto & part : parts_) {
      if (const auto inertial = part.WorldInertial(ecm)) {
        const Vector3d arm = up.Cross(inertial->Pose().Pos() - com);
        inertia += up.Dot(inertial->Moi() * up) +
          inertial->MassMatrix().Mass() * arm.SquaredLength();
      }
    }
    const auto velocity = link_.WorldLinearVelocity(
      ecm, pose->Rot().RotateVectorReverse(com - pose->Pos()));
    if (!velocity) {
      return;
    }

    Vector3d target_linear;
    double target_yaw = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (fresh_) {
        command_time_ = now;
        fresh_ = false;
      }
      if (now - command_time_ <= timeout_) {
        target_linear = command_linear_;
        target_yaw = command_yaw_;
      }
    }
    const auto ground = Ground(ecm, up);
    if (!ground) {
      setpoint_linear_ = Vector3d::Zero;
      setpoint_yaw_ = 0.0;
      return;
    }

    // Ramp the setpoint so the robot speeds up and stops smoothly.
    Vector3d step = target_linear - setpoint_linear_;
    if (step.Length() > max_accel_ * dt) {
      step = step.Normalized() * max_accel_ * dt;
    }
    setpoint_linear_ += step;
    setpoint_yaw_ += std::clamp(
      target_yaw - setpoint_yaw_, -max_yaw_accel_ * dt, max_yaw_accel_ * dt);

    // While blocked, the setpoint must not run ahead of the real speed, or the robot
    // would keep pushing for a while after the command is reversed.
    const Vector3d speed = pose->Rot().RotateVectorReverse(*velocity);
    const Vector3d lead = setpoint_linear_ - Vector3d(speed.X(), speed.Y(), 0.0);
    const double max_lead = max_force_ / (mass * gain_);
    if (lead.Length() > max_lead) {
      setpoint_linear_ -= lead - lead.Normalized() * max_lead;
    }

    // Act in the plane of the wheels only, and carry the robot's own weight on slopes.
    const auto gravity = gz::sim::World(gz::sim::worldEntity(ecm)).Gravity(ecm)
      .value_or(Vector3d(0, 0, -9.8));
    Vector3d force =
      mass * (gain_ * (pose->Rot().RotateVector(setpoint_linear_) - *velocity) - gravity);
    force -= up * force.Dot(up);
    if (force.Length() > max_force_) {
      force = force.Normalized() * max_force_;
    }
    const double torque = std::clamp(
      inertia * gain_ * (setpoint_yaw_ - spin->Dot(up)), -max_torque_, max_torque_);

    // Under the centre of mass, level with the wheels that touch.
    const Vector3d point = com + up * (*ground - com.Dot(up));
    link_.AddWorldWrench(
      ecm, force, (point - pose->Pos()).Cross(force) + up * torque);
  }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command_linear_ = Vector3d::Zero;
      command_yaw_ = 0.0;
      command_time_ = 0.0;
      fresh_ = false;
    }
    setpoint_linear_ = Vector3d::Zero;
    setpoint_yaw_ = 0.0;
    FindLink(ecm);
  }

private:
  void OnCommand(const gz::msgs::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    command_linear_.Set(msg.linear().x(), msg.linear().y(), 0.0);
    command_yaw_ = msg.angular().z();
    fresh_ = true;
  }

  bool FindLink(gz::sim::EntityComponentManager & ecm)
  {
    wheels_.clear();
    link_ = gz::sim::Link(model_.LinkByName(ecm, link_name_));
    if (!link_.Valid(ecm)) {
      return false;
    }
    link_.EnableVelocityChecks(ecm);
    parts_.clear();
    for (const auto part : model_.Links(ecm)) {
      parts_.emplace_back(part);
      for (const auto collision : parts_.back().Collisions(ecm)) {
        const auto shape = ecm.Component<gz::sim::components::Geometry>(collision);
        if (!shape || shape->Data().Type() != sdf::GeometryType::SPHERE) {
          continue;
        }
        wheels_.push_back(collision);
        // Asks the physics system to report this collision's contacts.
        if (!ecm.Component<gz::sim::components::ContactSensorData>(collision)) {
          ecm.CreateComponent(collision, gz::sim::components::ContactSensorData());
        }
      }
    }
    if (wheels_.empty()) {
      gzerr << "HolonomicDrive: no sphere collision on this model, the robot will not move\n";
    }
    return true;
  }

  /// Height, along up, at which the wheels touch; nothing if none does.
  std::optional<double> Ground(
    const gz::sim::EntityComponentManager & ecm, const Vector3d & up) const
  {
    double sum = 0.0;
    int count = 0;
    for (const auto wheel : wheels_) {
      const auto contacts = ecm.Component<gz::sim::components::ContactSensorData>(wheel);
      if (contacts && contacts->Data().contact_size() > 0) {
        const auto shape = ecm.Component<gz::sim::components::Geometry>(wheel);
        sum += gz::sim::worldPose(wheel, ecm).Pos().Dot(up) -
          shape->Data().SphereShape()->Radius();
        ++count;
      }
    }
    return count ? std::optional<double>(sum / count) : std::nullopt;
  }

  gz::sim::Model model_;
  gz::sim::Link link_;
  std::vector<gz::sim::Link> parts_;
  std::vector<gz::sim::Entity> wheels_;
  std::string link_name_{"base_link"};
  double max_force_{150.0};
  double max_torque_{40.0};
  double max_accel_{2.5};
  double max_yaw_accel_{8.0};
  double gain_{10.0};
  double timeout_{0.5};

  Vector3d setpoint_linear_;
  double setpoint_yaw_{0.0};

  std::mutex mutex_;
  Vector3d command_linear_;
  double command_yaw_{0.0};
  double command_time_{0.0};
  bool fresh_{false};
  // Last, so it stops calling back before the members above are destroyed.
  gz::transport::Node node_;
};
}  // namespace symbiote_gazebo

GZ_ADD_PLUGIN(
  symbiote_gazebo::HolonomicDrive, gz::sim::System,
  symbiote_gazebo::HolonomicDrive::ISystemConfigure,
  symbiote_gazebo::HolonomicDrive::ISystemPreUpdate,
  symbiote_gazebo::HolonomicDrive::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(symbiote_gazebo::HolonomicDrive, "symbiote_gazebo::HolonomicDrive")
