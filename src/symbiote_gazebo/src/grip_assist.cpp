// Holds gripped objects to the clamp.
//
// The physics engine loses the friction between a block held in the clamp and a
// second block on top of it, so the upper one stays behind as if it lay on ice.
// This plugin fixes the named models to a link of the robot until told to let go.
// Whoever sends the names must first check that the clamp has really closed on
// them; models that are too far away are refused here.

#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/transport/Node.hh>

namespace symbiote_gazebo
{
class GripAssist
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemReset
{
public:
  void Configure(
    const gz::sim::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    link_name_ = sdf->Get<std::string>("link");
    max_distance_ = sdf->Get<double>("max_distance", max_distance_).first;
    const auto topic = sdf->Get<std::string>("topic", "grip").first;
    if (!node_.Subscribe(topic, &GripAssist::OnNames, this)) {
      gzerr << "GripAssist cannot subscribe to [" << topic << "]\n";
    }
  }

  void PreUpdate(
    const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (info.paused) {
      return;
    }
    std::optional<std::string> names;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      names.swap(names_);
    }
    if (!names) {
      return;
    }
    for (const auto joint : joints_) {
      ecm.RequestRemoveEntity(joint);
    }
    joints_.clear();

    const auto parent = model_.LinkByName(ecm, link_name_);
    const gz::sim::World world(gz::sim::worldEntity(ecm));
    std::istringstream list(*names);
    for (std::string name; list >> name; ) {
      const gz::sim::Model object(world.ModelByName(ecm, name));
      if (!object.Valid(ecm) || parent == gz::sim::kNullEntity) {
        gzerr << "GripAssist: cannot hold [" << name << "]\n";
        continue;
      }
      const auto child = object.CanonicalLink(ecm);
      const auto distance = gz::sim::worldPose(child, ecm).Pos().Distance(
        gz::sim::worldPose(parent, ecm).Pos());
      if (distance > max_distance_) {
        gzwarn << "GripAssist: [" << name << "] is out of reach\n";
        continue;
      }
      const auto joint = NewEntity(ecm);
      ecm.CreateComponent(
        joint, gz::sim::components::DetachableJoint({parent, child, "fixed"}));
      joints_.push_back(joint);
    }
  }

  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    names_.reset();
    for (const auto joint : joints_) {
      ecm.RequestRemoveEntity(joint);
    }
    joints_.clear();
  }

private:
  // After a reset, Gazebo may hand out entity numbers a second time, but its physics
  // still remembers the joint that had the number before and ignores the new one.
  gz::sim::Entity NewEntity(gz::sim::EntityComponentManager & ecm)
  {
    auto entity = ecm.CreateEntity();
    while (entity <= newest_) {
      ecm.RequestRemoveEntity(entity);
      entity = ecm.CreateEntity();
    }
    newest_ = entity;
    return entity;
  }

  void OnNames(const gz::msgs::StringMsg & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    names_ = msg.data();
  }

  gz::sim::Model model_;
  std::string link_name_;
  double max_distance_{0.45};
  std::vector<gz::sim::Entity> joints_;
  gz::sim::Entity newest_{0};

  std::mutex mutex_;
  std::optional<std::string> names_;
  // Last, so it stops calling back before the members above are destroyed.
  gz::transport::Node node_;
};
}  // namespace symbiote_gazebo

GZ_ADD_PLUGIN(
  symbiote_gazebo::GripAssist, gz::sim::System,
  symbiote_gazebo::GripAssist::ISystemConfigure,
  symbiote_gazebo::GripAssist::ISystemPreUpdate,
  symbiote_gazebo::GripAssist::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(symbiote_gazebo::GripAssist, "symbiote_gazebo::GripAssist")
