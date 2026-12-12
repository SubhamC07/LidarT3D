#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/Joint.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/msgs/double.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace nodding_lidar
{
class LinkageSystem final : public ignition::gazebo::System,
                            public ignition::gazebo::ISystemConfigure,
                            public ignition::gazebo::ISystemPreUpdate
{
  public: void Configure(
      const ignition::gazebo::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &,
      ignition::gazebo::EntityComponentManager &_ecm,
      ignition::gazebo::EventManager &) override
  {
    ignition::gazebo::Model model(_entity);
    const std::array<std::string, 3> names{
      "pinion_joint", "crank_joint", "rod_visual_joint"};
    for (const auto &name : names)
    {
      const auto entity = model.JointByName(_ecm, name);
      if (entity == ignition::gazebo::kNullEntity)
      {
        ignerr << "Nodding lidar linkage is missing joint [" << name << "]\n";
        return;
      }
      this->joints.emplace_back(entity);
      this->joints.back().EnablePositionCheck(_ecm);
      this->joints.back().EnableVelocityCheck(_ecm);
    }

    const std::array<std::string, 3> topics{
      "/model/nodding_lidar/pinion_joint/cmd_pos",
      "/model/nodding_lidar/crank_joint/cmd_pos",
      "/model/nodding_lidar/rod_visual_joint/cmd_pos"};
    for (std::size_t i = 0; i < topics.size(); ++i)
    {
      std::function<void(const ignition::msgs::Double &)> callback =
          [this, i](const ignition::msgs::Double &_msg)
          {
            if (!std::isfinite(_msg.data()))
              return;
            std::lock_guard<std::mutex> lock(this->mutex);
            this->positions[i] = _msg.data();
            this->received[i] = true;
          };
      const bool subscribed =
          this->node.Subscribe<ignition::msgs::Double>(topics[i], callback);
      if (!subscribed)
      {
        ignerr << "Nodding lidar linkage failed to subscribe to ["
               << topics[i] << "]\n";
        return;
      }
    }
    this->configured = true;
  }

  public: void PreUpdate(
      const ignition::gazebo::UpdateInfo &,
      ignition::gazebo::EntityComponentManager &_ecm) override
  {
    if (!this->configured)
      return;

    std::array<double, 3> targets;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      if (!std::all_of(this->received.begin(), this->received.end(),
                       [](bool value) { return value; }))
        return;
      targets = this->positions;
    }

    for (std::size_t i = 0; i < this->joints.size(); ++i)
    {
      const auto position = this->joints[i].Position(_ecm);
      const auto velocity = this->joints[i].Velocity(_ecm);
      if (!position || position->empty() || !velocity || velocity->empty() ||
          !std::isfinite(position->front()) ||
          !std::isfinite(velocity->front()))
      {
        ignerr << "Nodding lidar linkage cannot read state for joint ["
                 << this->joints[i].Name(_ecm).value_or("<unknown>") << "]\n";
        this->configured = false;
        return;
      }

      const double force = std::clamp(
        5.0 * (targets[i] - position->front()) -
        0.02 * velocity->front(), -2.0, 2.0);
      this->joints[i].SetForce(_ecm, std::vector<double>{force});
    }
  }

  private: ignition::transport::Node node;
  private: std::vector<ignition::gazebo::Joint> joints;
  private: std::array<double, 3> positions{};
  private: std::array<bool, 3> received{};
  private: std::mutex mutex;
  private: bool configured{false};
};
}

IGNITION_ADD_PLUGIN(
    nodding_lidar::LinkageSystem,
    ignition::gazebo::System,
    ignition::gazebo::ISystemConfigure,
    ignition::gazebo::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(nodding_lidar::LinkageSystem, "nodding_lidar::LinkageSystem")
