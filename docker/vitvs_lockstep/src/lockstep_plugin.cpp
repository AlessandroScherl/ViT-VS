// Gazebo system plugin: service /vitvs/step_world pauses the world, advances it by exactly the requested number of
// physics steps as fast as possible, and answers with the simulated time reached. With gzserver --lockstep the
// cameras are rendered at their own rate in simulated time, so the result does not depend on the computer's speed.
#include <memory>

#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <ros/spinner.h>

#include <vitvs_lockstep/StepWorld.h>

namespace gazebo
{
class LockstepPlugin : public SystemPlugin
{
public:
  ~LockstepPlugin() override
  {
    if (spinner_)
      spinner_->stop();
  }

  void Load(int, char **) override
  {
    created_ = event::Events::ConnectWorldCreated([this](const std::string &name) { this->OnWorld(name); });
  }

private:
  void OnWorld(const std::string &name)
  {
    world_ = physics::get_world(name);
    node_.reset(new ros::NodeHandle("vitvs"));
    node_->setCallbackQueue(&queue_);
    service_ = node_->advertiseService("step_world", &LockstepPlugin::OnStep, this);
    spinner_.reset(new ros::AsyncSpinner(1, &queue_));
    spinner_->start();
  }

  bool OnStep(vitvs_lockstep::StepWorld::Request &request, vitvs_lockstep::StepWorld::Response &response)
  {
    if (!world_->IsPaused())
      world_->SetPaused(true);
    world_->Physics()->SetRealTimeUpdateRate(0.0);
    if (request.steps > 0)
      world_->Step(request.steps);
    response.sim_time = world_->SimTime().Double();
    return true;
  }

  event::ConnectionPtr created_;
  physics::WorldPtr world_;
  std::unique_ptr<ros::NodeHandle> node_;
  ros::CallbackQueue queue_;
  ros::ServiceServer service_;
  std::unique_ptr<ros::AsyncSpinner> spinner_;
};

GZ_REGISTER_SYSTEM_PLUGIN(LockstepPlugin)
}  // namespace gazebo
