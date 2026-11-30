// Keeps a contact-free collision body at an actor's position. Gazebo actors have no
// collision geometry, so without this body a ray LiDAR cannot detect them. MIT license.
#include <functional>
#include <string>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace following_study {
class LidarBodyPlugin : public gazebo::ModelPlugin {
  gazebo::physics::ModelPtr model_;
  gazebo::physics::ModelPtr actor_;
  gazebo::event::ConnectionPtr connection_;
  std::string name_;
  double z_{0};

 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    z_ = model->WorldPose().Pos().Z();
    name_ = sdf->Get<std::string>("actor", "").first;
    if (name_.empty()) { gzerr << "LidarBodyPlugin requires <actor>\n"; return; }
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&LidarBodyPlugin::Update, this));
  }

  void Update() {
    if (!actor_) actor_ = model_->GetWorld()->ModelByName(name_);
    if (!actor_) return;
    const auto p = actor_->WorldPose().Pos();
    model_->SetWorldPose(ignition::math::Pose3d(p.X(), p.Y(), z_, 0, 0, 0));
  }
};
GZ_REGISTER_MODEL_PLUGIN(LidarBodyPlugin)
}  // namespace following_study
