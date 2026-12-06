// Moves a static model together with a walking actor, e.g. a bed pushed by a nurse or an
// IV stand next to a patient. The offset is given in the actor's walking direction:
// <forward> metres ahead, <left> metres to the left, <yaw> radians added to the heading.
// MIT license.
#include <cmath>
#include <functional>
#include <string>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>

namespace following_study {
class AttachPlugin : public gazebo::ModelPlugin {
  gazebo::physics::ModelPtr model_;
  gazebo::physics::ModelPtr actor_;
  gazebo::event::ConnectionPtr connection_;
  std::string name_;
  double forward_{0}, left_{0}, yaw_{0}, z_{0};

 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    model_ = model;
    z_ = model->WorldPose().Pos().Z();
    name_ = sdf->Get<std::string>("actor", "").first;
    forward_ = sdf->Get<double>("forward", 0.0).first;
    left_ = sdf->Get<double>("left", 0.0).first;
    yaw_ = sdf->Get<double>("yaw", 0.0).first;
    if (name_.empty()) { gzerr << "AttachPlugin requires <actor>\n"; return; }
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&AttachPlugin::Update, this));
  }

  void Update() {
    if (!actor_) actor_ = model_->GetWorld()->ModelByName(name_);
    if (!actor_) return;
    const auto pose = actor_->WorldPose();
    // Actors in this package face +Y of their skeleton: walking direction = yaw - pi/2.
    const double heading = pose.Rot().Yaw() - M_PI / 2;
    const double x = pose.Pos().X() + forward_ * std::cos(heading) - left_ * std::sin(heading);
    const double y = pose.Pos().Y() + forward_ * std::sin(heading) + left_ * std::cos(heading);
    model_->SetWorldPose(ignition::math::Pose3d(x, y, z_, 0, 0, heading + yaw_));
  }
};
GZ_REGISTER_MODEL_PLUGIN(AttachPlugin)
}  // namespace following_study
