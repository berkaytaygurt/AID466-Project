// Scripted pedestrian: starts walking when the followed person reaches a trigger point.
// The trigger depends on the person's position, so every run plays out identically.
// Publishes nav_msgs/Odometry on /pedestrians/odom (child_frame_id = actor name). MIT license.
#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace following_study {
class PedestrianPlugin : public gazebo::ModelPlugin {
  struct Point { double x, y, s; };
  gazebo::physics::ActorPtr actor_;
  gazebo::physics::TrajectoryInfoPtr trajectory_;
  gazebo::event::ConnectionPtr connection_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  std::vector<Point> points_;
  ignition::math::Vector2d trigger_;
  std::string person_{"person"};
  double speed_{0.8}, height_{1.075}, progress_{0}, last_{-1}, published_{-1};
  bool started_{false};

 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    actor_ = boost::dynamic_pointer_cast<gazebo::physics::Actor>(model);
    if (!actor_) { gzerr << "PedestrianPlugin requires an actor\n"; return; }
    if (!sdf->HasElement("route") || !sdf->HasElement("trigger")) {
      gzerr << "PedestrianPlugin requires <route> and <trigger>\n"; return;
    }
    speed_ = sdf->Get<double>("speed", 0.8).first;
    height_ = sdf->Get<double>("hip_height", 1.075).first;
    person_ = sdf->Get<std::string>("person", "person").first;
    trigger_ = sdf->Get<ignition::math::Vector2d>("trigger");
    auto route = sdf->GetElement("route");
    for (auto e = route->GetElement("point"); e; e = e->GetNextElement("point")) {
      auto p = e->Get<ignition::math::Vector2d>();
      double s = points_.empty() ? 0 : points_.back().s +
        std::hypot(p.X() - points_.back().x, p.Y() - points_.back().y);
      points_.push_back({p.X(), p.Y(), s});
    }
    if (points_.size() < 2 || points_.back().s <= 0 || speed_ <= 0) {
      gzerr << "Pedestrian route/speed invalid\n"; return;
    }
    trajectory_.reset(new gazebo::physics::TrajectoryInfo());
    trajectory_->type = "walking";
    trajectory_->duration = 1.0;
    node_ = gazebo_ros::Node::Get(sdf);
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/pedestrians/odom", 10);
    Reset();
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&PedestrianPlugin::Update, this, std::placeholders::_1));
  }

  void Reset() override {
    progress_ = 0;
    last_ = published_ = -1;
    started_ = false;
    if (actor_ && trajectory_) {
      actor_->SetScriptTime(0);
      actor_->SetCustomTrajectory(trajectory_);
    }
  }

  void Update(const gazebo::common::UpdateInfo & info) {
    const double now = info.simTime.Double();
    if (last_ < 0 || now < last_) { last_ = now; progress_ = 0; started_ = false; }
    const double dt = now - last_;
    last_ = now;
    if (!started_) {
      auto person = actor_->GetWorld()->ModelByName(person_);
      if (person) {
        const auto p = person->WorldPose().Pos();
        started_ = std::hypot(p.X() - trigger_.X(), p.Y() - trigger_.Y()) < 0.10;
      }
    }
    const double old_progress = progress_;
    if (started_) progress_ = std::min(points_.back().s, progress_ + speed_ * dt);
    size_t i = 1;
    while (i + 1 < points_.size() && points_[i].s < progress_) ++i;
    const auto & a = points_[i-1]; const auto & b = points_[i];
    const double u = std::clamp((progress_ - a.s) / (b.s - a.s), 0.0, 1.0);
    const double x = a.x + u * (b.x - a.x), y = a.y + u * (b.y - a.y);
    const double yaw = std::atan2(b.y - a.y, b.x - a.x);
    // Same skeleton convention as HospitalActorPlugin: forward axis +Y, 90 degree roll.
    actor_->SetWorldPose(ignition::math::Pose3d(x, y, height_, M_PI/2, 0, yaw+M_PI/2), false, false);
    actor_->SetScriptTime(actor_->ScriptTime() + (progress_ - old_progress) * 4.5);
    if (published_ >= 0 && now - published_ < 0.04) return;
    nav_msgs::msg::Odometry msg;
    msg.header.stamp.sec = info.simTime.sec;
    msg.header.stamp.nanosec = info.simTime.nsec;
    msg.header.frame_id = "world";
    msg.child_frame_id = actor_->GetName();
    msg.pose.pose.position.x = x; msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.z = std::sin(yaw/2); msg.pose.pose.orientation.w = std::cos(yaw/2);
    msg.twist.twist.linear.x = dt > 0 ? (progress_ - old_progress) / dt : 0;
    odom_->publish(msg);
    published_ = now;
  }
};
GZ_REGISTER_MODEL_PLUGIN(PedestrianPlugin)
}  // namespace following_study
