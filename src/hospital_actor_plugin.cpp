// Hospital walking actor and ROS odometry bridge. MIT license.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace following_study {
class HospitalActorPlugin : public gazebo::ModelPlugin {
  struct Point { double x, y, yaw, s; };
  gazebo::physics::ActorPtr actor_;
  gazebo::physics::ModelPtr camera_;
  gazebo::physics::LinkPtr head_;
  gazebo::physics::TrajectoryInfoPtr trajectory_;
  gazebo::event::ConnectionPtr connection_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr walking_service_;
  std::vector<Point> points_;
  std::atomic<bool> walking_{true};
  std::atomic<double> speed_{0.7};
  double initial_speed_{0.7}, progress_{0}, last_{-1}, published_{-1};
  double delay_{3.0}, start_{0}, height_{1.075};
  double eye_offset_{0.12}, camera_back_offset_{0.10}, camera_pitch_{0.17453292519943295};

 public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override {
    actor_ = boost::dynamic_pointer_cast<gazebo::physics::Actor>(model);
    if (!actor_) { gzerr << "HospitalActorPlugin requires an actor\n"; return; }
    node_ = gazebo_ros::Node::Get(sdf);
    initial_speed_ = sdf->Get<double>("speed", 0.7).first;
    speed_ = initial_speed_;
    delay_ = sdf->Get<double>("start_delay", 3.0).first;
    height_ = sdf->Get<double>("hip_height", 1.075).first;
    head_ = actor_->GetLink("Head");
    eye_offset_ = sdf->Get<double>("camera_eye_offset", 0.12).first;
    camera_back_offset_ = sdf->Get<double>("camera_back_offset", 0.10).first;
    camera_pitch_ = sdf->Get<double>("camera_pitch", 0.17453292519943295).first;
    auto route = sdf->GetElement("route");
    for (auto point = route->GetElement("point"); point;
         point = point->GetNextElement("point")) {
      auto p = point->Get<ignition::math::Vector3d>();
      double s = points_.empty() ? 0 : points_.back().s +
        std::hypot(p.X() - points_.back().x, p.Y() - points_.back().y);
      points_.push_back({p.X(), p.Y(), p.Z(), s});
    }
    if (points_.size() < 2 || initial_speed_ <= 0) {
      gzerr << "Hospital actor route/speed invalid\n"; return;
    }
    trajectory_.reset(new gazebo::physics::TrajectoryInfo());
    trajectory_->type = "walking";
    trajectory_->duration = 1.0;
    actor_->SetCustomTrajectory(trajectory_);
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/person/odom", 10);
    command_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      "/person/cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x)) return;
        double v = std::clamp(m->linear.x, 0.0, 1.2);
        walking_ = v > 0;
        if (v > 0) speed_ = v;
      });
    walking_service_ = node_->create_service<std_srvs::srv::SetBool>(
      "/person/set_walking", [this](
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        walking_ = req->data;
        res->success = true;
        res->message = req->data ? "Walking resumed" : "Walking paused";
      });
    Reset();
    connection_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&HospitalActorPlugin::Update, this, std::placeholders::_1));
    RCLCPP_INFO(node_->get_logger(), "Hospital route: %.2f m, left turn, speed %.2f m/s",
                points_.back().s, initial_speed_);
  }

  void Reset() override {
    progress_ = 0;
    last_ = published_ = -1;
    start_ = actor_ ? actor_->GetWorld()->SimTime().Double() : 0;
    walking_ = true;
    speed_ = initial_speed_;
    if (actor_) { actor_->SetScriptTime(0); actor_->SetCustomTrajectory(trajectory_); }
  }

  void Update(const gazebo::common::UpdateInfo & info) {
    const double now = info.simTime.Double();
    if (last_ < 0 || now < last_) { last_ = now; start_ = now; progress_ = 0; }
    const double dt = std::max(0.0, now - last_);
    last_ = now;
    const double old_progress = progress_;
    if (walking_ && now - start_ >= delay_)
      progress_ = std::min(points_.back().s, progress_ + speed_ * dt);
    size_t i = 1;
    while (i + 1 < points_.size() && points_[i].s < progress_) ++i;
    const auto & a = points_[i-1]; const auto & b = points_[i];
    const double u = std::clamp((progress_ - a.s) / (b.s - a.s), 0.0, 1.0);
    const double x = a.x + u * (b.x - a.x), y = a.y + u * (b.y - a.y);
    const double delta_yaw = std::atan2(std::sin(b.yaw-a.yaw), std::cos(b.yaw-a.yaw));
    const double yaw = a.yaw + u * delta_yaw;
    // The supplied skeleton's forward axis is +Y, with a 90 degree roll.
    actor_->SetWorldPose(ignition::math::Pose3d(x, y, height_, M_PI/2, 0, yaw+M_PI/2), false, false);
    actor_->SetScriptTime(actor_->ScriptTime() + (progress_ - old_progress) * 4.5);
    if (!camera_) camera_ = actor_->GetWorld()->ModelByName("person_camera_rig");
    if (camera_) {
      // Use the animated head landmark instead of the actor's hip/root origin.
      // Keep roll and gaze heading stable; the camera looks back at eye level.
      const auto head = head_ ? head_->WorldPose().Pos() :
        ignition::math::Vector3d(x, y, 1.55);
      const double camera_x = head.X() - camera_back_offset_ * std::cos(yaw);
      const double camera_y = head.Y() - camera_back_offset_ * std::sin(yaw);
      camera_->SetWorldPose(ignition::math::Pose3d(
        camera_x, camera_y, head.Z()+eye_offset_, 0, camera_pitch_, yaw+M_PI));
    }
    if (published_ >= 0 && now - published_ < 0.04) return;
    nav_msgs::msg::Odometry msg;
    msg.header.stamp.sec = info.simTime.sec;
    msg.header.stamp.nanosec = info.simTime.nsec;
    msg.header.frame_id = "world"; msg.child_frame_id = "person/base_footprint";
    msg.pose.pose.position.x = x; msg.pose.pose.position.y = y;
    msg.pose.pose.orientation.z = std::sin(yaw/2); msg.pose.pose.orientation.w = std::cos(yaw/2);
    msg.twist.twist.linear.x = dt > 0 ? (progress_ - old_progress) / dt : 0;
    msg.twist.twist.angular.z = (progress_ > old_progress) ? speed_ * delta_yaw / (b.s-a.s) : 0;
    odom_->publish(msg);
    published_ = now;
  }
};
GZ_REGISTER_MODEL_PLUGIN(HospitalActorPlugin)
}  // namespace following_study
