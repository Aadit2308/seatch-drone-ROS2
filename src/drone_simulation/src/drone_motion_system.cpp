// Gazebo system: flies every model whose name starts with "drone_".
// One plugin with one embedded ROS node serves the whole fleet, which costs far less memory
// than one plugin plus one bridge per drone.
//   in : /friendly/<name>/cmd_vel (Twist, WORLD frame), /friendly/<name>/motors (Bool), /environment
//   out: /friendly/<name>/odom, /tf
//   srv: /drone_simulation/reset  puts all drones back where they were spawned
#include <map>
#include <memory>
#include <random>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/AngularVelocityCmd.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <swarm_interfaces/msg/environment.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "drone_simulation/motion_model.hpp"

namespace drone_simulation
{
using namespace gz::sim;

struct Agent
{
  std::string name;
  Link link;
  MotionModel motion;
  gz::math::Pose3d spawn;
  Eigen::Vector3d cmd = Eigen::Vector3d::Zero();
  double yaw_rate = 0.0;
  double cmd_time = -1e9;
  bool motors = false;
  bool parked = false;          // landed: held still so it cannot slide down a slope
  Eigen::Vector3d gust = Eigen::Vector3d::Zero();
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr motor_sub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
};

class DroneMotionSystem : public System, public ISystemConfigure, public ISystemPreUpdate,
  public ISystemPostUpdate
{
public:
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    EntityComponentManager &, EventManager &) override
  {
    period_ = 1.0 / std::max(1.0, sdf->Get<double>("publish_rate", 15.0).first);
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);}
    node_ = std::make_shared<rclcpp::Node>("drone_motion_system");
    exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(node_);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    env_sub_ = node_->create_subscription<swarm_interfaces::msg::Environment>(
      "/environment", rclcpp::QoS(1).transient_local(),
      [this](swarm_interfaces::msg::Environment::ConstSharedPtr m) {
        wind_ = {m->wind.x, m->wind.y, m->wind.z}; gust_ = m->gust;
      });
    reset_srv_ = node_->create_service<std_srvs::srv::Trigger>(
      "/drone_simulation/reset",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
        reset_steps_ = 3; rng_.seed(1); r->success = true;
      });
    RCLCPP_INFO(node_->get_logger(), "motion system ready (publishing at %.0f Hz)", 1.0 / period_);
  }

  void PreUpdate(const UpdateInfo & info, EntityComponentManager & ecm) override
  {
    now_ = std::chrono::duration<double>(info.simTime).count();
    exec_->spin_some(std::chrono::milliseconds(2));

    ecm.EachNew<components::Model, components::Name>(
      [&](const Entity & e, const components::Model *, const components::Name * n) {
        if (n->Data().rfind("drone_", 0) == 0) {add(e, n->Data(), ecm);}
        return true;
      });
    ecm.EachRemoved<components::Model, components::Name>(
      [&](const Entity & e, const components::Model *, const components::Name *) {
        agents_.erase(e); return true;
      });

    if (reset_steps_ > 0) {
      --reset_steps_;
      for (auto & [e, a] : agents_) {
        Model(e).SetWorldPoseCmd(ecm, a.spawn);
        a.link.SetLinearVelocity(ecm, {0, 0, 0});
        a.link.SetAngularVelocity(ecm, {0, 0, 0});
        a.motion.reset(); a.motors = false; a.parked = false; a.cmd.setZero(); a.yaw_rate = 0; a.gust.setZero();
      }
      if (reset_steps_ == 0) {clear_velocity_cmds_ = true;}
      return;
    }
    if (clear_velocity_cmds_ && !info.paused) {
      for (auto & [e, a] : agents_) {releaseVelocity(a, ecm);}
      clear_velocity_cmds_ = false;
    }
    if (info.paused) {return;}
    const double dt = std::chrono::duration<double>(info.dt).count();
    std::normal_distribution<double> n01(0.0, 1.0);
    for (auto & [e, a] : agents_) {
      BodyState s;
      if (!read(a, ecm, s)) {continue;}
      // slowly varying gusts, different for each drone
      const double tau = 1.5;
      for (int i = 0; i < 3; ++i) {
        a.gust[i] += -a.gust[i] * dt / tau + gust_ * (i == 2 ? 0.4 : 1.0) * std::sqrt(2 * dt / tau) * n01(rng_);
      }
      Wrench w;
      if (a.motors && a.parked) {a.parked = false; releaseVelocity(a, ecm);}
      if (a.motors) {
        // if navigation goes silent for a second, hover instead of flying on blindly
        const bool stale = now_ - a.cmd_time > 1.0;
        w = a.motion.update(s, stale ? Eigen::Vector3d::Zero() : a.cmd, stale ? 0.0 : a.yaw_rate, dt);
        w.force += a.motion.dragForce(s, wind_ + a.gust);
      } else {
        a.motion.reset();
        if (a.parked) {
          a.link.SetLinearVelocity(ecm, {0, 0, 0});
          a.link.SetAngularVelocity(ecm, {0, 0, 0});
          w.force.z() = a.motion.params().mass * a.motion.params().gravity;
        }
      }
      a.link.AddWorldWrench(ecm, {w.force.x(), w.force.y(), w.force.z()},
        {w.torque.x(), w.torque.y(), w.torque.z()});
    }
  }

  void PostUpdate(const UpdateInfo & info, const EntityComponentManager & ecm) override
  {
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (t < last_pub_) {last_pub_ = t - period_;}
    if (t - last_pub_ < period_ - 1e-6) {return;}
    last_pub_ = t;
    const rclcpp::Time stamp(std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count());
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    for (auto & [e, a] : agents_) {
      BodyState s;
      if (!read(a, ecm, s)) {continue;}
      nav_msgs::msg::Odometry o;
      o.header.stamp = stamp; o.header.frame_id = "world"; o.child_frame_id = a.name + "/base_link";
      o.pose.pose.position.x = s.position.x(); o.pose.pose.position.y = s.position.y();
      o.pose.pose.position.z = s.position.z();
      o.pose.pose.orientation.w = s.orientation.w(); o.pose.pose.orientation.x = s.orientation.x();
      o.pose.pose.orientation.y = s.orientation.y(); o.pose.pose.orientation.z = s.orientation.z();
      // nav_msgs convention: twist is expressed in the child (body) frame
      const Eigen::Vector3d vb = s.orientation.conjugate() * s.velocity;
      const Eigen::Vector3d wb = s.orientation.conjugate() * s.angular_velocity;
      o.twist.twist.linear.x = vb.x(); o.twist.twist.linear.y = vb.y(); o.twist.twist.linear.z = vb.z();
      o.twist.twist.angular.x = wb.x(); o.twist.twist.angular.y = wb.y(); o.twist.twist.angular.z = wb.z();
      a.odom_pub->publish(o);
      geometry_msgs::msg::TransformStamped tf;
      tf.header = o.header; tf.child_frame_id = o.child_frame_id;
      tf.transform.translation.x = s.position.x(); tf.transform.translation.y = s.position.y();
      tf.transform.translation.z = s.position.z(); tf.transform.rotation = o.pose.pose.orientation;
      tfs.push_back(tf);
    }
    if (!tfs.empty()) {tf_->sendTransform(tfs);}
  }

private:
  /// Gazebo re-applies a velocity command every step until its component is removed.
  static void releaseVelocity(const Agent & a, EntityComponentManager & ecm)
  {
    ecm.RemoveComponent<components::LinearVelocityCmd>(a.link.Entity());
    ecm.RemoveComponent<components::AngularVelocityCmd>(a.link.Entity());
  }

  static bool read(const Agent & a, const EntityComponentManager & ecm, BodyState & s)
  {
    auto p = a.link.WorldPose(ecm); auto v = a.link.WorldLinearVelocity(ecm);
    auto w = a.link.WorldAngularVelocity(ecm);
    if (!p || !v || !w) {return false;}
    s.position = {p->Pos().X(), p->Pos().Y(), p->Pos().Z()};
    s.orientation = Eigen::Quaterniond(p->Rot().W(), p->Rot().X(), p->Rot().Y(), p->Rot().Z());
    s.velocity = {v->X(), v->Y(), v->Z()};
    s.angular_velocity = {w->X(), w->Y(), w->Z()};
    return s.position.allFinite() && s.velocity.allFinite();
  }

  void add(Entity e, const std::string & name, EntityComponentManager & ecm)
  {
    const Entity link = Model(e).LinkByName(ecm, "base_link");
    if (link == kNullEntity) {return;}
    Agent & a = agents_[e];
    a.name = name; a.link = Link(link); a.link.EnableVelocityChecks(ecm);
    a.spawn = ecm.Component<components::Pose>(e)->Data();
    const std::string ns = "/friendly/" + name;
    a.odom_pub = node_->create_publisher<nav_msgs::msg::Odometry>(ns + "/odom", 5);
    a.cmd_sub = node_->create_subscription<geometry_msgs::msg::Twist>(ns + "/cmd_vel", 1,
        [this, e](geometry_msgs::msg::Twist::ConstSharedPtr m) {
          auto it = agents_.find(e); if (it == agents_.end()) {return;}
          it->second.cmd = {m->linear.x, m->linear.y, m->linear.z};
          it->second.yaw_rate = m->angular.z; it->second.cmd_time = now_;
        });
    a.motor_sub = node_->create_subscription<std_msgs::msg::Bool>(ns + "/motors",
        rclcpp::QoS(1).transient_local(),
        [this, e](std_msgs::msg::Bool::ConstSharedPtr m) {
          auto it = agents_.find(e); if (it == agents_.end()) {return;}
          if (it->second.motors && !m->data) {it->second.parked = true;}
          it->second.motors = m->data;
        });
    RCLCPP_INFO(node_->get_logger(), "flying %s", name.c_str());
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<swarm_interfaces::msg::Environment>::SharedPtr env_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  std::map<Entity, Agent> agents_;
  Eigen::Vector3d wind_ = Eigen::Vector3d::Zero();
  double gust_ = 0.0, now_ = 0.0, period_ = 0.066, last_pub_ = -1.0;
  int reset_steps_ = 0;
  bool clear_velocity_cmds_ = false;
  std::mt19937 rng_{1};
};
}  // namespace drone_simulation

GZ_ADD_PLUGIN(drone_simulation::DroneMotionSystem, gz::sim::System,
  drone_simulation::DroneMotionSystem::ISystemConfigure,
  drone_simulation::DroneMotionSystem::ISystemPreUpdate,
  drone_simulation::DroneMotionSystem::ISystemPostUpdate)
