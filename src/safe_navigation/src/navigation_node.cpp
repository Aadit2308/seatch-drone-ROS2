// One node navigates the whole fleet. Per drone:
//   in : odom, nav_command      out: cmd_vel, motors, plan (Path), nav_status, altitude (Range)
#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <swarm_interfaces/msg/environment.hpp>
#include <swarm_interfaces/msg/fleet_status.hpp>
#include <swarm_interfaces/msg/nav_command.hpp>
#include <swarm_interfaces/msg/nav_status.hpp>

#include "safe_navigation/local_avoidance.hpp"
#include "safe_navigation/planner.hpp"

using Eigen::Vector3d;
using swarm_interfaces::msg::NavCommand;
using swarm_interfaces::msg::NavStatus;
namespace safe_navigation
{
struct Agent
{
  std::string name;
  bool have_odom = false;
  Vector3d pos = Vector3d::Zero(), vel = Vector3d::Zero();
  double yaw = 0;
  uint8_t state = NavStatus::GROUNDED;
  uint32_t command_id = 0;
  bool has_goal = false, land_at_goal = false, motors = false, planning = false;
  Vector3d goal = Vector3d::Zero(), hold = Vector3d::Zero();
  double request_agl = 12;
  std::vector<Vector3d> path; size_t index = 0; double total = 0;
  unsigned job = 0, attempts = 0;
  double best_remaining = 1e9, progress_time = 0, retry_time = 0, touch_time = 0;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom;
  rclcpp::Subscription<NavCommand>::SharedPtr cmd;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motor_pub;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub;
  rclcpp::Publisher<NavStatus>::SharedPtr status_pub;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub;
};
struct Job {std::string name; unsigned id; Vector3d start, goal; std::vector<Zone> zones;};
struct Result {std::string name; unsigned id; std::vector<Vector3d> path;};

class NavigationNode : public rclcpp::Node
{
public:
  NavigationNode() : Node("safe_navigation")
  {
    const auto dir = declare_parameter<std::string>("map_dir", "");
    const double rate = declare_parameter("control_rate", 10.0);
    avoid_params_.max_speed = declare_parameter("max_speed", 8.0);
    avoid_params_.separation = declare_parameter("separation", 5.0);
    cruise_ = declare_parameter("cruise_speed", 7.0);
    plan_params_.clearance = declare_parameter("clearance", 2.6);
    map_.load(dir);
    RCLCPP_INFO(get_logger(), "map loaded, occupancy grid uses %.1f MB", map_.memoryBytes() / 1e6);
    planner_ = std::make_unique<RoutePlanner>(map_, plan_params_);
    avoid_ = std::make_unique<LocalAvoidance>(map_, avoid_params_);
    fleet_sub_ = create_subscription<swarm_interfaces::msg::FleetStatus>("/fleet/status", 5,
        [this](swarm_interfaces::msg::FleetStatus::ConstSharedPtr m) {syncFleet(*m);});
    env_sub_ = create_subscription<swarm_interfaces::msg::Environment>("/environment",
        rclcpp::QoS(1).transient_local(),
        [this](swarm_interfaces::msg::Environment::ConstSharedPtr m) {
          zones_.clear();
          for (const auto & z : m->zones) {zones_.push_back({z.x, z.y, z.radius});}
        });
    reset_srv_ = create_service<std_srvs::srv::Trigger>("/safe_navigation/reset",
        [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
          for (auto & [n, a] : agents_) {
            a.job++; a.planning = false; a.has_goal = false; a.path.clear(); a.state = NavStatus::GROUNDED;
            a.command_id = 0; setMotors(a, false); publishPath(a);
          }
          r->success = true;
        });
    worker_ = std::thread([this] {work();});
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
        [this] {control();});
  }
  ~NavigationNode() override
  {
    {std::lock_guard<std::mutex> l(m_); stop_ = true;}
    cv_.notify_all(); worker_.join();
  }

private:
  // ---------- fleet membership ----------
  void syncFleet(const swarm_interfaces::msg::FleetStatus & m)
  {
    std::set<std::string> names;
    for (const auto & d : m.drones) {names.insert(d.name); if (!agents_.count(d.name)) {add(d.name);}}
    for (auto it = agents_.begin(); it != agents_.end(); ) {it = names.count(it->first) ? std::next(it) : agents_.erase(it);}
  }

  void add(const std::string & n)
  {
    Agent & a = agents_[n]; a.name = n;
    const std::string ns = "/friendly/" + n;
    a.vel_pub = create_publisher<geometry_msgs::msg::Twist>(ns + "/cmd_vel", 1);
    a.motor_pub = create_publisher<std_msgs::msg::Bool>(ns + "/motors", rclcpp::QoS(1).transient_local());
    a.path_pub = create_publisher<nav_msgs::msg::Path>(ns + "/plan", rclcpp::QoS(1).transient_local());
    a.status_pub = create_publisher<NavStatus>(ns + "/nav_status", 5);
    a.range_pub = create_publisher<sensor_msgs::msg::Range>(ns + "/altitude", 5);
    a.odom = create_subscription<nav_msgs::msg::Odometry>(ns + "/odom", 5,
        [this, n](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          auto it = agents_.find(n); if (it == agents_.end()) {return;}
          Agent & a = it->second; const auto & p = m->pose.pose; const auto & v = m->twist.twist.linear;
          const Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
          a.pos = {p.position.x, p.position.y, p.position.z}; a.vel = q * Vector3d(v.x, v.y, v.z);
          const Vector3d x = q * Vector3d::UnitX(); a.yaw = std::atan2(x.y(), x.x()); a.have_odom = true;
        });
    a.cmd = create_subscription<NavCommand>(ns + "/nav_command", 10,
        [this, n](NavCommand::ConstSharedPtr m) {
          auto it = agents_.find(n); if (it != agents_.end()) {command(it->second, *m);}
        });
  }

  // ---------- commands ----------
  void command(Agent & a, const NavCommand & m)
  {
    if (!a.have_odom) {return;}
    if (m.id != 0 && m.id == a.command_id) {return;}      // repeated radio message
    a.command_id = m.id;
    if (m.command == NavCommand::HOLD) {
      cancel(a);
      if (a.state != NavStatus::GROUNDED) {a.hold = a.pos; a.state = NavStatus::HOLDING;}
      return;
    }
    if (m.command == NavCommand::LAND && a.state == NavStatus::GROUNDED) {return;}
    a.land_at_goal = m.command != NavCommand::GOTO;
    a.request_agl = m.target.z > 0.5 ? std::min(m.target.z, 35.0) : 12.0;
    const bool here = m.command == NavCommand::LAND;
    if (here) {a.request_agl = 8.0;}
    std::vector<Vector3d> taken;
    for (const auto & [n, o] : agents_) {
      if (&o == &a) {continue;}
      if (o.has_goal) {taken.push_back(o.goal);}
      if (o.have_odom && (o.state == NavStatus::GROUNDED || !o.has_goal)) {taken.push_back(o.pos);}
    }
    const auto g = planner_->resolveGoal(here ? a.pos.x() : m.target.x, here ? a.pos.y() : m.target.y,
        a.request_agl, a.land_at_goal, zones_, taken, here ? 60 : 25);
    if (!g) {
      RCLCPP_WARN(get_logger(), "%s: no safe point near (%.0f, %.0f)", a.name.c_str(), m.target.x, m.target.y);
      cancel(a);
      if (a.state != NavStatus::GROUNDED) {a.hold = a.pos;}
      a.state = NavStatus::NO_PATH;
      return;
    }
    a.goal = *g; a.has_goal = true; a.attempts = 0; a.path.clear(); a.total = 0;
    a.hold = a.pos; requestPlan(a);
  }

  void cancel(Agent & a) {a.job++; a.planning = false; a.has_goal = false; a.path.clear(); publishPath(a);}

  void requestPlan(Agent & a)
  {
    a.job++; a.planning = true; a.attempts++;
    if (a.path.empty()) {a.state = NavStatus::PLANNING;}
    {std::lock_guard<std::mutex> l(m_); jobs_.push_back({a.name, a.job, a.pos, a.goal, zones_});}
    cv_.notify_one();
  }

  void work()
  {
    std::unique_lock<std::mutex> l(m_);
    while (true) {
      cv_.wait(l, [this] {return stop_ || !jobs_.empty();});
      if (stop_) {return;}
      Job j = jobs_.front(); jobs_.pop_front();
      l.unlock();
      Result r{j.name, j.id, planner_->plan(j.start, j.goal, j.zones)};
      l.lock();
      results_.push_back(std::move(r));
    }
  }

  void collectResults()
  {
    std::deque<Result> done;
    {std::lock_guard<std::mutex> l(m_); done.swap(results_);}
    for (auto & r : done) {
      auto it = agents_.find(r.name);
      if (it == agents_.end() || it->second.job != r.id) {continue;}
      Agent & a = it->second; a.planning = false;
      if (r.path.empty()) {
        a.path.clear(); a.hold = a.pos; publishPath(a);
        a.state = NavStatus::NO_PATH; a.retry_time = now().seconds() + 3.0;
        continue;
      }
      a.path = std::move(r.path); a.index = 0; a.state = NavStatus::FLYING;
      a.total = std::max(a.total, remaining(a));
      a.best_remaining = 1e9; a.progress_time = now().seconds();
      setMotors(a, true); publishPath(a);
    }
  }

  // ---------- control loop ----------
  double remaining(const Agent & a) const
  {
    if (a.path.empty()) {return a.has_goal ? (a.goal - a.pos).norm() : 0.0;}
    return (a.path[a.index] - a.pos).norm() + 2.0 * (a.path.size() - 1 - a.index);
  }

  void control()
  {
    const double t = now().seconds();
    collectResults();
    ++tick_;
    for (auto & [n, a] : agents_) {
      if (!a.have_odom) {continue;}
      Vector3d want = Vector3d::Zero();
      bool avoid = true;
      if (a.state == NavStatus::FLYING) {want = follow(a, t);}
      if (a.state == NavStatus::LANDING) {want = descend(a, t); avoid = false;}
      if (a.state == NavStatus::ARRIVED || a.state == NavStatus::HOLDING || a.state == NavStatus::NO_PATH ||
        a.state == NavStatus::PLANNING)
      {
        want = 0.8 * (a.hold - a.pos); if (want.norm() > 2) {want *= 2 / want.norm();}
        if (a.state == NavStatus::NO_PATH && a.has_goal && !a.planning && t > a.retry_time && a.attempts < 20) {requestPlan(a);}
      }
      if (a.motors) {
        std::vector<Neighbour> others;
        for (const auto & [m, o] : agents_) {if (&o != &a && o.have_odom) {others.push_back({o.pos, o.vel});}}
        const Vector3d v = avoid ? avoid_->choose(a.pos, a.vel, want, others, zones_) : want;
        geometry_msgs::msg::Twist c;
        c.linear.x = v.x(); c.linear.y = v.y(); c.linear.z = v.z();
        if (v.head<2>().norm() > 1.0) {
          c.angular.z = 1.8 * std::remainder(std::atan2(v.y(), v.x()) - a.yaw, 2 * M_PI);
        }
        a.vel_pub->publish(c);
      }
      if (tick_ % 2 == 0) {publishStatus(a);}
    }
  }

  Vector3d follow(Agent & a, double t)
  {
    // move along the path, never backwards
    const size_t last = a.path.size() - 1;
    size_t best = a.index; double bd = 1e9;
    for (size_t i = a.index; i <= std::min(last, a.index + 12); ++i) {
      const double d = (a.path[i] - a.pos).norm(); if (d < bd) {bd = d; best = i;}
    }
    a.index = best;
    const double rem = remaining(a);
    if (rem < a.best_remaining - 1.0) {a.best_remaining = rem; a.progress_time = t;}
    if (!a.planning) {
      bool blocked = false;
      for (size_t i = a.index; i <= std::min(last, a.index + 30); ++i) {
        for (const auto & z : zones_) {
          blocked |= std::hypot(a.path[i].x() - z.x, a.path[i].y() - z.y) < z.radius + 1.0;
        }
      }
      const double far = (a.path[last] - a.goal).norm();
      if ((blocked && t > a.retry_time) || bd > 12 || far > 1 || t - a.progress_time > 8) {
        a.progress_time = t; a.retry_time = t + 2.0;
        if (!planner_->valid(a.goal, zones_)) {       // a new no-fly zone covers the goal itself
          const auto g = planner_->resolveGoal(a.goal.x(), a.goal.y(), a.request_agl, a.land_at_goal, zones_, {}, 60);
          if (g) {a.goal = *g;}
        }
        requestPlan(a);
      }
    }
    if ((a.goal - a.pos).norm() < 1.2) {
      a.hold = a.goal;
      if (a.land_at_goal) {a.state = NavStatus::LANDING; a.touch_time = t;} else {a.state = NavStatus::ARRIVED;}
      a.path.clear(); publishPath(a);
      return 0.8 * (a.goal - a.pos);
    }
    size_t ahead = std::min(last, a.index + 2 + size_t(a.vel.norm() * 0.35));
    const Vector3d d = a.path[ahead] - a.pos; const double n = d.norm();
    if (n < 1e-3) {return Vector3d::Zero();}
    double speed = std::min(cruise_, 0.5 + 0.55 * rem);
    // slow down for corners
    const size_t far = std::min(last, ahead + 4);
    if (far > ahead) {
      const Vector3d e = (a.path[far] - a.path[ahead]).normalized();
      speed *= std::clamp(0.45 + 0.55 * e.dot(d / n), 0.35, 1.0);
    }
    Vector3d v = d / n * speed;
    const double vz_max = v.z() > 0 ? 3.0 : 2.4;
    if (std::abs(v.z()) > vz_max) {v *= vz_max / std::abs(v.z());}
    return v;
  }

  Vector3d descend(Agent & a, double t)
  {
    const double agl = a.pos.z() - map_.ground(a.pos.x(), a.pos.y());
    Vector3d v = 0.9 * (a.hold - a.pos); v.z() = 0;
    if (v.norm() > 1.2) {v *= 1.2 / v.norm();}
    v.z() = agl > 3 ? -1.8 : (agl > 1.5 ? -0.7 : -0.45);
    // Touchdown is judged from the known ground height. Pressing on until contact is felt can push
    // a drone through Gazebo's terrain surface on steep ground.
    const double touchdown = 0.22 + 0.5 * map_.slope(a.pos.x(), a.pos.y());
    if (agl > 1.4 || a.vel.z() < -0.25) {a.touch_time = t;}
    if (agl < touchdown || t - a.touch_time > 0.8) {
      setMotors(a, false); a.state = NavStatus::GROUNDED; a.has_goal = false;
    }
    return v;
  }

  // ---------- publishing ----------
  void setMotors(Agent & a, bool on)
  {
    a.motors = on; std_msgs::msg::Bool m; m.data = on; a.motor_pub->publish(m);
  }
  void publishPath(Agent & a)
  {
    nav_msgs::msg::Path p; p.header.stamp = now(); p.header.frame_id = "world";
    for (size_t i = 0; i < a.path.size(); i += (i + 2 < a.path.size() ? 2 : 1)) {
      geometry_msgs::msg::PoseStamped s; s.header = p.header;
      s.pose.position.x = a.path[i].x(); s.pose.position.y = a.path[i].y(); s.pose.position.z = a.path[i].z();
      s.pose.orientation.w = 1; p.poses.push_back(s);
    }
    a.path_pub->publish(p);
  }
  void publishStatus(Agent & a)
  {
    NavStatus s; s.command_id = a.command_id; s.state = a.state; s.has_goal = a.has_goal;
    s.goal.x = a.goal.x(); s.goal.y = a.goal.y(); s.goal.z = a.goal.z();
    s.remaining = a.state == NavStatus::ARRIVED || a.state == NavStatus::GROUNDED ? 0 : remaining(a);
    s.total = a.total; s.altitude_agl = a.pos.z() - map_.ground(a.pos.x(), a.pos.y());
    a.status_pub->publish(s);
    sensor_msgs::msg::Range r; r.header.stamp = now(); r.header.frame_id = a.name + "/base_link";
    r.radiation_type = r.INFRARED; r.min_range = 0; r.max_range = 100; r.range = s.altitude_agl;
    a.range_pub->publish(r);
  }

  VoxelMap map_; PlannerParams plan_params_; AvoidanceParams avoid_params_; double cruise_ = 7;
  std::unique_ptr<RoutePlanner> planner_; std::unique_ptr<LocalAvoidance> avoid_;
  std::map<std::string, Agent> agents_; std::vector<Zone> zones_; size_t tick_ = 0;
  rclcpp::Subscription<swarm_interfaces::msg::FleetStatus>::SharedPtr fleet_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::Environment>::SharedPtr env_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_; std::mutex m_; std::condition_variable cv_; bool stop_ = false;
  std::deque<Job> jobs_; std::deque<Result> results_;
};
}  // namespace safe_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<safe_navigation::NavigationNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("safe_navigation"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown();
  return 0;
}
