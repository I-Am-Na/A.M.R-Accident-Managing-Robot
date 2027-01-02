#include <atomic>
#include <cmath>
#include "nav2_controller/plugins/simple_goal_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_srvs/srv/set_bool.hpp"

// 모형 시험 전용. 순찰 중 모든 판정은 팀이 쓰는 원래 플러그인에 위임한다.
class AxisChecker : public nav2_controller::SimpleGoalChecker {
  using Switch = std_srvs::srv::SetBool;
  using Pose = geometry_msgs::msg::Pose;
  using Twist = geometry_msgs::msg::Twist;
  std::atomic<bool> active{false};
  std::atomic<bool> turning{false};
  rclcpp::Service<Switch>::SharedPtr service;
  static double yaw(const Pose &p) {
    const auto &q=p.orientation;
    return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
  }
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
      const std::string &name, const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    SimpleGoalChecker::initialize(parent,name,map);
    service=parent.lock()->create_service<Switch>("incident_axes",
      [this](Switch::Request::SharedPtr req, Switch::Response::SharedPtr res){
        turning=false;
        active=req->data;
        res->success=true;
      });
  }
  bool getTolerances(Pose &p,Twist &v) override {
    bool ok=SimpleGoalChecker::getTolerances(p,v);
    // RPP가 8 cm에서 전진을 멈추지 않도록 최종 회전 진입 반경을 줄인다.
    // 위치 확보 뒤에는 RPP가 목표 방향 회전만 수행하도록 한다.
    // 0.50 m는 회전 모드 선택용이며 위치 진입 판정은 별도로 유지한다.
    if(active) p.position.x=p.position.y=turning ? 0.50 : 0.012;
    return ok;
  }
  bool isGoalReached(const Pose &p,const Pose &g,const Twist &v) override {
    if(!active) return SimpleGoalChecker::isGoalReached(p,g,v);
    const double a=yaw(g), c=std::cos(a), s=std::sin(a);
    const double x=p.position.x-g.position.x, y=p.position.y-g.position.y;
    const double along=c*x+s*y, across=-s*x+c*y;
    const double angle=std::remainder(yaw(p)-a,2*M_PI);
    // 동일 사고 경로 재계획 중에도 회전 단계를 유지한다.
    if(!turning && std::abs(along)<=.08 && std::abs(across)<=.02) {
      turning=true;
      RCLCPP_INFO(rclcpp::get_logger("axis"),"position_ok %.6f %.6f %.6f",along,across,angle);
    }
    bool ok=turning && std::abs(angle)<=yaw_goal_tolerance_;
    if(ok) RCLCPP_INFO(rclcpp::get_logger("axis"),"axis_ok %.6f %.6f %.6f",along,across,angle);
    return ok;
  }
};
PLUGINLIB_EXPORT_CLASS(AxisChecker, nav2_core::GoalChecker)
