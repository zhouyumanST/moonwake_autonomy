#include <chrono>
#include <memory>
#include <std_srvs/srv/set_bool.hpp>
#include "rclcpp/rclcpp.hpp"

class SensorStatusNode : public rclcpp::Node {
public:
  SensorStatusNode() : Node("front_camera_status") {
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
      if(detailed_mode_==true){
          RCLCPP_INFO(get_logger(),"Camera: front_camera, Status: READY, Mode: detailed");
      }
      else{
          RCLCPP_INFO(get_logger(),"front camera status (simulated): READY");
      }
    });
    set_bool_service_=create_service<std_srvs::srv::SetBool>("set_detailed_mode",
                          [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                 std::shared_ptr<std_srvs::srv::SetBool::Response> response){
                              
                              detailed_mode_=request->data;
                              response->success=true;

                              if(detailed_mode_==true){
                                  response->message="Detailed mode enabled";
                              }
                              else{
                                  response->message="Detailed mode disabled";
                              }


                          });
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  bool detailed_mode_=false;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_bool_service_;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorStatusNode>());
  rclcpp::shutdown();
  return 0;
}
