#include <gtest/gtest.h>
#include "ffw_swerve_drive_controller/swerve_drive_controller.hpp"
class TestController: public ffw_swerve_drive_controller::SwerveDriveController {
 public:
  void stop_command(bool expired) {
    auto cmd = std::make_shared<ffw_swerve_drive_controller::CmdVelMsg>();
    cmd_vel_buffer_.writeFromNonRT(cmd);
    last_cmd_vel_time_ = get_node()->now() - rclcpp::Duration::from_seconds(expired ? 2.0 : 0.0);
  }
  void four_modules(hardware_interface::LoanedStateInterface & state, hardware_interface::LoanedCommandInterface & steer, hardware_interface::LoanedCommandInterface & wheel) {
    for (int i=0; i<4; ++i) one_module(state, steer, wheel);
    num_modules_=4;
  }
  void one_module(hardware_interface::LoanedStateInterface & state,
                  hardware_interface::LoanedCommandInterface & steer,
                  hardware_interface::LoanedCommandInterface & wheel) {
    num_modules_=1;
    module_handles_.push_back({std::cref(state),std::ref(steer),std::cref(state),std::ref(wheel),0,0,0,-1.57,1.57});
  }
};
TEST(ControllerStop, DeactivationZerosWheelAndHoldsSteering) {
  if (!rclcpp::ok()) { int argc=0; rclcpp::init(argc,nullptr); }
  TestController controller;
  ASSERT_EQ(controller.init("test_controller","",50,"",rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("steering_joint_names",std::vector<std::string>{"steer"}),rclcpp::Parameter("wheel_joint_names",std::vector<std::string>{"wheel"})})),controller_interface::return_type::OK);
  double measured=0.3, steering=0.0, drive=2.0;
  hardware_interface::StateInterface si("steer","position",&measured);
  hardware_interface::CommandInterface sc("steer","position",&steering), wc("wheel","velocity",&drive);
  hardware_interface::LoanedStateInterface ls(si);
  hardware_interface::LoanedCommandInterface lc(sc), lw(wc);
  controller.one_module(ls,lc,lw);
  ASSERT_EQ(controller.on_deactivate({}),ffw_swerve_drive_controller::CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(drive,0.0);
  EXPECT_DOUBLE_EQ(steering,0.3);
}

TEST(ControllerStop, ZeroVelocityHoldsMeasuredSteeringAcrossUpdates) {
  if (!rclcpp::ok()) { int argc=0; rclcpp::init(argc,nullptr); }
  TestController controller;
  ASSERT_EQ(controller.init("test_stop_hold", "", 50, "", rclcpp::NodeOptions().parameter_overrides({
    rclcpp::Parameter("steering_joint_names", std::vector<std::string>{"s0", "s1", "s2", "s3"}),
    rclcpp::Parameter("wheel_joint_names", std::vector<std::string>{"w0", "w1", "w2", "w3"}),
    rclcpp::Parameter("module_x_offsets", std::vector<double>{0.225, 0.225, -0.225, -0.225}),
    rclcpp::Parameter("module_y_offsets", std::vector<double>{0.36, -0.36, 0.36, -0.36}),
    rclcpp::Parameter("module_angle_offsets", std::vector<double>{0.0, 0.0, 0.0, 0.0}),
    rclcpp::Parameter("module_steering_limit_lower", std::vector<double>{-1.57, -1.57, -1.57, -1.57}),
    rclcpp::Parameter("module_steering_limit_upper", std::vector<double>{1.57, 1.57, 1.57, 1.57}),
    rclcpp::Parameter("module_wheel_speed_limit_lower", std::vector<double>{-10.0, -10.0, -10.0, -10.0}),
    rclcpp::Parameter("module_wheel_speed_limit_upper", std::vector<double>{10.0, 10.0, 10.0, 10.0})})),
    controller_interface::return_type::OK);
  ASSERT_EQ(controller.on_configure({}), ffw_swerve_drive_controller::CallbackReturn::SUCCESS);
  double measured=0.7, steering=-0.2, drive=2.0;
  hardware_interface::StateInterface si("steer", "position", &measured);
  hardware_interface::CommandInterface sc("steer", "position", &steering), wc("wheel", "velocity", &drive);
  hardware_interface::LoanedStateInterface ls(si);
  hardware_interface::LoanedCommandInterface lc(sc), lw(wc);
  controller.four_modules(ls, lc, lw);
  for (bool expired : {false, true}) {
  for (double angle : {0.7, -0.8, 1.56, -1.56}) {
    measured=angle;
    for (int step=0; step<3; ++step) {
      controller.stop_command(expired);
      ASSERT_EQ(controller.update(controller.get_node()->now(), rclcpp::Duration::from_seconds(0.02)),
        controller_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(drive, 0.0);
      EXPECT_DOUBLE_EQ(steering, measured);
    }
  }
}
}
