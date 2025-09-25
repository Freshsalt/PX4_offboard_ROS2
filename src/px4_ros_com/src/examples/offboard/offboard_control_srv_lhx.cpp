/****************************************************************************
 *
 * Copyright 2023 PX4 Development Team. All rights reserved.
 *
 * 本示例代码展示如何使用 PX4 的 ROS2 接口进行 offboard 控制（外部控制模式）
 *
 ****************************************************************************/

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>

#include <chrono>
#include <iostream>
#include <string>

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

/**
 * @brief OffboardControl 类封装了 offboard 控制流程
 *        包含 offboard 模式切换、解锁/上锁、轨迹点发布等功能
 */
class OffboardControl : public rclcpp::Node
{
public:
	OffboardControl(std::string px4_namespace) :
		Node("offboard_control_srv"),  // 节点名称
		state_{State::init},           // 初始化状态
		service_result_{0},            // 服务返回结果
		service_done_{false},          // 服务调用完成标志
		// 创建 ROS2 Publisher 发布 offboard 控制模式
		offboard_control_mode_publisher_{this->create_publisher<OffboardControlMode>(px4_namespace+"in/offboard_control_mode", 10)},
		// 创建 ROS2 Publisher 发布轨迹点
		trajectory_setpoint_publisher_{this->create_publisher<TrajectorySetpoint>(px4_namespace+"in/trajectory_setpoint", 10)},
		// 创建 ROS2 Client 调用 vehicle_command 服务
		vehicle_command_client_{this->create_client<px4_msgs::srv::VehicleCommand>(px4_namespace+"vehicle_command")}
	{
		RCLCPP_INFO(this->get_logger(), "Starting Offboard Control example with PX4 services");
		RCLCPP_INFO_STREAM(this->get_logger(), "Waiting for " << px4_namespace << "vehicle_command service");

		// 等待 vehicle_command 服务可用
		while (!vehicle_command_client_->wait_for_service(1s)) {
			if (!rclcpp::ok()) {
				RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
				return;
			}
			RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
		}

		// 创建定时器，周期 100ms 调用 timer_callback
		timer_ = this->create_wall_timer(100ms, std::bind(&OffboardControl::timer_callback, this));
	}

	// 对外提供接口：切换 offboard、解锁、上锁
	void switch_to_offboard_mode();
	void arm();
	void disarm();

private:
	// 内部状态机枚举
	enum class State{
		init,                       // 初始化状态
		offboard_requested,          // 请求 offboard 模式
		wait_for_stable_offboard_mode,// 等待 offboard 模式稳定
		arm_requested,               // 请求解锁
		armed                        // 已解锁
	} state_;

	uint8_t service_result_;           // 保存服务调用返回结果
	bool service_done_;                // 服务调用完成标志
	rclcpp::TimerBase::SharedPtr timer_; // 定时器

	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
	rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedPtr vehicle_command_client_;

	// 内部方法：发布 offboard 控制模式
	void publish_offboard_control_mode();
	// 内部方法：发布轨迹点
	void publish_trajectory_setpoint();
	// 内部方法：请求 vehicle_command 服务
	void request_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
	// 内部方法：服务响应回调
	void response_callback(rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future);
	// 内部方法：定时器回调
	void timer_callback(void);
};

/**
 * @brief 发送请求切换到 Offboard 模式
 */
void OffboardControl::switch_to_offboard_mode(){
	RCLCPP_INFO(this->get_logger(), "requesting switch to Offboard mode");
	// VEHICLE_CMD_DO_SET_MODE, param1: base_mode, param2: custom_mode (6 对应 OFFBOARD)
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
}

/**
 * @brief 发送解锁请求
 */
void OffboardControl::arm()
{
	RCLCPP_INFO(this->get_logger(), "requesting arm");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
}

/**
 * @brief 发送上锁请求
 */
void OffboardControl::disarm()
{
	RCLCPP_INFO(this->get_logger(), "requesting disarm");
	request_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);
}

/**
 * @brief 发布 offboard 控制模式消息
 *        本示例仅启用位置控制和高度控制
 */
void OffboardControl::publish_offboard_control_mode()
{
	OffboardControlMode msg{};
	msg.position = true;     // 位置控制
	msg.velocity = false;    // 速度控制
	msg.acceleration = false;// 加速度控制
	msg.attitude = false;    // 姿态控制
	msg.body_rate = false;   // 角速度控制
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}

/**
 * @brief 发布轨迹点
 *        本示例发送一个悬停点，z=-5 表示飞行器悬停在 5m 高度，yaw=-PI 表示朝向反方向
 */
void OffboardControl::publish_trajectory_setpoint()
{
	TrajectorySetpoint msg{};
	msg.position = {0.0, 0.0, -5.0}; // x=0, y=0, z=-5
	msg.yaw = -3.14;                  // [-PI, PI] 弧度
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	trajectory_setpoint_publisher_->publish(msg);
}

/**
 * @brief 发送 vehicle_command 服务请求
 * @param command   命令码（对应 VehicleCommand 或 MAV_CMD）
 * @param param1    命令参数 1
 * @param param2    命令参数 2
 */
void OffboardControl::request_vehicle_command(uint16_t command, float param1, float param2)
{
	auto request = std::make_shared<px4_msgs::srv::VehicleCommand::Request>();

	VehicleCommand msg{};
	msg.param1 = param1;
	msg.param2 = param2;
	msg.command = command;
	msg.target_system = 1;
	msg.target_component = 1;
	msg.source_system = 1;
	msg.source_component = 1;
	msg.from_external = true; // 来自外部控制
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	request->request = msg;

	service_done_ = false;
	auto result = vehicle_command_client_->async_send_request(
		request, std::bind(&OffboardControl::response_callback, this, std::placeholders::_1));
	RCLCPP_INFO(this->get_logger(), "Command send");
}

/**
 * @brief 定时器回调函数
 *        1. 定时发布 offboard_control_mode 和 trajectory_setpoint
 *        2. 根据状态机执行不同的动作
 */
void OffboardControl::timer_callback(void){
	static uint8_t num_of_steps = 0;

	// offboard_control_mode 需要与 trajectory_setpoint 配合使用
	publish_offboard_control_mode();
	publish_trajectory_setpoint();

	switch (state_)
	{
	case State::init :
		switch_to_offboard_mode();  // 切换 offboard 模式
		state_ = State::offboard_requested;
		break;
	case State::offboard_requested :
		if(service_done_){
			if (service_result_==0){
				RCLCPP_INFO(this->get_logger(), "Entered offboard mode");
				state_ = State::wait_for_stable_offboard_mode;				
			}
			else{
				RCLCPP_ERROR(this->get_logger(), "Failed to enter offboard mode, exiting");
				rclcpp::shutdown();
			}
		}
		break;
	case State::wait_for_stable_offboard_mode :
		if (++num_of_steps>10){   // 等待 10 个周期（约 1s）确保 offboard 模式稳定
			arm();                 // 解锁
			state_ = State::arm_requested;
		}
		break;
	case State::arm_requested :
		if(service_done_){
			if (service_result_==0){
				RCLCPP_INFO(this->get_logger(), "vehicle is armed");
				state_ = State::armed; // 已解锁
			}
			else{
				RCLCPP_ERROR(this->get_logger(), "Failed to arm, exiting");
				rclcpp::shutdown();
			}
		}
		break;
	default:
		break;
	}
}

/**
 * @brief vehicle_command 服务响应回调
 */
void OffboardControl::response_callback(
      rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future) {
    auto status = future.wait_for(1s);
    if (status == std::future_status::ready) {
	  auto reply = future.get()->reply;
	  service_result_ = reply.result;

      switch (service_result_)
		{
		case reply.VEHICLE_CMD_RESULT_ACCEPTED:
			RCLCPP_INFO(this->get_logger(), "command accepted");
			break;
		case reply.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
			RCLCPP_WARN(this->get_logger(), "command temporarily rejected");
			break;
		case reply.VEHICLE_CMD_RESULT_DENIED:
			RCLCPP_WARN(this->get_logger(), "command denied");
			break;
		case reply.VEHICLE_CMD_RESULT_UNSUPPORTED:
			RCLCPP_WARN(this->get_logger(), "command unsupported");
			break;
		case reply.VEHICLE_CMD_RESULT_FAILED:
			RCLCPP_WARN(this->get_logger(), "command failed");
			break;
		case reply.VEHICLE_CMD_RESULT_IN_PROGRESS:
			RCLCPP_WARN(this->get_logger(), "command in progress");
			break;
		case reply.VEHICLE_CMD_RESULT_CANCELLED:
			RCLCPP_WARN(this->get_logger(), "command cancelled");
			break;
		default:
			RCLCPP_WARN(this->get_logger(), "command reply unknown");
			break;
		}
      service_done_ = true;
    } else {
      RCLCPP_INFO(this->get_logger(), "Service In-Progress...");
    }
}

/**
 * @brief 主函数
 */
int main(int argc, char *argv[])
{
	setvbuf(stdout, NULL, _IONBF, BUFSIZ); // 设置 stdout 无缓冲，方便调试输出
	rclcpp::init(argc, argv);
	// 创建 OffboardControl 对象并进入循环
	rclcpp::spin(std::make_shared<OffboardControl>("/fmu/"));
	rclcpp::shutdown();
	return 0;
}
