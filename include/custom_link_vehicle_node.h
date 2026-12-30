#pragma once

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include "quadrotor_msgs/msg/gimbal_command.hpp"
#include "quadrotor_msgs/msg/control_command.hpp"
#include "quadrotor_msgs/msg/low_level_feedback.hpp"
#include "quadrotor_msgs/srv/cli_command.hpp"
#include "telemetry_stamp_guard.h"
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/gpsraw.hpp>
#include <mavros_msgs/msg/rc_in.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/temperature.hpp>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <optional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "custom_link/client.h"
#include "quadratic_thrust_model.h"
#include "ema_filter.h"
#include "throttle_ramp.h"
#include "landed_state.h"
#include "camera_intrinsics.h"
#include "gimbal_interface.h"
#include "target_los.h"

namespace custom_link_bridge
{
    /// Betaflight 自定义高频链路 (USE_CUSTOM_LINK) 版机载桥接节点。
    ///
    /// 与 msp_bridge::MspVehicleNode (已移除) 对外接口完全一致：话题名、消息
    /// 类型、控制量语义、RC 触发逻辑不变，下游 (drone_interceptor /
    /// airsim_tracker) 无需改动。链路升级为固件侧专用二进制协议：
    ///   - 遥测 200/100/10 Hz 与 GPS 有效时的 100 Hz 里程计，带 FC 时间戳，四时间戳软同步换算
    ///     到主机时基（取代 MSP 的事务中点估计）
    ///   - 控制直发角速度 + 油门 (0x20)，取代 MSP_SET_RAW_RC 摇杆量映射
    ///
    /// 外部控制通过自定义协议请求 OFFBOARD，或由飞手 BOXOFFBOARD 开关授权；
    /// 飞手接管、GPS Rescue 与固件解锁安全检查仍由 FC 仲裁。
    class CustomLinkVehicleNode : public rclcpp::Node
    {
    public:
        CustomLinkVehicleNode();
        ~CustomLinkVehicleNode() override;

    private:
        static constexpr double kBatteryFullVoltagePerCell = 4.2;
        static constexpr double kBatteryNominalVoltagePerCell = 3.7;
        static constexpr double kBatteryLowVoltagePerCell = 3.6;
        static constexpr double kBatteryCriticalVoltagePerCell = 3.3;
        static constexpr double kBatteryInvalidVoltagePerCell = 3.0;
        static constexpr double kBatteryUndervoltagePerCell = 2.0; // quadratic_thrust_model_manual.md §5: 6S 12.0 V 欠压保护下限

        std::vector<std::string> mode_strings = {
            "ANGLE",
            "HORIZON",
            "",
            "ALT_HOLD",
            "",
            "POS_HOLD",
            "HEADFREE",
            "",
            "PASSTHRU",
            "",
            "FAILSAFE",
            "RTH",
            "AUTO",
            "OFFBOARD"
        };

        // ---- ROS 接口 ----
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
        rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr attitude_inc_pub; // 0x17, simulator only
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
        rclcpp::Publisher<mavros_msgs::msg::RCIn>::SharedPtr rc_in_pub;
        rclcpp::Publisher<mavros_msgs::msg::State>::SharedPtr state_pub;
        rclcpp::Publisher<mavros_msgs::msg::ExtendedState>::SharedPtr ext_state_pub;
        rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub;
        rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr pressure_pub;
        rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temperature_pub;
        rclcpp::Publisher<quadrotor_msgs::msg::LowLevelFeedback>::SharedPtr ap_feedback_pub;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr gimbal_imu_pub;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gimbal_mode_pub;
        rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr trigger_pub;
        rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr altitude_pub;
        // ESC 转速遥测 (0x16 PayloadEscTelemetry 携带，100 Hz)；data[i] 为电机
        // i 机械转速 rpm（固件按 motor_poles 换算后下发），无遥测的电机为 NaN
        rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr motor_rpm_pub;
        // GPS / mAh / 失效保护 (0x12 PayloadSlow 携带，10 Hz)
        rclcpp::Publisher<mavros_msgs::msg::GPSRAW>::SharedPtr gpsraw_pub;
        rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr navsat_pub;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr failsafe_pub;

        rclcpp::Subscription<quadrotor_msgs::msg::ControlCommand>::SharedPtr control_command_sub;
        rclcpp::Subscription<quadrotor_msgs::msg::ControlCommand>::SharedPtr control_command_raw_sub;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr arm_interface_sub;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr offboard_interface_sub;
        rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr tracker_state_sub;
        rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr radar_state_sub;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mission_state_sub;
        rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr target_bbox_sub;
        rclcpp::Subscription<quadrotor_msgs::msg::GimbalCommand>::SharedPtr gimbal_command_sub;
        rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr gimbal_trigger_sub;
        rclcpp::TimerBase::SharedPtr gimbal_mode_timer;

        // ---- CLI 设置读写服务 (/fpv/cli) ----
        // 节点用单线程 executor：服务回调用 rclcpp 的延迟响应形式（只收
        // header+request，由专职工作线程阻塞等待链路响应 0x24/0x15 后调
        // send_response 回包），慢调用/超时不阻塞控制与遥测回调。
        rclcpp::Service<quadrotor_msgs::srv::CliCommand>::SharedPtr cli_service;
        struct CliJob
        {
            std::shared_ptr<rmw_request_id_t> header;
            std::shared_ptr<quadrotor_msgs::srv::CliCommand::Request> request;
        };
        std::thread cli_worker;
        std::mutex cli_job_mtx;
        std::condition_variable cli_job_cv;
        std::deque<CliJob> cli_jobs;
        std::atomic_bool cli_worker_running{false};
        bool rx_bind_pending = false;       // 持 cli_job_mtx；link up 时置位
        // quadratic_thrust_model_manual.md u_idle = 飞控 motor_idle: link up (及经 /fpv/cli SET motor_idle 后)
        // 由 CLI 工作线程 "get motor_idle" 读取, 失败按 kIdleQueryRetry 周期重试。持 cli_job_mtx。
        bool idle_query_pending = false;
        std::chrono::steady_clock::time_point idle_query_due{};
        static constexpr std::chrono::seconds kIdleQueryRetry{5};
        bool cli_bind_rx_on_connect = false;
        double cli_timeout = 3.0;
        void cliServiceCallback(const std::shared_ptr<rmw_request_id_t> header,
                                const std::shared_ptr<quadrotor_msgs::srv::CliCommand::Request> request);
        void cliWorkerLoop();
        void maybeStartRxBind();
        bool queryMotorIdle();
        void scheduleIdleQuery(std::chrono::steady_clock::time_point due); // 调用方持 cli_job_mtx
        void cliRespond(const std::shared_ptr<rmw_request_id_t> header,
                        std::shared_ptr<quadrotor_msgs::srv::CliCommand::Response> response);
        apm_bridge::GimbalModeSelector gimbal_mode_selector;
        apm_bridge::GimbalMode gimbal_mode = apm_bridge::GimbalMode::AIM;
        bool gimbal_homing = false; // 启动回中 (机械零点) 进行中: /fpv/gimbal_mode 发 "HOMING"
        std::atomic_bool gimbal_aim_requested{false}, gimbal_abort_requested{false};
        int64_t last_los_stamp = 0;
        int64_t last_los_clock = 0;
        // The MISSION gimbal loop's target LOS is derived in this node from the tracker's box
        // (/fpv/target_bbox): with the camera attitude this node itself publishes on /fpv/gimbal,
        // the sample nearest to the box's stamp, and the trackers' rate filter (target_los.h).
        // Declared before `gimbal`: the gimbal's worker thread fills the history.
        apm_bridge::CameraRotationHistory camera_rotation_history;
        // Null unless the gimbal tracks a target: built from the camera.* parameters
        // (camera_intrinsics.h) at start-up.
        std::unique_ptr<apm_bridge::TargetLosEstimator> target_los_estimator;

        rclcpp::TimerBase::SharedPtr diag_timer;
        rclcpp::TimerBase::SharedPtr cmd_push_timer;

        /// 按 link.control_rate 把最新控制量（含新鲜度判定）推给链路客户端。
        void pushControl();
        /// 丢弃已缓存的控制量 (与 pushControl 的失效边沿同一套复位: 成形基点归零)。
        void dropControlCommand();
        void updateGimbalMode();

        // ---- raw 通道油门成形 (EMA + 线性斜坡), 仅 pushControl 定时器触碰 ----
        /// 油门成形每周期维护: 帧间隔 dt 更新 + 上锁/旁路边沿复位。持 mtx_cmd。
        void throttleShapeMaintenance();
        /// 目标油门 -> EMA 平滑 + 斜坡限速后的输出。持 mtx_cmd。
        double shapeThrottle(double target);
        apm_bridge::ThrottleShaper throttle_shaper;
        std::chrono::steady_clock::time_point shape_last_tick{};
        bool shape_last_valid = false;
        double shape_dt_s = 0.0;      // 本周期成形用的帧间隔 (s, 已钳制)
        double shape_dt_cap_s = 0.05; // 停顿后单帧允许的最大成形推进时间 (5 控制周期)
        bool shape_armed_prev = false;   // 上一周期解锁反馈 (上锁边沿 -> 斜坡基点归零)
        bool shape_bypass_prev = false;  // 上一周期是否力通道/motor_direct 旁路
        // 成形器首次使用判定尚未做出: 仅当此刻 landed_state == IN_AIR (空中桥
        // 重启, 电机实际状态未知) 时基点直通首条指令保连续性; 否则从 0 爬坡。
        bool shape_first_use = true;

        void ctrlCommandCallback(const quadrotor_msgs::msg::ControlCommand::SharedPtr command);
        void ctrlCommandRawCallback(const quadrotor_msgs::msg::ControlCommand::SharedPtr command);
        void armCallback(const std_msgs::msg::Bool::SharedPtr msg);
        void offboardCallback(const std_msgs::msg::Bool::SharedPtr msg);
        void rcTriggerUpdate(const uint16_t *channels, size_t count);
        // 视觉锁定迟滞判定: 当前锁定, 或距最近一次锁定不足 TRACKING_HOLDOVER_S。
        // 供 MISSION 脉冲发射条件使用 (tracker 丢失->重捕的空档不拒发)。
        bool visionLockHoldover() const;

        // ---- 链路回调 (读取线程上下文) ----
        // 遥测时间戳单调性保护: 对时模型重拟合/重锁定造成的 hostUs 回退 (本地时钟未跳变)
        // 丢弃该帧; 本地时钟真的被改动则重新基线。只在读取线程使用。
        apm_bridge::TelemetryStampGuard telemetry_stamps_;
        std::atomic<uint64_t> telemetry_dropped{0};
        void handleFast(const custom_link::protocol::PayloadFast &p, int64_t hostUs);
        void handleMedium(const custom_link::protocol::PayloadMedium &p, int64_t hostUs);
        void handleSlow(const custom_link::protocol::PayloadSlow &p, int64_t hostUs);
        void handleOdometry(const custom_link::protocol::PayloadOdometry &p, int64_t hostUs);
        void handleEscTelemetry(const custom_link::protocol::PayloadEscTelemetry &p, int64_t hostUs);
        void publishImu(int64_t hostUs);
        void publishState(uint32_t mode_flags, bool armed);

        // ---- 参数 ----
        quadratic_thrust_model::PropulsionModel propulsion; // quadratic_thrust_model_manual.md §4 在线反解模型
        std::atomic_bool motor_idle_known{false}; // propulsion.u_idle 已由飞控 CLI 读回 (持 mtx_kp 写 u_idle 后置位)
        // §3.2 曲线判据 (dF/du>0 on [u_idle,1], 判据窗口依赖 u_idle) 已在真实 FC
        // motor_idle 下复检通过; 未通过时力指令被拒 (raw 通道不受影响)。
        std::atomic_bool propulsion_valid{false};
        double voltage_lpf_hz = 3.0; // §4 母线电压低通截止频率 (2~5 Hz)
        double gravity = 9.80665;
        double mass = 2.0;
        int n_lipo_cells = 6;
        double battery_capacity_mah = 13000.0; // 电池整包容量 (mAh)，0 = 未知
        int channel_trigger = 6;
        bool voltage_compensation = false;
        bool baro_compensation = true;

        std::string imu_frame_id = "base_link";
        double orientation_variance = 0.0;
        double angular_velocity_variance = 0.0;
        double linear_acceleration_variance = 0.0;

        double control_timeout = 0.5;
        double rate_limit_dps = 0.0;      // 发送前角速度限幅 (deg/s), 0 = 不限制
        double angle_limit_deg = 0.0;     // 角度模式 roll/pitch 限幅 (deg), 0 = 不限制

        std::unique_ptr<custom_link::Client> client;
        bool airsim_enabled = false;
        bool mission_gimbal_on_ground = false;

        // ---- 共享状态 ----
        // §4 在线反解输入: 环境折算系数 (P0/P)·(T/T0)、低通后的母线电压与总电流
        std::mutex mtx_kp;
        double env_factor = 1.0;
        double baro_temperature_c = 0.0;
        quadratic_thrust_model::LowPassFilter voltage_lpf;
        quadratic_thrust_model::LowPassFilter current_lpf;
        int64_t last_battery_us = 0;

        std::mutex mtx_cmd;
        // 控制设定点（FLU 系）：角速度模式 = 三轴 rad/s；角度模式 = roll/pitch rad + yaw rad/s
        std::array<double, 3> cmd_setpoints{{0.0, 0.0, 0.0}};
        double cmd_thrust = 0.0; // raw 通道: Betaflight 集体油门 0..1.0
        double cmd_force = 0.0;  // 力通道: 期望总推力 F_req (N)
        bool cmd_force_mode = false; // true: 每个控制周期按 §4 由 cmd_force 反解油门
        rclcpp::Time cmd_stamp{0, 0, RCL_ROS_TIME};
        bool cmd_valid = false;
        bool cmd_angle = false;
        // mode_req=1 (motor-direct bench mode): 纯集体油门, FC 侧 PID 差动旁路。
        // 仅 raw 话题的 MOTOR_DIRECT 指令置位; 力指令路径恒 false。
        bool cmd_motor_direct = false;
        bool set_unarm = false;

        // 姿态/IMU 快照（0x10 读取线程写，本线程发布）
        std::mutex mtx_att;
        // 姿态四元数 w,x,y,z（FLU->ENU，已归一化），0x10 直通解码
        std::array<double, 4> quat_flu_enu{{1.0, 0.0, 0.0, 0.0}};
        std::array<double, 3> gyro_flu{{0.0, 0.0, 0.0}};
        std::array<double, 3> accel_flu{{0.0, 0.0, 0.0}};
        bool att_valid = false;

        std::atomic_bool armed{false};
        std::atomic_uint8_t landed_state{mavros_msgs::msg::ExtendedState::LANDED_STATE_UNDEFINED};
        std::atomic_bool in_tracking{false};
        // 最近一次视觉锁定为 true 的时刻 (节点时钟秒)。MISSION 脉冲判定用迟滞宽限:
        // tracker 丢失->重捕期间 /fpv/tracker_state 短暂离开 2 (nanotrack 惯性耗尽到
        // 重初始化, 实测 ~0.3-0.7 s), 单采样门控会在脉冲判定瞬间恰好拒发
        // (2026-11-09 orbit 4.5 m/s 发射失败)。0 = 从未锁定。
        std::atomic<double> tracking_hold_s{0.0};
        std::atomic_bool radar_tracking{false};
        std::atomic_bool in_mission{false};
        // 飞控正在自己飞 (0x12 mode_flags 带 AUTOPILOT/GPS_RESCUE/FAILSAFE: 一键返航、飞行计划、
        // 失效保护)。返航是飞行员要的,伴飞计算机没有任何理由在它之上再启动任务。
        std::atomic_bool fc_autonomous{false};
        // 落地判定 (landed_state.h): 只在链路读取线程使用 (handleMedium 逐帧喂高度, publishState 按慢帧
        // 判定); 结论经 landed_state 交给其它线程。
        apm_bridge::LandedStateDetector landed_detector;
        bool armed_feedback_valid = false;
        /// 上次 /fpv/offboard 日志电平：2 Hz level 保活连续同电平，仅变化时记日志。
        std::optional<bool> last_offboard_log_level;

        std::atomic_bool in_hover{false};
        std::atomic_bool use_rate{false};
        std::atomic_bool rc_manual{true};

        apm_bridge::EMAFilter<double, 1> ema{50};
        std::unique_ptr<apm_bridge::Gimbal> gimbal;
    };

} // namespace custom_link_bridge
