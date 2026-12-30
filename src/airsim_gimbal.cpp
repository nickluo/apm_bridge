#include "airsim_gimbal.h"
#include "gimbal.h"

#include <stdexcept>

#ifdef APM_BRIDGE_AIRSIM
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <map>
#include <mutex>
#include <optional>
#include <thread>
#include <rpc/client.h>
#include <rpc/rpc_error.h>
#include <rpc/msgpack.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace custom_link_bridge
{
    namespace
    {
        struct RpcVector
        {
            double x_val = 0, y_val = 0, z_val = 0;
            MSGPACK_DEFINE_MAP(x_val, y_val, z_val);
        };
        struct RpcQuaternion
        {
            double x_val = 0, y_val = 0, z_val = 0, w_val = 1;
            MSGPACK_DEFINE_MAP(x_val, y_val, z_val, w_val);
        };
        struct RpcPose
        {
            RpcVector position;
            RpcQuaternion orientation;
            MSGPACK_DEFINE_MAP(position, orientation);
        };
        using ObjectMap = std::map<std::string, RPCLIB_MSGPACK::object>;

        tf2::Quaternion readQuaternion(const ObjectMap &pose)
        {
            const auto q = pose.at("orientation").as<ObjectMap>();
            tf2::Quaternion result(q.at("x_val").as<double>(), q.at("y_val").as<double>(),
                                   q.at("z_val").as<double>(), q.at("w_val").as<double>());
            if (!std::isfinite(result.length2()) || result.length2() < 1e-12)
                throw std::runtime_error("Invalid AirSim quaternion");
            return result.normalized();
        }

        tf2::Vector3 readPosition(const ObjectMap &pose)
        {
            const auto p = pose.at("position").as<ObjectMap>();
            tf2::Vector3 result(p.at("x_val").as<double>(), p.at("y_val").as<double>(),
                                p.at("z_val").as<double>());
            if (!std::isfinite(result.length2()))
                throw std::runtime_error("Invalid AirSim position");
            return result;
        }

        tf2::Quaternion nedToEnu(const tf2::Quaternion &ned)
        {
            const double h = std::sqrt(0.5);
            return tf2::Quaternion(h, h, 0, 0) * ned * tf2::Quaternion(1, 0, 0, 0);
        }

        tf2::Quaternion enuRelativeToFrd(const tf2::Quaternion &relative)
        {
            return tf2::Quaternion(relative.x(), -relative.y(), -relative.z(), relative.w());
        }
    }

    class AirsimGimbal::Impl
    {
    public:
        Impl(rclcpp::Node &node, Callback callback)
            : node_(node), callback_(std::move(callback)), cfg_(xfrobot::GimbalConfig::fromParameters(node)),
              aim_target_degrees_(cfg_.aimTargetDegrees()), tracking_(cfg_.tracking)
        {
            if (!callback_)
                throw std::invalid_argument("Gimbal orientation callback is required");
            host_ = node_.declare_parameter<std::string>("airsim.host", "127.0.0.1");
            port_ = node_.declare_parameter<int>("airsim.port", 41451);
            vehicle_ = node_.declare_parameter<std::string>("airsim.vehicle_name", "Copter");
            camera_ = node_.declare_parameter<std::string>("airsim.camera_name", "0");
            timeout_ = node_.declare_parameter<double>("airsim.timeout", 1.0);
            // MISSION and HORIZON hand the simulator the camera's WORLD orientation (RPC
            // simSetCameraOrientationWorld, into the camera's gimbal plant: Gimbal.ServoTimeConstant),
            // instead of a pose relative to an airframe pose read one or two RPC earlier. With a
            // relative pose the airframe's rotation between that read and the call landing (about
            // 10-15 ms x body rate) goes straight into where the camera points. Needs a simulator
            // plugin that has the plant and the RPC (2026-11-27).
            world_commands_ = node_.declare_parameter<bool>("airsim.world_orientation_commands", false);
            if (port_ <= 0 || port_ > 65535 || !std::isfinite(timeout_) || timeout_ <= 0)
                throw std::invalid_argument("Invalid AirSim gimbal port or timeout");
            RCLCPP_INFO(node_.get_logger(),
                        "AirSim gimbal owns camera pose; set camera Gimbal.Stabilization=0 to avoid competing controllers");
            if (world_commands_)
                RCLCPP_INFO(node_.get_logger(), "AirSim gimbal: MISSION/HORIZON send world camera orientations (gimbal plant)");
        }

        ~Impl() { stop(); }
        void start()
        {
            if (running_.exchange(true))
                return;
            thread_ = std::thread([this]() { run(); });
        }
        void stop()
        {
            running_ = false;
            wake_.notify_all();
            if (thread_.joinable())
                thread_.join();
        }
        void updateVehicleState(const sensor_msgs::msg::Imu &imu)
        {
            tf2::Quaternion q;
            tf2::fromMsg(imu.orientation, q);
            if (!std::isfinite(q.length2()) || q.length2() < 1e-12)
            {
                RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                     "Ignoring invalid vehicle orientation for AirSim gimbal");
                return;
            }
            q.normalize();
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            vehicle_heading_ = yaw;
        }
        void setMode(apm_bridge::GimbalMode mode)
        {
            const auto previous = mode_.exchange(mode);
            if (mode == apm_bridge::GimbalMode::AIM && previous != mode &&
                std::abs(aim_target_degrees_[1] - (90.0 - cfg_.pitch_aim_deg)) > 1e-6)
                RCLCPP_WARN(node_.get_logger(),
                    "AIM requested %.2f deg body-relative pitch (-90 + pitch_aim), limited to %.2f deg by mechanical travel",
                    -90.0 + cfg_.pitch_aim_deg, -aim_target_degrees_[1]);
        }
        void updateTargetLos(const apm_bridge::TargetLos &target) { tracking_.update(target); }
        void updateRateCommand(const apm_bridge::GimbalRateCommand &command) { tracking_.updateRateCommand(command); }

    private:
        double missionBank(const tf2::Quaternion &body, const tf2::Quaternion &camera)
        {
            double r, p, heading;
            tf2::Matrix3x3(body).getRPY(r, p, heading);
            const tf2::Matrix3x3 joint(body.inverse() * camera);
            if (cfg_.yaw.present)
                heading += std::atan2(-joint[0][1], joint[1][1]);
            const tf2::Vector3 forward(std::cos(heading), std::sin(heading), 0);
            const tf2::Vector3 level_left(-forward.y(), forward.x(), 0);
            auto left = tf2::quatRotate(camera, tf2::Vector3(0, 1, 0));
            left -= forward * left.dot(forward);
            if (left.length2() < 1e-12)
            {
                RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                    "MISSION camera bank is unobservable; holding roll rate at zero");
                return 0;
            }
            return std::atan2(level_left.cross(left).dot(forward), level_left.dot(left));
        }

        tf2::Quaternion horizonOrientation(const tf2::Quaternion &body)
        {
            const auto forward = tf2::quatRotate(body, tf2::Vector3(1, 0, 0));
            const double horizontal = std::hypot(forward.x(), forward.y());
            if (horizontal > 1e-6)
                horizon_heading_ = std::atan2(forward.y(), forward.x());
            const tf2::Vector3 f(std::cos(horizon_heading_), std::sin(horizon_heading_), 0);
            const tf2::Vector3 reference(-f.y(), f.x(), 0);
            auto left = tf2::quatRotate(body, tf2::Vector3(0, 1, 0));
            left -= f * left.dot(f);
            const double bank = cfg_.roll.present ? 0.0 :
                std::atan2(reference.cross(left).dot(f), reference.dot(left));
            return tf2::Quaternion(tf2::Vector3(0, 0, 1), horizon_heading_) *
                tf2::Quaternion(tf2::Vector3(0, 1, 0), -cfg_.pitch_hold_deg * M_PI / 180.0) *
                tf2::Quaternion(tf2::Vector3(1, 0, 0), bank);
        }

        void run()
        {
            rpc::client client(host_, static_cast<uint16_t>(port_));
            client.set_timeout(static_cast<int64_t>(timeout_ * 1000));
            std::optional<tf2::Quaternion> previous;
            std::optional<tf2::Quaternion> mission_world;
            double last_sample_time = 0;
            double last_control_time = node_.now().seconds();
            std::optional<tf2::Vector3> mount_position;
            auto previous_mode = mode_.load();
            apm_bridge::GimbalAngleTrajectory trajectory(cfg_.tracking);
            bool trajectory_ready = false;
            while (running_)
            {
                try
                {
                    const auto response = client.call("simGetCameraInfo", camera_, vehicle_);
                    const auto camera_stamp = node_.now();
                    const auto info = response.get().as<ObjectMap>();
                    const auto pose = info.at("pose").as<ObjectMap>();
                    tf2::Quaternion enu = nedToEnu(readQuaternion(pose));
                    // Measured camera attitude as reported by the simulator. The published
                    // /fpv/gimbal orientation and the angular-velocity finite differencing use
                    // THIS value: it is the best available truth of where the camera actually
                    // points. (On hardware the equivalent estimate is body attitude composed
                    // with the encoder joint angles — also the ACTUAL mount state, not a
                    // projection of it.) Projecting the measured pose onto the actuable-joint
                    // manifold below is only for the control chain: when the body rolls/yaws
                    // faster than the mount can follow, body^-1 * camera contains roll/yaw
                    // components OFF the manifold, and the no-yaw joint extraction absorbs
                    // them into the pitch angle — the reconstructed attitude then diverges
                    // from the real camera (observed ~2x angular exaggeration of camera
                    // error at |roll| > 60 deg, 2026-11-08 intercept runs). Consumers that
                    // derotate image measurements with this stream (interceptor UKF) and the
                    // mission camera-error supervision must see the measured attitude.
                    const tf2::Quaternion measured_enu = enu;
                    const auto vehicle_response = client.call("simGetVehiclePose", vehicle_);
                    const auto vehicle_pose = vehicle_response.get().as<ObjectMap>();
                    const auto body_ned = readQuaternion(vehicle_pose);
                    const auto body = nedToEnu(body_ned);
                    const apm_bridge::GimbalAxes axes{cfg_.roll.present, cfg_.pitch.present, cfg_.yaw.present};
                    // 安装旋转与真机位姿链一致 (gimbal.mount_rotation): 测量位姿
                    // 向关节流形投影时同乘/同除 mount。
                    enu = apm_bridge::gimbalCameraToWorld(body,
                        apm_bridge::gimbalJointAngles(body.inverse() * enu, axes, cfg_.mount), axes, cfg_.mount);
                    if (!mount_position)
                        mount_position = tf2::quatRotate(body_ned.inverse(),
                            readPosition(pose) - readPosition(vehicle_pose));
                    const double control_time = node_.now().seconds();
                    const double elapsed = control_time - last_control_time;
                    const double dt = std::clamp(elapsed, 0.0, 0.1);
                    last_control_time = control_time;
                    auto measured_joints = apm_bridge::gimbalJointAngles(body.inverse() * enu, axes, cfg_.mount);
                    for (auto &value : measured_joints)
                        value *= 180 / M_PI;
                    if (!trajectory_ready || elapsed <= 0 || elapsed > .3)
                    {
                        trajectory.reset(measured_joints);
                        trajectory_ready = true;
                        previous.reset();
                    }
                    const auto mode = mode_.load();
                    if (mode != previous_mode)
                    {
                        tracking_.reset();
                        mission_world.reset();
                        previous_mode = mode;
                        roll_hold_active_ = false;
                        external_command_active_ = false;   // a new mode logs the first step that executes the command
                    }
                    // MISSION 的滚转轴随动 (多轴机型) 用图像左相对水平左的坡角 (既有实现;
                    // 真机喂的是 -cam_angle[0], 载机带俯仰时两者不同, 本次未动)。
                    const double bank = mode == apm_bridge::GimbalMode::MISSION ? missionBank(body, enu) : 0.0;
                    // 单轴滚转保护的输入与真机同一量: vendor cam_angle[0] = 云台俯仰轴 (相机 Y,
                    // 图像左) 相对水平面的倾角 —— 单轴云台下就是载机 Y 轴的倾角, 与关节角无关
                    // (2026-12-14 台架: 俯仰 95°/110° 时 cam_angle[0] 仍是底座的 -4°)。不能用相机
                    // 姿态的 ZYX 欧拉滚转 (绕光轴): 光轴在世界天顶 ±10° 内被放大 (坡度 28–33° 就
                    // 过 75° 门限), 过顶后折叠成 180° —— 相机过顶时任务结束交给 HORIZON 会误触发
                    // 保护, 相机停在天顶不回平, 而真机回平。
                    const tf2::Matrix3x3 camera_world(enu);
                    const double protection_roll = std::atan2(camera_world[2][1],
                        std::hypot(camera_world[0][1], camera_world[1][1]));
                    if (!roll_hold_active_ && std::abs(protection_roll) > cfg_.roll_hold_enter_deg * M_PI / 180.0)
                        roll_hold_active_ = true;
                    else if (roll_hold_active_ && std::abs(protection_roll) < cfg_.roll_hold_exit_deg * M_PI / 180.0)
                        roll_hold_active_ = false;
                    const bool protection = cfg_.model == xfrobot::GimbalModel::C20S && roll_hold_active_;
                    tf2::Quaternion relative(0, 0, 0, 1);
                    if (mode == apm_bridge::GimbalMode::AIM)
                        relative = apm_bridge::gimbalCameraToWorld(tf2::Quaternion(0, 0, 0, 1),
                            {aim_target_degrees_[0] * M_PI / 180, aim_target_degrees_[1] * M_PI / 180,
                             aim_target_degrees_[2] * M_PI / 180}, axes);
                    else if (mode == apm_bridge::GimbalMode::HORIZON)
                        relative = body.inverse() * (protection ? enu : horizonOrientation(body));
                    else if (mode == apm_bridge::GimbalMode::MISSION)
                    {
                        if (!mission_world)
                            mission_world = enu;
                        // 导引节点 (drone_interceptor) 的速率指令有效且未过期时执行它, 否则用本
                        // 控制器自己的 LOS 律 (回退); 之后的世界姿态积分、窗口门与行程钳制对两者
                        // 一视同仁。与串口后端 updateMissionControl 同一语义。
                        std::array<double, 3> rates{};
                        const std::array<bool, 3> axes_present = {cfg_.roll.present, cfg_.pitch.present, cfg_.yaw.present};
                        using MissionLaw = apm_bridge::GimbalTrackingController::MissionLaw;
                        MissionLaw law = MissionLaw::OwnStale;
                        // 单轴滚转保护带内 (或 dt 为 0 的一拍) 两条律都不跑: 相机保持, 见下方的保护分支
                        const bool law_ran = dt > 0 && !protection;
                        if (law_ran)
                            law = tracking_.stepMissionLaw(rates, cfg_.roll.present ? -bank : 0.0, dt,
                                apm_bridge::GimbalTrackingController::Clock::now(), axes_present);
                        else
                            tracking_.reset();
                        const bool external = law == MissionLaw::External;
                        // 只在有一拍真的跑了律时记切换; 回到自己律的原因也写出来: 导引节点声明无效的
                        // 指令, 还是没有新鲜的指令 (断流或超过 command_timeout)。
                        if (law_ran && external != external_command_active_)
                        {
                            external_command_active_ = external;
                            RCLCPP_INFO(node_.get_logger(), external
                                ? "MISSION gimbal: executing the guidance node's rate command"
                                : law == MissionLaw::OwnInvalid
                                    ? "MISSION gimbal: the guidance node's rate command is invalid (valid = false); own LOS law"
                                    : "MISSION gimbal: no fresh rate command from the guidance node; own LOS law");
                        }
                        if (!external && !tracking_.fresh())
                            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                "MISSION gimbal: target LOS missing/stale; decelerating to locked hold");
                        const tf2::Vector3 omega(cfg_.roll.present ? rates[0] : 0.0,
                            rates[1], cfg_.yaw.present ? rates[2] : 0.0);
                        const double speed = omega.length();
                        const tf2::Quaternion delta = speed > 1e-9 ?
                            tf2::Quaternion(omega / speed, speed * dt) : tf2::Quaternion(0, 0, 0, 1);
                        relative = body.inverse() * *mission_world * delta;
                    }
                    if (mode == apm_bridge::GimbalMode::MISSION || mode == apm_bridge::GimbalMode::HORIZON)
                    {
                        // 仅机械行程位置钳制。MISSION 窗口不再在此位置钳制: 阶跃窗外
                        // 姿态到边界会在接管瞬间跳变相机, 且按机体相对域钳制会扭曲
                        // mission_world 的世界姿态积分 —— 窗口改由下方关节域速率门控
                        // 执行 (vendor GimbalControl::updateMissionControl 同款语义)。
                        relative = cfg_.constrainMissionOrientation(relative);
                    }
                    if (protection && mode != apm_bridge::GimbalMode::AIM)
                    {
                        trajectory.reset(measured_joints);
                        relative = body.inverse() * enu;
                        if (mode == apm_bridge::GimbalMode::MISSION)
                            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                "MISSION gimbal: single-axis roll protection; the camera is held");
                    }
                    // 期望为机身系相机姿态; 安装旋转在此换算成关节目标 (恒等安装不变)
                    auto target_joints = apm_bridge::gimbalJointAngles(relative, axes, cfg_.mount);
                    for (size_t i = 0; i < target_joints.size(); ++i)
                    {
                        target_joints[i] *= 180 / M_PI;
                        if (i == 2 && cfg_.yaw.min_deg == cfg_.yaw.max_deg)
                            target_joints[i] = trajectory.positions()[i] + std::remainder(
                                target_joints[i] - trajectory.positions()[i], 360.0);
                    }
                    if (mode == apm_bridge::GimbalMode::MISSION && axes[1] &&
                        cfg_.missionJointMinDeg() < cfg_.missionJointMaxDeg())
                    {
                        // MISSION 俯仰窗口速率门控 (vendor 同款): 以实测关节位置判定,
                        // 只拦朝界外方向的目标, 允许回界 —— 接管瞬间窗外姿态平滑收敛
                        // 而非阶跃到边界。窗口边界 (missionJointMin/MaxDeg) 是相机相对机身
                        // 的 FLU 俯仰窗口经 mount 换算到的关节域, 与真机门控同一条边界;
                        // 实测关节同样带 mount, 所以仿真与真机在同一个安装下行为一致。
                        const double measured = measured_joints[1];
                        if (measured <= cfg_.missionJointMinDeg() && target_joints[1] < measured)
                            target_joints[1] = measured;
                        else if (measured >= cfg_.missionJointMaxDeg() && target_joints[1] > measured)
                            target_joints[1] = measured;
                    }
                    if (dt > 0)
                    {
                        if (mode == apm_bridge::GimbalMode::MISSION)
                        {
                            auto desired_rates = target_joints;
                            for (size_t i = 0; i < desired_rates.size(); ++i)
                                desired_rates[i] = (target_joints[i] - trajectory.positions()[i]) / dt;
                            // MISSION already limits LOS rates; do not low-pass vehicle stabilization twice.
                            trajectory.reset(target_joints, desired_rates);
                        }
                        else
                            trajectory.step(target_joints, dt, axes);
                    }
                    const xfrobot::GimbalAxisConfig limits[3] = {cfg_.roll, cfg_.pitch, cfg_.yaw};
                    for (size_t i = 0; i < target_joints.size(); ++i)
                    {
                        // 全模式仅机械行程位置钳制 (物理硬限); MISSION 窗口已由上方
                        // 速率门控执行, 不再参与位置钳制。
                        trajectory.constrain(i, limits[i].min_deg, limits[i].max_deg);
                        target_joints[i] = trajectory.positions()[i] * M_PI / 180;
                    }
                    relative = apm_bridge::gimbalCameraToWorld(tf2::Quaternion(0, 0, 0, 1), target_joints, axes, cfg_.mount);
                    if (mode == apm_bridge::GimbalMode::MISSION)
                        mission_world = body * relative;
                    const auto frd = enuRelativeToFrd(relative);
                    RpcPose command;
                    command.position = {mount_position->x(), mount_position->y(), mount_position->z()};
                    command.orientation = {frd.x(), frd.y(), frd.z(), frd.w()};
                    if (world_commands_ && (mode == apm_bridge::GimbalMode::MISSION || mode == apm_bridge::GimbalMode::HORIZON)) {
                        // the same orientation, as a world one: the plant keeps it whatever the airframe does
                        const tf2::Quaternion ned = nedToEnu(body * relative);
                        RpcQuaternion orientation;
                        orientation.x_val = ned.x();
                        orientation.y_val = ned.y();
                        orientation.z_val = ned.z();
                        orientation.w_val = ned.w();
                        client.call("simSetCameraOrientationWorld", camera_, orientation, vehicle_);
                    }
                    else {
                        client.call("simSetCameraPose", camera_, command, vehicle_);
                    }
                    auto msg = std::make_unique<sensor_msgs::msg::Imu>();
                    msg->header.stamp = camera_stamp;
                    msg->header.frame_id = "base_link";
                    msg->orientation = tf2::toMsg(measured_enu);
                    const tf2::Quaternion heading(tf2::Vector3(0, 0, 1), vehicle_heading_.load());
                    tf2::Matrix3x3(heading.inverse() * measured_enu).getRPY(msg->orientation_covariance[0],
                        msg->orientation_covariance[1], msg->orientation_covariance[2]);
                    msg->angular_velocity_covariance[0] = -1;
                    msg->linear_acceleration_covariance[0] = -1;
                    const double sample_time = rclcpp::Time(msg->header.stamp).seconds();
                    if (previous)
                    {
                        auto delta = previous->inverse() * measured_enu;
                        if (delta.w() < 0)
                            delta = tf2::Quaternion(-delta.x(), -delta.y(), -delta.z(), -delta.w());
                        const double sample_dt = sample_time - last_sample_time;
                        if (sample_dt > 1e-6 && sample_dt < 0.3)
                        {
                            const auto omega = delta.getAngle() > 1e-9 ?
                                delta.getAxis() * (delta.getAngle() / sample_dt) : tf2::Vector3(0, 0, 0);
                            msg->angular_velocity.x = omega.x();
                            msg->angular_velocity.y = omega.y();
                            msg->angular_velocity.z = omega.z();
                            msg->angular_velocity_covariance[0] = 0;
                        }
                    }
                    previous = measured_enu;
                    last_sample_time = sample_time;
                    callback_(std::move(msg));
                }
                catch (rpc::rpc_error &e)   // non-const: rpclib's get_error() is not const
                {
                    previous.reset();
                    // rpclib's what() is the same line for every failed call ("rpc::rpc_error during
                    // call"): name the call and quote the server. A plugin binary without an RPC this
                    // node sends answers "could not find function '<name>'" (2026-11-27).
                    std::string server_text;
                    try
                    {
                        server_text = e.get_error().get().as<std::string>();
                    }
                    catch (...)
                    {
                    }
                    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                         "AirSim gimbal API: %s failed%s%s", e.get_function_name().c_str(),
                                         server_text.empty() ? "" : ": ", server_text.c_str());
                }
                catch (const std::runtime_error &e)
                {
                    previous.reset();
                    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                         "AirSim gimbal API: %s", e.what());
                }
                catch (const std::out_of_range &e)
                {
                    previous.reset();
                    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                         "Invalid AirSim camera response: %s", e.what());
                }
                catch (const RPCLIB_MSGPACK::type_error &e)
                {
                    previous.reset();
                    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                                         "Invalid AirSim camera response type: %s", e.what());
                }
                std::unique_lock<std::mutex> lock(mutex_);
                wake_.wait_for(lock, std::chrono::milliseconds(20), [this]() { return !running_; });
            }
        }
        rclcpp::Node &node_;
        Callback callback_;
        xfrobot::GimbalConfig cfg_;
        std::array<double, 3> aim_target_degrees_;
        apm_bridge::GimbalTrackingController tracking_;
        bool external_command_active_ = false;
        std::string host_, vehicle_, camera_;
        int port_;
        double timeout_;
        bool world_commands_ = false;
        std::atomic_bool running_{false};
        std::atomic<double> vehicle_heading_{0.0};
        std::atomic<apm_bridge::GimbalMode> mode_{apm_bridge::GimbalMode::HORIZON};
        double horizon_heading_ = 0;
        bool roll_hold_active_ = false;
        std::thread thread_;
        std::mutex mutex_;
        std::condition_variable wake_;
    };

    AirsimGimbal::AirsimGimbal(rclcpp::Node &node, Callback callback)
        : impl_(std::make_unique<Impl>(node, std::move(callback))) {}
    AirsimGimbal::~AirsimGimbal() = default;
    void AirsimGimbal::start() { impl_->start(); }
    void AirsimGimbal::stop() { impl_->stop(); }
    void AirsimGimbal::updateVehicleState(const sensor_msgs::msg::Imu &imu, double) { impl_->updateVehicleState(imu); }
    void AirsimGimbal::setMode(apm_bridge::GimbalMode mode) { impl_->setMode(mode); }
    void AirsimGimbal::updateTargetLos(const apm_bridge::TargetLos &target) { impl_->updateTargetLos(target); }
    void AirsimGimbal::updateRateCommand(const apm_bridge::GimbalRateCommand &command) { impl_->updateRateCommand(command); }
}
#else
namespace custom_link_bridge
{
    class AirsimGimbal::Impl {};
    AirsimGimbal::AirsimGimbal(rclcpp::Node &, Callback)
    {
        throw std::runtime_error("AirSim gimbal unavailable: rebuild with -DAPM_BRIDGE_AIRSIM=ON -DAIRSIM_ROOT=<Cosys-AirSim checkout>, or disable airsim.gimbal_enabled");
    }
    AirsimGimbal::~AirsimGimbal() = default;
    void AirsimGimbal::start() {}
    void AirsimGimbal::stop() {}
    void AirsimGimbal::updateVehicleState(const sensor_msgs::msg::Imu &, double) {}
    void AirsimGimbal::setMode(apm_bridge::GimbalMode) {}
    void AirsimGimbal::updateTargetLos(const apm_bridge::TargetLos &) {}
    void AirsimGimbal::updateRateCommand(const apm_bridge::GimbalRateCommand &) {}
}
#endif
