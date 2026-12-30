#include "gimbal_interface.h"
#include "airsim_gimbal.h"
#include "gimbal.h"
#include "strapdown_gimbal.h"

#include <array>
#include <chrono>
#include <filesystem>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <vector>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#ifdef APM_BRIDGE_AIRSIM
#include <rpc/client.h>
#include <rpc/server.h>
#include <rpc/msgpack.hpp>
#endif

namespace
{
    static_assert(std::is_abstract_v<apm_bridge::Gimbal>);
    static_assert(std::is_base_of_v<apm_bridge::Gimbal, xfrobot::GimbalControl>);
    static_assert(std::is_base_of_v<apm_bridge::Gimbal, custom_link_bridge::AirsimGimbal>);
    static_assert(std::is_base_of_v<apm_bridge::Gimbal, apm_bridge::StrapdownGimbal>);

    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    uint16_t crc16(const uint8_t *bytes, size_t size)
    {
        uint16_t crc = 0;
        for (size_t i = 0; i < size; ++i)
        {
            crc ^= uint16_t(bytes[i]) << 8;
            for (int bit = 0; bit < 8; ++bit)
                crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
        }
        return crc;
    }

    class Capture
    {
    public:
        void receive(sensor_msgs::msg::Imu::UniquePtr msg)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            last_ = *msg;
            ++count_;
        }
        size_t count()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return count_;
        }
        sensor_msgs::msg::Imu last()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return last_;
        }
    private:
        std::mutex mutex_;
        sensor_msgs::msg::Imu last_;
        size_t count_ = 0;
    };

    class Pty
    {
    public:
        Pty()
        {
            fd = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
            require(fd >= 0 && ::grantpt(fd) == 0 && ::unlockpt(fd) == 0, "pty setup failed");
            const char *name = ::ptsname(fd);
            require(name != nullptr, "pty slave path unavailable");
            port = name;
        }
        ~Pty() { if (fd >= 0) ::close(fd); }
        int fd = -1;
        std::string port;
    };

    class SerialGimbalSimulator
    {
    public:
        SerialGimbalSimulator()
        {
            reply.sync[0] = 0xB5;
            reply.sync[1] = 0x9A;
            reply.gbc_stat = 4;
            reply.cmd.value = 4;
            reply.cmd.stat = 1;
        }
        void service()
        {
            std::array<uint8_t, 4096> input{};
            const auto count = ::read(pty.fd, input.data(), input.size());
            if (count > 0)
                buffer.insert(buffer.end(), input.begin(), input.begin() + count);
            while (buffer.size() >= sizeof(control))
            {
                if (buffer[0] != 0xA9 || buffer[1] != 0x5B)
                {
                    buffer.erase(buffer.begin());
                    continue;
                }
                const auto crc = crc16(buffer.data(), 38);
                require(crc == ((uint16_t(buffer[38]) << 8) | buffer[39]), "C20S control CRC");
                std::memcpy(&control, buffer.data(), sizeof(control));
                buffer.erase(buffer.begin(), buffer.begin() + sizeof(control));
                const auto checksum = crc16(reinterpret_cast<const uint8_t *>(&reply), 24);
                reply.crc[0] = checksum >> 8;
                reply.crc[1] = checksum & 0xff;
                require(::write(pty.fd, &reply, sizeof(reply)) == sizeof(reply), "C20S feedback write");
            }
        }
        Pty pty;
        xfrobot::Gbc2GcuPkt_t reply{};
        xfrobot::Gcu2GbcPkt_t control{};
    private:
        std::vector<uint8_t> buffer;
    };

    sensor_msgs::msg::Imu vehicle(double heading)
    {
        sensor_msgs::msg::Imu msg;
        msg.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), heading));
        msg.linear_acceleration.x = 1.237;
        msg.linear_acceleration.y = 2.345;
        msg.linear_acceleration.z = 9.80665 + .053;
        return msg;
    }

    void factoryDisabledAndErrors()
    {
        auto camera = std::make_shared<rclcpp::Node>("gimbal_default_camera_test");
        camera->declare_parameter<bool>("airsim.enabled", false);
        require(apm_bridge::createGimbal(*camera, [](auto) {}) != nullptr, "empty hardware port did not select strapdown camera");

        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                     rclcpp::Parameter("airsim.gimbal_enabled", false)});
        auto sim = std::make_shared<rclcpp::Node>("gimbal_sim_disabled_test", options);
        sim->declare_parameter<bool>("airsim.enabled", false);
        require(!apm_bridge::createGimbal(*sim, [](auto) {}), "disabled AirSim gimbal was constructed");

        options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                     rclcpp::Parameter("gimbal_port", "/invalid")});
        auto invalid = std::make_shared<rclcpp::Node>("gimbal_invalid_test", options);
        invalid->declare_parameter<bool>("airsim.enabled", false);
        bool rejected = false;
        try { apm_bridge::createGimbal(*invalid, [](auto) {}); }
        catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "AirSim accepted a hardware gimbal port");

        options.parameter_overrides({rclcpp::Parameter("gimbal.fixed_pitch", -20.0)});
        auto obsolete = std::make_shared<rclcpp::Node>("gimbal_obsolete_pitch_test", options);
        obsolete->declare_parameter<bool>("airsim.enabled", false);
        rejected = false;
        try { apm_bridge::createGimbal(*obsolete, [](auto) {}); }
        catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "obsolete fixed_pitch was silently ignored");

        options.parameter_overrides({rclcpp::Parameter("gimbal.model", "C20S"),
                                     rclcpp::Parameter("gimbal.pitch_aim", 55.0),
                                     rclcpp::Parameter("gimbal.pitch_hold", 18.0)});
        auto hardware = std::make_shared<rclcpp::Node>("gimbal_shared_pitch_test", options);
        const auto config = xfrobot::GimbalConfig::fromParameters(*hardware);
        require(config.pitch_hold_deg == 18.0f, "shared pitch_hold changed the hardware control target");
        // ROS 域期望 -90+55 = -35° (上仰 35°); 抬头域目标 90-55 = 35° (未触限位)。
        require(config.pitch_aim_deg == 55.0f && config.aimTargetDegrees()[1] == 35.0,
                "pitch_aim was coupled to HORIZON pitch_hold");
        require(hardware->has_parameter("gimbal.pitch_hold") && !hardware->has_parameter("gimbal.fixed_pitch"),
                "hardware declared more than one pitch parameter");
    }

    void aimAndMissionLimits()
    {
        for (const auto model : {xfrobot::GimbalModel::C20S, xfrobot::GimbalModel::C40D, xfrobot::GimbalModel::C200T})
        {
            auto config = xfrobot::GimbalConfig::defaultsFor(model);
            require(config.aimTargetDegrees()[1] == 40.0, "unreachable body +Z AIM was not limited safely");
            config.pitch.max_deg = 120;
            const auto fromPitch = [](double degrees) {
                return tf2::Quaternion(tf2::Vector3(0, 1, 0), -degrees * M_PI / 180.0);
            };
            for (double offset : {-10.0, 0.0, 10.0})
            {
                config.pitch_aim_deg = offset;
                const auto aim = config.aimTargetDegrees();
                const auto desired = fromPitch(aim[1]);
                const auto forward = tf2::quatRotate(desired, tf2::Vector3(1, 0, 0));
                // ROS 域期望 = -90+offset: 正 offset 使瞄准线自 +Z 向鼻端 (+X) 回摆。
                require(std::abs(forward.x() - std::sin(offset * M_PI / 180.0)) < 1e-8 &&
                        std::abs(forward.z() - std::cos(offset * M_PI / 180.0)) < 1e-8,
                        "AIM does not reference body FLU +Z with a pitch_aim offset");
                require(std::abs(desired.dot(config.constrainMissionOrientation(desired))) > .999999,
                        "joint-limit decomposition flipped the camera at 90-degree pitch");
            }
            const auto upper = config.constrainMissionOrientation(fromPitch(140));
            require(std::abs(upper.dot(fromPitch(120))) > .999999, "MISSION upper pitch limit failed");
            const auto lower = config.constrainMissionOrientation(fromPitch(-150));
            require(std::abs(lower.dot(fromPitch(-135))) > .999999, "MISSION lower pitch limit failed");
            config.pitch_aim_deg = 91;
            bool rejected = false;
            try { config.aimTargetDegrees(); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "invalid pitch_aim was accepted");
        }
    }

    void strapdownBackend()
    {
        Capture capture;
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("gimbal.pitch_hold", -30.0)});
        auto node = std::make_shared<rclcpp::Node>("strapdown_gimbal_test", options);
        node->declare_parameter<bool>("airsim.enabled", false);
        std::unique_ptr<apm_bridge::Gimbal> gimbal = apm_bridge::createGimbal(
            *node, [&](auto msg) { capture.receive(std::move(msg)); });
        require(node->has_parameter("gimbal.pitch_hold") && !node->has_parameter("gimbal.fixed_pitch"),
                "strapdown declared more than one pitch parameter");
        auto imu = vehicle(0);
        imu.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(1, 0, 0), M_PI / 4));
        imu.header.stamp.sec = 123;
        imu.header.stamp.nanosec = 456;
        imu.angular_velocity.z = 1.0;
        imu.angular_velocity_covariance = {1, 0, 0, 0, 4, 0, 0, 0, 9};
        gimbal->updateVehicleState(imu, 9.80665);
        require(capture.count() == 0, "strapdown emitted before start");
        gimbal->start();
        gimbal->start();
        gimbal->updateVehicleState(imu, 9.80665);
        require(capture.count() == 1, "strapdown did not publish once per vehicle update");
        const auto msg = capture.last();
        tf2::Quaternion q;
        tf2::fromMsg(msg.orientation, q);
        const auto forward = tf2::quatRotate(q, tf2::Vector3(1, 0, 0));
        require(std::abs(forward.x() - std::sqrt(.75)) < 1e-6 &&
                std::abs(forward.y() + std::sqrt(.125)) < 1e-6 &&
                std::abs(forward.z() - std::sqrt(.125)) < 1e-6,
                "strapdown mount was added as Euler angles or composed in the wrong order");
        require(std::abs(msg.angular_velocity.x - .5) < 1e-6 &&
                std::abs(msg.angular_velocity.z - std::sqrt(.75)) < 1e-6,
                "strapdown did not rotate body rates to camera FLU");
        require(std::abs(msg.angular_velocity_covariance[0] - 3) < 1e-6 &&
                std::abs(msg.angular_velocity_covariance[4] - 4) < 1e-6 &&
                std::abs(msg.angular_velocity_covariance[8] - 7) < 1e-6 &&
                std::abs(msg.angular_velocity_covariance[2] - std::sqrt(12.0)) < 1e-6 &&
                std::abs(msg.angular_velocity_covariance[6] - std::sqrt(12.0)) < 1e-6,
                "strapdown angular covariance frame is incorrect");
        require(msg.header.frame_id == "base_link" && msg.header.stamp == imu.header.stamp,
                "strapdown did not preserve sample time and the callback frame contract");
        require(msg.linear_acceleration_covariance[0] == -1, "strapdown fabricated camera acceleration");
        imu = vehicle(M_PI_2);
        gimbal->updateVehicleState(imu, 9.80665);
        tf2::fromMsg(capture.last().orientation, q);
        const auto north_up = tf2::quatRotate(q, tf2::Vector3(1, 0, 0));
        require(std::abs(north_up.x()) < 1e-6 &&
                std::abs(north_up.y() - std::sqrt(.75)) < 1e-6 &&
                std::abs(north_up.z() - .5) < 1e-6, "negative fixed pitch must point above the body forward axis");
        require(std::abs(capture.last().orientation_covariance[1] + M_PI / 6) < 1e-6,
                "strapdown legacy heading-relative pitch has the wrong sign");
        imu.angular_velocity_covariance[0] = -1;
        gimbal->updateVehicleState(imu, 9.80665);
        require(capture.last().angular_velocity_covariance[0] == -1, "strapdown lost angular availability flag");
        const auto count = capture.count();
        sensor_msgs::msg::Imu invalid;
        invalid.orientation.w = 0.0;
        gimbal->updateVehicleState(invalid, 9.80665);
        require(capture.count() == count, "invalid vehicle quaternion was published");
        gimbal->stop();
        gimbal->stop();
        gimbal->updateVehicleState(imu, 9.80665);
        require(capture.count() == count, "strapdown published after stop");
        gimbal->start();
        gimbal->updateVehicleState(imu, 9.80665);
        require(capture.count() == count + 1, "strapdown did not restart");
        gimbal->stop();

        Capture down_capture;
        options.parameter_overrides({rclcpp::Parameter("gimbal.pitch_hold", 30.0)});
        auto down_node = std::make_shared<rclcpp::Node>("strapdown_positive_pitch_test", options);
        down_node->declare_parameter<bool>("airsim.enabled", false);
        auto down_camera = apm_bridge::createGimbal(*down_node, [&](auto msg) { down_capture.receive(std::move(msg)); });
        down_camera->start();
        down_camera->updateVehicleState(vehicle(M_PI_2), 9.80665);
        tf2::fromMsg(down_capture.last().orientation, q);
        require(std::abs(tf2::quatRotate(q, tf2::Vector3(1, 0, 0)).z() + .5) < 1e-6,
                "positive fixed pitch must point below the body forward axis");
        down_camera->stop();

        for (double pitch : {181.0, std::numeric_limits<double>::quiet_NaN()})
        {
            options.parameter_overrides({rclcpp::Parameter("gimbal.pitch_hold", pitch)});
            auto bad = std::make_shared<rclcpp::Node>("strapdown_invalid_pitch_test", options);
            bad->declare_parameter<bool>("airsim.enabled", false);
            bool rejected = false;
            try { apm_bridge::createGimbal(*bad, [](auto) {}); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "invalid fixed camera pitch was accepted");
        }
        std::cout << "PASS: strapdown factory, mixed attitude, FLU rates/covariance, lifecycle and input validation\n";
    }

    tf2::Matrix3x3 jointRotation(double roll, double pitch, double yaw)
    {
        const double cr = std::cos(roll), sr = std::sin(roll);
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        const tf2::Matrix3x3 frd_to_flu(1, 0, 0, 0, -1, 0, 0, 0, -1);
        return frd_to_flu * tf2::Matrix3x3(cy, -sy, 0, sy, cy, 0, 0, 0, 1) *
            tf2::Matrix3x3(1, 0, 0, 0, cr, -sr, 0, sr, cr) *
            tf2::Matrix3x3(cp, 0, sp, 0, 1, 0, -sp, 0, cp) * frd_to_flu;
    }

    void jointKinematics()
    {
        tf2::Quaternion body;
        body.setRPY(.4, -.3, 1.2);
        const double radians = M_PI / 180;
        for (const auto &axes : {apm_bridge::GimbalAxes{false, true, false},
                                 apm_bridge::GimbalAxes{true, true, false},
                                 apm_bridge::GimbalAxes{true, true, true}})
            for (double roll : {-110.0, -90.0, -35.0, 0.0, 89.0, 90.0, 110.0})
                for (double pitch : {-110.0, -90.0, 0.0, 89.0, 90.0, 91.0, 110.0})
                {
                    const apm_bridge::GimbalJointAngles joints{roll * radians, pitch * radians, -.7};
                    const auto expected = tf2::Matrix3x3(body) * jointRotation(axes[0] ? joints[0] : 0,
                        axes[1] ? joints[1] : 0, axes[2] ? joints[2] : 0);
                    const auto actual = apm_bridge::gimbalCameraToWorld(body, joints, axes);
                    for (int axis = 0; axis < 3; ++axis)
                        require((tf2::Matrix3x3(actual).getColumn(axis) - expected.getColumn(axis)).length() < 1e-8,
                                "Joint order or FRD-to-FLU conversion differs from rotation-matrix ground truth");
                    const auto encoders = apm_bridge::gimbalJointAngles(body.inverse() * actual, axes);
                    require((axes[0] || encoders[0] == 0) && (axes[2] || encoders[2] == 0),
                            "Virtual encoder returned an absent axis");
                    const auto reconstructed = apm_bridge::gimbalCameraToWorld(body, encoders, axes);
                    require(std::abs(actual.dot(reconstructed)) > 1 - 1e-10,
                            "Virtual encoder decomposition lost pose at a roll/pitch singularity");
                }
        std::cout << "PASS: all-model joint rotation matrices, axis masks, roll singularities and pitch pole round-trips\n";
    }

    void mountRotation()
    {
        const double radians = M_PI / 180;
        tf2::Quaternion body;
        body.setRPY(.4, -.3, 1.2);
        const apm_bridge::GimbalAxes axes{true, true, true};
        // 真机立装矩阵 (custom_link_parameters.yaml), 作用在 FLU 链上: 三列 = 关节零位时
        // 相机 X (光轴)/Y (图像左)/Z (图像上) 在机体的方向 —— 光轴沿机体 +Z (朝天)、图像上
        // 朝机尾; 数值上是绕 FLU +Y 的 -90° 旋转。它的逆向 (光轴朝下) 作为对照安装。
        tf2::Matrix3x3 upright_matrix(0, 0, -1, 0, 1, 0, 1, 0, 0);
        tf2::Quaternion upright;
        upright_matrix.getRotation(upright);
        upright.normalize();
        tf2::Quaternion inverted;
        tf2::Matrix3x3(0, 0, 1, 0, 1, 0, -1, 0, 0).getRotation(inverted);
        inverted.normalize();

        // 1) 默认 mount (恒等) 与显式恒等 mount 逐位一致
        const apm_bridge::GimbalJointAngles joints{-.6, .45, .8};
        const auto plain = apm_bridge::gimbalCameraToWorld(body, joints, axes);
        const auto identity_mount = apm_bridge::gimbalCameraToWorld(
            body, joints, axes, tf2::Quaternion(0, 0, 0, 1));
        require(std::abs(plain.dot(identity_mount)) > 1 - 1e-12,
                "explicit identity mount differs from the default-argument pose");

        // 2) mount 正反往返: 前向复合后逆解恢复关节角 (含反向 90° 与复合旋转)
        tf2::Quaternion mount_compound;
        tf2::Matrix3x3(upright_matrix * tf2::Matrix3x3(
            std::cos(.5), -std::sin(.5), 0, std::sin(.5), std::cos(.5), 0, 0, 0, 1)
        ).getRotation(mount_compound);
        mount_compound.normalize();
        for (const auto &mount : {upright, inverted, mount_compound})
        {
            const auto pose = apm_bridge::gimbalCameraToWorld(body, joints, axes, mount);
            const auto recovered = apm_bridge::gimbalJointAngles(body.inverse() * pose, axes, mount);
            const auto rebuilt = apm_bridge::gimbalCameraToWorld(body, recovered, axes, mount);
            require(std::abs(pose.dot(rebuilt)) > 1 - 1e-10,
                    "mount-aware encoder decomposition lost the pose");
        }

        // 3) 复合序不变量: 零关节 + 水平机体 => 位姿恰为安装旋转本身; 立装矩阵下
        //    编码器零位的光轴 = 机体 +Z (朝天), 图像上 = 机体 -X (朝机尾)
        const auto zero_pose = apm_bridge::gimbalCameraToWorld(
            tf2::Quaternion(0, 0, 0, 1), {0, 0, 0}, axes, upright);
        require(std::abs(zero_pose.dot(upright)) > 1 - 1e-9,
                "zero joints must compose to the bare mount rotation");
        const auto zero_boresight = tf2::quatRotate(zero_pose, tf2::Vector3(1, 0, 0));
        const auto zero_image_up = tf2::quatRotate(zero_pose, tf2::Vector3(0, 0, 1));
        require(zero_boresight.z() > .9999 && zero_image_up.x() < -.9999,
                "upright mount: at encoder zero the camera must look along body +Z with image up toward the tail");
        // 4) 单俯仰轴: 光轴在机体 X-Z 平面内高出机头的仰角 = 关节角 + 90° (机头侧为负关节;
        //    2026-12-14 真机台架: 云台 IMU 俯仰 80°/水平/110° ↔ 关节 -10°/-95°/+17°)
        for (const double joint : {-110.0, -95.0, -10.0, 0.0, 17.0, 110.0})
        {
            const auto pose = apm_bridge::gimbalCameraToWorld(
                tf2::Quaternion(0, 0, 0, 1), {0, joint * radians, 0}, {false, true, false}, upright);
            const auto boresight = tf2::quatRotate(pose, tf2::Vector3(1, 0, 0));
            const double elevation = std::atan2(boresight.z(), boresight.x()) / radians;
            require(std::abs(boresight.y()) < 1e-12 &&
                    std::abs(std::remainder(elevation - (joint + 90), 360.0)) < 1e-9,
                    "upright mount: boresight elevation above the nose must be joint + 90 deg");
        }

        // 5) 参数校验: 尺寸/正交性/右手性/俯仰轴方向
        const auto make_node = [](const std::vector<double> &matrix) {
            rclcpp::NodeOptions options;
            options.parameter_overrides({rclcpp::Parameter(
                "gimbal.mount_rotation", matrix)});
            return std::make_shared<rclcpp::Node>("mount_param_test", options);
        };
        const std::vector<double> valid{0, 0, -1, 0, 1, 0, 1, 0, 0};   // 真机立装
        const auto mounted_config = xfrobot::GimbalConfig::fromParameters(*make_node(valid));
        require(std::abs(mounted_config.mountBoresightElevationDeg() - 90) < 1e-9,
                "the vehicle's mount must put the boresight 90 deg up at joint zero");
        // 俯仰轴偏离机体 Y 5° 仍在容差内
        xfrobot::GimbalConfig::fromParameters(*make_node({1, 0, 0, 0, .9961947, -.0871557, 0, .0871557, .9961947}));
        for (const auto &bad : std::vector<std::vector<double>>{
                 {1, 0, 0, 0, 1, 0},                            // 尺寸错
                 {1, 0, 0, 0, 2, 0, 0, 0, 1},                   // 非正交 (缩放)
                 {1, 0, 0, 0, 1, 0, 0, 0, -1},                  // 反射 (det=-1)
                 {1, 0, 0, 0, .8660254, -.5, 0, .5, .8660254},   // 俯仰轴偏离机体 Y 30°
                 {0, 0, 1, 0, -1, 0, 1, 0, 0}})                 // 相机绕自身光轴翻装 180°: 俯仰轴指向机体 -Y
            try
            {
                xfrobot::GimbalConfig::fromParameters(*make_node(bad));
                require(false, "invalid mount_rotation was accepted");
            }
            catch (const std::invalid_argument &)
            {
            }

        // 6) 参数语义 (用户 2026-12-14): pitch_aim 与 MISSION 窗口约束的是**相机相对机身的
        //    FLU 俯仰** (过天顶连续); 边界经安装换算到关节域, 两种安装描述同一个指向范围。
        auto aligned_config = xfrobot::GimbalConfig::fromParameters(*make_node({1, 0, 0, 0, 1, 0, 0, 0, 1}));
        auto upright_config = mounted_config;
        for (auto *config : {&aligned_config, &upright_config})
        {
            config->pitch.min_deg = -110;
            config->pitch.max_deg = 110;
            config->pitch_mission_min_deg = -20;
            config->pitch_mission_max_deg = 70;
        }
        require(std::abs(aligned_config.mountBoresightElevationDeg()) < 1e-9,
                "identity mount: boresight elevation at joint zero must be 0");
        require(std::abs(aligned_config.missionJointMinDeg() - 20) < 1e-9 && std::abs(aligned_config.missionJointMaxDeg() - 110) < 1e-9,
                "identity mount: window -20/70 must stay joint [20, 110]");
        require(std::abs(upright_config.missionJointMinDeg() + 70) < 1e-9 && std::abs(upright_config.missionJointMaxDeg() - 20) < 1e-9,
                "upright mount: window -20/70 must be joint [-70, 20] (20 deg above the nose to 20 deg past the zenith)");
        // 关节 -> 光轴仰角要经实际运动学链 (mount * Ry(-joint)) 来验, 不能拿两个换算函数互相比
        // (那对任何 δ 都恒等, 评审指出原断言不可能失败): ROS 相对俯仰 p 对应的关节, 在链里
        // 给出的光轴高出机头的仰角必须是 -p
        for (const double ros_pitch : {-110.0, -90.0, -45.0, -20.0})
            for (const auto *config : {&aligned_config, &upright_config})
            {
                const double joint = config->pitchJointForRosPitch(ros_pitch);
                const auto pose = apm_bridge::gimbalCameraToWorld(
                    tf2::Quaternion(0, 0, 0, 1), {0, joint * M_PI / 180, 0}, {false, true, false}, config->mount);
                const auto boresight = tf2::quatRotate(pose, tf2::Vector3(1, 0, 0));
                require(std::abs(boresight.y()) < 1e-9 &&
                        std::abs(std::atan2(boresight.z(), boresight.x()) * 180 / M_PI + ros_pitch) < 1e-9,
                        "the joint a ROS pitch maps to must put the boresight at that elevation above the nose (kinematic chain)");
            }
        // AIM: 同一个机身相对指向 (光轴高出机头 80°), 关节 80° 对 -10°
        aligned_config.pitch_aim_deg = upright_config.pitch_aim_deg = 10;
        require(std::abs(aligned_config.aimTargetDegrees()[1] - 80) < 1e-9 && std::abs(upright_config.aimTargetDegrees()[1] - 80) < 1e-9,
                "AIM must be the camera's pitch relative to the body whatever the mount");
        require(std::abs(aligned_config.pitchJointForRosPitch(-80) - 80) < 1e-9 &&
                std::abs(upright_config.pitchJointForRosPitch(-80) + 10) < 1e-9,
                "AIM joint must be 80 deg for identity and -10 deg for the upright mount");
        // 机械行程在关节域钳制: 立装 + 前向行程 -40° => 光轴最多低头到机头上方 50°
        upright_config.pitch.min_deg = -40;
        upright_config.pitch_aim_deg = 30;    // 光轴高出机头 60°: 关节 -30°, 行程内
        require(std::abs(upright_config.aimTargetDegrees()[1] - 60) < 1e-9, "AIM inside travel must not be limited");
        upright_config.pitch_aim_deg = 50;    // 高出机头 40°: 要关节 -50°, 钳到 -40° => 机头上方 50°
        require(std::abs(upright_config.aimTargetDegrees()[1] - 50) < 1e-9,
                "upright mount: the AIM travel clamp must act in the joint domain (edge)");
        upright_config.pitch_aim_deg = 80;    // 高出机头 10°: 要关节 -80°, 同样钳到机头上方 50°
        require(std::abs(upright_config.aimTargetDegrees()[1] - 50) < 1e-9,
                "upright mount: the AIM travel clamp must act in the joint domain (limited to 50 deg above the nose)");
        require(std::abs(upright_config.missionJointMinDeg() + 40) < 1e-9 && std::abs(upright_config.missionJointMaxDeg() - 20) < 1e-9,
                "upright mount: the window must be intersected with travel in the joint domain");
        // 窗口与行程是否相交取决于安装: ROS 窗口 [80°, 100°] 在恒等安装下是关节 [-100°, -80°]
        // (在行程 ±110° 内), 在立装下是关节 [-190°, -170°], 与行程不相交 => 拒绝启动
        const auto window_node = [&](const std::vector<double> &matrix, double mission_min, double mission_max) {
            rclcpp::NodeOptions options;
            options.parameter_overrides({rclcpp::Parameter("gimbal.mount_rotation", matrix),
                                         rclcpp::Parameter("gimbal.pitch_travel_min", -110.0),
                                         rclcpp::Parameter("gimbal.pitch_travel_max", 110.0),
                                         rclcpp::Parameter("gimbal.pitch_mission_min", mission_min),
                                         rclcpp::Parameter("gimbal.pitch_mission_max", mission_max)});
            return std::make_shared<rclcpp::Node>("mount_window_test", options);
        };
        (void)xfrobot::GimbalConfig::fromParameters(*window_node({1, 0, 0, 0, 1, 0, 0, 0, 1}, 170.0, 190.0));
        bool rejected = false;
        try { (void)xfrobot::GimbalConfig::fromParameters(*window_node(valid, 170.0, 190.0)); }
        catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "window outside travel under the upright mount was accepted");
        // 把立装矩阵按 FRD 写反号 [0,0,1; 0,1,0; -1,0,0] (运动学头文件旧注释的坐标系): 零位光轴
        // 朝机身上方在 FLU 里才是这个矩阵的反号 —— 这里零位朝下, 窗口 -20/70 换算成关节
        // [110, 200], 与行程 ±110° 的交集是空集 [110, 110] => 拒绝启动 (此前 lo == hi 让门控
        // 条件 limit_lo < limit_hi 恒假, 窗口被静默关闭)
        rejected = false;
        try { (void)xfrobot::GimbalConfig::fromParameters(*window_node({0, 0, 1, 0, 1, 0, -1, 0, 0}, -20.0, 70.0)); }
        catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "a MISSION window whose joint bounds do not overlap the travel was accepted (gate silently disabled)");
        std::cout << "PASS: mount rotation identity default, round-trips, composition invariant, "
                     "parameter validation and mount-aware AIM/MISSION window bounds\n";
    }

    void boresightElevation()
    {
        const double radians = M_PI / 180;
        // 1) |pitch| < 90° 内与 ZYX euler pitch 同值 (任意 roll/yaw): 提取的是
        //    机首世界仰角, ZYX pitch 的 asin 项与 roll/yaw 无关, 两者逐位一致
        for (double roll : {-60.0, -20.0, 0.0, 35.0, 80.0})
            for (double pitch : {-85.0, -45.0, -10.0, 0.0, 25.0, 60.0, 89.0})
                for (double yaw : {-170.0, -40.0, 0.0, 90.0, 160.0})
                {
                    tf2::Quaternion q;
                    q.setRPY(roll * radians, pitch * radians, yaw * radians);
                    double euler_roll, euler_pitch, euler_yaw;
                    tf2::Matrix3x3(q).getRPY(euler_roll, euler_pitch, euler_yaw);
                    const double extracted = apm_bridge::bodyBoresightElevationDeg(q);
                    require(std::abs(extracted + euler_pitch / radians) < 1e-6,
                            "boresight elevation must equal the (negated) ZYX pitch in range");
                }

        // 2) 纯俯仰扫描 -179°..+179°: 输出有限且逐步连续 (相邻 1° 步进跳变 < 2°)。
        //    过 ±90° 后非单调回落是方向仰角的几何本性 (方位翻转 180°), 不是跳变。
        double previous = apm_bridge::bodyBoresightElevationDeg(
            tf2::Quaternion(tf2::Vector3(0, 1, 0), -179.0 * radians));
        for (int deg = -178; deg <= 179; ++deg)
        {
            const double value = apm_bridge::bodyBoresightElevationDeg(
                tf2::Quaternion(tf2::Vector3(0, 1, 0), deg * radians));
            require(std::isfinite(value) && std::abs(value - previous) < 2.0,
                    "boresight elevation must stay finite and step-continuous across the pole");
            previous = value;
        }
        std::cout << "PASS: boresight elevation equals ZYX pitch in range and is "
                     "step-continuous across the vertical pole\n";
    }

    void hardwarePose(xfrobot::GimbalModel model)
    {
        SerialGimbalSimulator simulator;
        Capture capture;
        auto node = std::make_shared<rclcpp::Node>("gimbal_hardware_pose_test");
        auto config = xfrobot::GimbalConfig::defaultsFor(model);
        config.pitch.min_deg = -120;
        config.pitch.max_deg = 120;
        config.pitch_aim_deg = -15;
        config.tracking.max_rate_dps = 140;
        config.tracking.max_accel_dps2 = 600;
        xfrobot::GimbalControl gimbal(*node, simulator.pty.port, config,
            [&](auto msg) { capture.receive(std::move(msg)); });
        gimbal.setMode(apm_bridge::GimbalMode::AIM);
        gimbal.start();
        auto imu = vehicle(0);
        auto drive = [&](int milliseconds, bool update = true) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
            while (std::chrono::steady_clock::now() < end)
            {
                if (update)
                    gimbal.updateVehicleState(imu, 9.80665);
                simulator.service();
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        };
        drive(50, false);
        require(capture.count() == 0, "C20S published without vehicle attitude");
        simulator.reply.cam_rate[0] = 100;
        simulator.reply.cam_rate[1] = 200;
        simulator.reply.cam_rate[2] = -300;
        // Absolute Euler data must not enter body-relative encoder reconstruction.
        simulator.reply.cam_angle[0] = 17000;
        simulator.reply.cam_angle[1] = -8000;
        simulator.reply.cam_angle[2] = 15000;
        drive(200);
        const std::array<std::array<double, 4>, 7> poses{{
            {0, 0, 0, 0}, {30, 20, 40, 0}, {-35, 25, -70, 40},
            {15, -25, 110, 89}, {15, -25, 110, 91}, {0, 0, 170, 110}, {20, 10, -160, -110}}};
        for (const auto &pose : poses)
        {
            const double radians = M_PI / 180;
            tf2::Quaternion body;
            body.setRPY(pose[0] * radians, pose[1] * radians, pose[2] * radians);
            imu.orientation = tf2::toMsg(body);
            simulator.reply.mtr_angle[0] = std::lround(-pose[3] * 100); // 编码器低头正 (台架实测)
            simulator.reply.mtr_angle[1] = pose[3] < 0 ? -2300 : 3100;
            simulator.reply.mtr_angle[2] = pose[3] < 0 ? 17000 : -6500;
            const auto before = capture.count();
            drive(60);
            require(capture.count() > before, "C20S camera pose missing");
            const auto msg = capture.last();
            tf2::Quaternion actual;
            tf2::fromMsg(msg.orientation, actual);
            const auto expected = tf2::Matrix3x3(body) * jointRotation(
                config.roll.present ? simulator.reply.mtr_angle[1] * .01 * radians : 0,
                pose[3] * radians,
                config.yaw.present ? simulator.reply.mtr_angle[2] * .01 * radians : 0);
            for (int axis = 0; axis < 3; ++axis)
                require((tf2::Matrix3x3(actual).getColumn(axis) - expected.getColumn(axis)).length() < 1e-6,
                        "Encoder reconstruction lost coupled attitude, axis mask, FRD sign or pole branch");
            const apm_bridge::GimbalAxes axes{config.roll.present, config.pitch.present, config.yaw.present};
            tf2::Quaternion relative_expected;
            (tf2::Matrix3x3(body).transpose() * expected).getRotation(relative_expected);
            const auto round_trip = apm_bridge::gimbalCameraToWorld(body,
                apm_bridge::gimbalJointAngles(relative_expected, axes), axes);
            require(std::abs(actual.dot(round_trip)) > .999999, "Virtual encoders do not round-trip serial pose");
            const tf2::Quaternion heading(tf2::Vector3(0, 0, 1), pose[2] * radians);
            double r, p, y;
            tf2::Matrix3x3(heading.inverse() * actual).getRPY(r, p, y);
            require(std::abs(msg.orientation_covariance[0] - r) < 1e-6 &&
                    std::abs(msg.orientation_covariance[1] - p) < 1e-6 &&
                    std::abs(msg.orientation_covariance[2] - y) < 1e-6,
                    "C20S legacy Euler slots disagree with reconstructed pose");
            const auto relative = gimbal.getOrientationFLU();
            require(relative != nullptr, "C20S standalone pose missing");
            tf2::Quaternion relative_q;
            tf2::fromMsg(relative->orientation, relative_q);
            require(std::abs(actual.dot(heading * relative_q)) > .999999, "C20S heading applied twice");
            require(std::abs(msg.angular_velocity.x - 20 * radians) < 1e-5 &&
                    std::abs(msg.angular_velocity.y - 10 * radians) < 1e-5 &&
                    std::abs(msg.angular_velocity.z - 30 * radians) < 1e-5,
                    "C20S pitch/roll/yaw feedback order or FRD signs");
        }
        imu.orientation = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1)); // AIM 目标角回 105° (水平机身, 90-(-15))
        drive(1500);
        require(simulator.control.gbc[1].op_type == 2 && simulator.control.gbc[1].op_value == 1400,
                "C20S AIM rate did not saturate toward the corrected pitch target");
        drive(260, false);
        const auto stale_count = capture.count();
        drive(40, false);
        require(capture.count() == stale_count && !gimbal.getOrientationFLU(),
                "C20S fabricated pose with stale vehicle attitude");
        drive(60);
        require(capture.count() > stale_count, "C20S did not recover from stale vehicle attitude");
        const auto frozen = gimbal.getOrientationFLU();
        require(frozen != nullptr, "C20S cached pose missing");
        tf2::Quaternion next_body;
        next_body.setRPY(-.4, .2, 1.0);
        auto next_imu = imu;
        next_imu.orientation = tf2::toMsg(next_body);
        gimbal.updateVehicleState(next_imu, 9.80665);
        const auto unchanged = gimbal.getOrientationFLU();
        require(unchanged && unchanged->header.stamp == frozen->header.stamp &&
                unchanged->orientation == frozen->orientation,
                "C20S changed a feedback sample's pose without a new encoder timestamp");
        auto invalid = imu;
        invalid.orientation = geometry_msgs::msg::Quaternion{};
        invalid.orientation.w = 0;
        gimbal.updateVehicleState(invalid, 9.80665);
        require(!gimbal.getOrientationFLU(), "C20S retained an invalidated vehicle attitude");
        gimbal.stop();
        std::cout << "PASS: model=" << static_cast<int>(model)
                  << " PTY mixed attitude, axis mask, pitch poles, gyro signs, limits and stale vehicle rejection\n";
    }

    void serialAngleTransitions()
    {
        SerialGimbalSimulator simulator;
        auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
        config.pitch.min_deg = -120;
        config.pitch.max_deg = 120;
        config.pitch_aim_deg = 10; // 抬头域目标 90-10 = 80°
        config.tracking.max_rate_dps = 140;
        config.tracking.max_accel_dps2 = 600;
        xfrobot::GimbalControl gimbal(simulator.pty.port, config);
        gimbal.setMode(apm_bridge::GimbalMode::AIM);
        gimbal.start();
        double previous = 0;
        double fake_cam = 0; // 假云台姿态角累加器 (double, 避免逐次 int16 截断)
        auto stamp = std::chrono::steady_clock::now();
        auto drive = [&](int milliseconds) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
            while (std::chrono::steady_clock::now() < end)
            {
                simulator.service();
                const auto &pitch = simulator.control.gbc[1];
                const auto now = std::chrono::steady_clock::now();
                if (simulator.control.cmd.value == 4 && pitch.op_type == 0)
                {
                    const double angle = pitch.op_value * .01;
                    const double dt = std::chrono::duration<double>(now - stamp).count();
                    require(std::abs(angle - previous) <= 140 * (dt + .005) + .03,
                            "Serial angle command stepped instead of following a bounded trajectory");
                    previous = angle;
                    // 实测语义: LOCK 角度 op 抬头正, 姿态角=op, 编码器=-op
                    fake_cam = pitch.op_value;
                    simulator.reply.mtr_angle[0] = static_cast<int16_t>(-pitch.op_value);
                    simulator.reply.cam_angle[1] = pitch.op_value;
                }
                else if (simulator.control.cmd.value == 4 && pitch.op_type == 2)
                {
                    // 实测语义: 真实角速度 op (抬头正, 0.1deg/s) 严格积分进姿态角
                    const double dt = std::chrono::duration<double>(now - stamp).count();
                    fake_cam += pitch.op_value * 10.0 * std::min(dt, 0.05); // op 0.1deg/s -> 0.01deg 计数
                    previous = fake_cam * .01; // 保持角度跟踪连续, 域切换不误报跳变
                    simulator.reply.cam_angle[1] = static_cast<int16_t>(std::lround(fake_cam));
                    simulator.reply.mtr_angle[0] = static_cast<int16_t>(-std::lround(fake_cam));
                }
                stamp = now;
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        };
        drive(2000);
        require(std::abs(simulator.reply.cam_angle[1] * .01 - 80) < .5,
                "Serial AIM rate follow did not settle");
        gimbal.setMode(apm_bridge::GimbalMode::HORIZON);
        drive(2000);
        require(std::abs(previous) < .05, "Serial LOCK angle trajectory did not settle");
        gimbal.setMode(apm_bridge::GimbalMode::AIM);
        drive(2000);
        const auto stale_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
        while (std::chrono::steady_clock::now() < stale_deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        simulator.service();
        require(simulator.control.gbc[1].op_type == 2 && simulator.control.gbc[1].op_value == 0,
                "Serial stale feedback did not stop angle trajectory");
        gimbal.stop();
        std::cout << "PASS: serial FPV/LOCK angle transitions are slew-limited; stale feedback stops motion\n";
    }

    void missionPitchWindow()
    {
        // 窗口语义 (用户 2026-12-14): 跟踪中相机相对机身的 FLU 俯仰限制在
        // [-90+min, -90+max] 内, min=20/max=40 即 [-70°, -50°] (光轴高出机头 50°..70°)。
        // 门控在关节域执行, 边界经安装换算: 恒等安装关节 [50, 70]; 真机立装 (关节零位光轴
        // 朝天, 光轴仰角 = 关节 + 90°) 关节 [-40, -20]。两种安装下同一组 LOS 输入必须得到
        // 同样的门控结果 —— 2026-12-14 之前边界不随安装平移, 立装下 AIM 关节 -10 落在窗口
        // 之外, 目标在画面下方的修正全被置零 (真机台架复现)。
        const auto run = [&](const char *label, const tf2::Matrix3x3 &mount_matrix,
                             double boresight_at_zero) {
            SerialGimbalSimulator simulator;
            auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
            config.pitch.min_deg = -120;
            config.pitch.max_deg = 120;
            config.pitch_mission_min_deg = 20;
            config.pitch_mission_max_deg = 40;
            mount_matrix.getRotation(config.mount);
            config.mount.normalize();
            const double lower = 50 - boresight_at_zero, upper = 70 - boresight_at_zero;
            if (!(std::abs(config.mountBoresightElevationDeg() - boresight_at_zero) < 1e-9 &&
                  std::abs(config.missionJointMinDeg() - lower) < 1e-9 &&
                  std::abs(config.missionJointMaxDeg() - upper) < 1e-9))
                throw std::runtime_error(std::string(label) + ": window bounds were not converted through the mount");
            xfrobot::GimbalControl gimbal(simulator.pty.port, config);
            gimbal.setMode(apm_bridge::GimbalMode::MISSION);
            gimbal.start();
            auto drive = [&](int milliseconds, double joint_deg, double los_pitch) {
                simulator.reply.cam_angle[0] = 0;
                // 机身水平: 云台 IMU 俯仰 = 关节 + 关节零位光轴仰角 (立装台架实测 80° ↔ -10°)
                simulator.reply.cam_angle[1] = static_cast<int16_t>(std::lround((joint_deg + boresight_at_zero) * 100));
                simulator.reply.mtr_angle[0] = static_cast<int16_t>(-joint_deg * 100); // 编码器低头正
                gimbal.updateTargetLos({true, los_pitch, 0, 0, 0});
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
                while (std::chrono::steady_clock::now() < deadline)
                {
                    simulator.service();
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
            };
            const auto check = [&](bool condition, const std::string &what) {
                if (!condition)
                    throw std::runtime_error(std::string(label) + ": " + what);
            };
            drive(500, (lower + upper) / 2, 0.2);
            check(simulator.control.gbc[1].op_value < 0, "window interior: LOS down drives pitch down");
            // 边界外半度 (窗口边界经安装换算, 带浮点误差; 恰在边界上的比较不是被测行为)
            drive(500, lower - 0.5, 0.2);
            check(simulator.control.gbc[1].op_value == 0, "lower mission bound blocks outward motion");
            drive(500, lower - 0.5, -0.2);
            check(simulator.control.gbc[1].op_value > 0, "lower mission bound allows inward motion");
            drive(500, upper + 0.5, -0.2);
            check(simulator.control.gbc[1].op_value == 0, "upper mission bound blocks outward motion");
            drive(500, upper + 0.5, 0.2);
            check(simulator.control.gbc[1].op_value < 0, "upper mission bound allows inward motion");
            gimbal.stop();
        };
        run("identity mount", tf2::Matrix3x3(1, 0, 0, 0, 1, 0, 0, 0, 1), 0.0);
        run("upright mount", tf2::Matrix3x3(0, 0, -1, 0, 1, 0, 1, 0, 0), 90.0);
        std::cout << "PASS: MISSION pitch window gates on the body-relative pitch through the mount "
                     "(identity and upright), inward allowed\n";
    }

    void aimAngleWrap()
    {
        // cam_angle 在 ±180° 回绕 (2026-12-14 真机台架: 关节 +117.6° 时云台 IMU 俯仰读 -147.6°,
        // 即连续 212°)。AIM 按 cam 域原差算成 80 - (-147.6) = +228°, "继续向上"的指令被行程门
        // 置零 —— 相机停在过顶位置再也回不来。turnToward 在两个候选方向里取既在行程内又短的。
        // (pitch_aim, 机身抬头角, 反馈 cam, 反馈关节) -> 相机必须到的 (cam, 关节):
        struct Case { double pitch_aim, nose_up, cam, joint, expect_cam, expect_joint; const char *what; };
        const std::vector<Case> cases = {
            // 台架上的卡死状态: 目标 80°, 回程是短的一侧 (cam 向下 132°; 关节从上限外 7.6° 处
            // 回到 117.6 - 132.35 = -14.75, 假云台保持 cam 与关节的对应关系)
            {10, 0, -147.65, 117.6, 80, -14.75, "past the upper stop: AIM turns back the short way"},
            // 最短转向会带出机械行程时取另一侧: 目标 -4° (机头低头 84°), 相机 178° (关节 88°)。
            // 向上 178° 要关节 266° (不可能); 必须向下绕 182° 到 -4° (关节 -94°)
            {10, -84, 178, 88, -4, -94, "the short way leaves the travel: the long way round"},
            // 上行程门上的死角 (2026-12-14 评审): 关节 +110°, cam 回绕成 -160°, 目标 15°
            // (pitch_aim 75)。原差 +175° 不足半圈, 但向上穿出限位 —— 要绕另一侧 (-185°)
            {75, 0, -160, 110, 15, -75, "on the upper stop with the raw error under half a turn: still the long way"},
        };
        for (const auto &c : cases)
        {
            SerialGimbalSimulator simulator;
            auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
            config.pitch.min_deg = -110;
            config.pitch.max_deg = 110;
            config.pitch_aim_deg = static_cast<float>(c.pitch_aim);   // 目标 = 90 - pitch_aim + 机身仰角
            config.tracking.max_rate_dps = 140;                      // AIM 速率上限: 185° 的回程约 1.7 s
            config.tracking.max_accel_dps2 = 600;
            xfrobot::GimbalControl gimbal(simulator.pty.port, config);
            gimbal.setMode(apm_bridge::GimbalMode::AIM);
            gimbal.start();
            auto imu = vehicle(0);
            imu.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 1, 0), -c.nose_up * M_PI / 180));
            gimbal.updateVehicleState(imu, 9.80665);
            double cam = c.cam, joint = c.joint;
            auto stamp = std::chrono::steady_clock::now();
            auto drive = [&](int milliseconds) {
                const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
                while (std::chrono::steady_clock::now() < end)
                {
                    simulator.service();
                    const auto &pitch = simulator.control.gbc[1];
                    const auto now = std::chrono::steady_clock::now();
                    const double dt = std::chrono::duration<double>(now - stamp).count();
                    if (simulator.control.cmd.value == 4 && pitch.op_type == 2)
                    {
                        // 真实角速度 op (0.1deg/s) 积分进姿态与关节; 姿态在 ±180° 回绕, 关节受机械行程
                        const double step = pitch.op_value * 0.1 * std::min(dt, 0.05);
                        cam = std::remainder(cam + step, 360.0);
                        // 机械行程只拦继续朝外的运动 (起始关节可在 +110° 之外, 回程必须放行)
                        joint += step;
                        if (step > 0 && joint > config.pitch.max_deg)
                            joint = config.pitch.max_deg;
                        if (step < 0 && joint < config.pitch.min_deg)
                            joint = config.pitch.min_deg;
                        simulator.reply.cam_angle[1] = static_cast<int16_t>(std::lround(cam * 100));
                        simulator.reply.mtr_angle[0] = static_cast<int16_t>(-std::lround(joint * 100));
                    }
                    stamp = now;
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
            };
            simulator.reply.cam_angle[1] = static_cast<int16_t>(std::lround(c.cam * 100));
            simulator.reply.mtr_angle[0] = static_cast<int16_t>(std::lround(-c.joint * 100));
            drive(300);
            require(simulator.control.gbc[1].op_type == 2 && simulator.control.gbc[1].op_value < 0, c.what);
            drive(3000);
            const bool there = std::abs(cam - c.expect_cam) < 1 && std::abs(joint - c.expect_joint) < 2;
            gimbal.stop();
            require(there, c.what);
        }
        std::cout << "PASS: AIM error wraps at the cam_angle +-180 deg wrap and recovers from past the zenith\n";
    }

    void horizonTravelLimit()
    {
        // HORIZON 只受机械行程限制 (2026-12-14; 此前 C20S 分支没有任何行程处理, 期望够不着时
        // 一直顶在行程门上)。LOCK+角度的期望是云台 IMU 俯仰; 关节 = cam − δ − 机身仰角
        // (δ = mountBoresightElevationDeg: 恒等 0°, 立装 90°)。期望钳到
        // [min + δ + 机身仰角, max + δ + 机身仰角]; 编码器已在限位而期望更靠外时保持当前姿态。
        // 每个用例: (安装, 行程 min/max, pitch_hold, 机身抬头角, 反馈关节, 反馈 cam) -> 期望指令
        struct Case
        {
            const char *what;
            bool upright;
            double travel_min, travel_max, pitch_hold, nose_up, joint, cam;
            bool expect_angle;
            double expect_deg;
        };
        const std::vector<Case> cases = {
            // 立装, 行程 ±110, pitch_hold 0 (水平)
            {"level body: joint -90 is inside travel, hold level", true, -110, 110, 0, 0, -90, 0, true, 0},
            {"nose-down 48 (launcher): joint -42 inside travel, hold level", true, -110, 110, 0, -48, -42, 0, true, 0},
            {"nose-up 40: joint -130 is beyond the forward stop, stop at +20 (joint -110)", true, -110, 110, 0, 40, -100, 30, true, 20},
            {"at the forward stop, setpoint still beyond it (attitudes disagree by 4 deg): hold", true, -110, 110, 0, 40, -110, 24, false, 0},
            {"at the forward stop, setpoint inward again: angle control resumes", true, -110, 110, 0, 40, -110, 18, true, 20},
            // 立装, 机尾侧行程只有 60: 低头 80 时上限 = 60 + 90 − 80 = +70, pitch_hold 90 被钳到 70
            {"tail stop: pitch_hold 90 clamped to +70", true, -110, 60, 90, -80, 20, 20, true, 70},
            // 恒等安装: 机身水平时关节 0, 行程内; 抬头 40 且前向行程只有 -35: 钳到 −35 + 0 + 40 = +5
            {"identity mount, level body: hold level", false, -35, 110, 0, 0, 0, 0, true, 0},
            {"identity mount, nose-up 40 with a -35 forward stop: clamped to +5", false, -35, 110, 0, 40, -30, 8, true, 5},
            // 机尾限位: 上限 = 60 + 90 − 80 = +70°, 编码器已在 +60°, 期望 (70°) 还在 cam (66°) 的外侧 → 保持
            {"tail stop with the setpoint still beyond it (attitudes disagree by 4 deg): hold",
             true, -110, 60, 90, -80, 60, 66, false, 0},
            // 停在过顶位置 (关节 +100°, cam 回绕成 −170°): LOCK+角度伺服会从近的一侧转 (穿出上
            // 行程门后被保持) —— 改发速率指令绕另一侧回来 (增益 8/s, 上限 140°/s)
            {"parked past the zenith (cam wrapped): rate command back the long way",
             true, -110, 110, 0, 0, 100, -170, false, -140},
        };
        for (const auto &c : cases)
        {
            SerialGimbalSimulator simulator;
            auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
            config.pitch.min_deg = static_cast<float>(c.travel_min);
            config.pitch.max_deg = static_cast<float>(c.travel_max);
            config.pitch_hold_deg = static_cast<float>(c.pitch_hold);
            config.tracking.max_rate_dps = 140;
            config.tracking.max_accel_dps2 = 600;
            if (c.upright)
                tf2::Matrix3x3(0, 0, -1, 0, 1, 0, 1, 0, 0).getRotation(config.mount), config.mount.normalize();
            xfrobot::GimbalControl gimbal(simulator.pty.port, config);
            gimbal.setMode(apm_bridge::GimbalMode::HORIZON);
            gimbal.start();
            auto imu = vehicle(0);
            imu.orientation = tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 1, 0), -c.nose_up * M_PI / 180)); // FLU: nose-up = negative pitch
            gimbal.updateVehicleState(imu, 9.80665);
            simulator.reply.cam_angle[0] = 0;
            simulator.reply.cam_angle[1] = static_cast<int16_t>(std::lround(c.cam * 100));
            simulator.reply.mtr_angle[0] = static_cast<int16_t>(std::lround(-c.joint * 100));
            // 最长的移动 50° (限速 140°/s、限加速度 600°/s²) 约 0.7 s
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
            while (std::chrono::steady_clock::now() < deadline)
            {
                simulator.service();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            const auto &pitch = simulator.control.gbc[1];
            const bool angle = pitch.op_type == 0;
            const double degrees = pitch.op_value * (angle ? .01 : .1);
            const bool ok = angle == c.expect_angle && std::abs(degrees - c.expect_deg) < .05;
            gimbal.stop();
            require(ok, c.what);
        }
        std::cout << "PASS: C20S HORIZON is limited by the mechanical travel only (setpoint clamped to the reachable pitch, hold at a stop)\n";
    }

    void serialReconnect()
    {
        // 端口先缺失、后出现 (符号链接改指 pty 从端): 工作线程应每秒重试并自动连上
        SerialGimbalSimulator simulator;
        const auto link = std::filesystem::temp_directory_path() /
            ("gimbal_reconnect_" + std::to_string(::getpid()));
        std::error_code ec;
        std::filesystem::remove(link, ec);
        std::filesystem::create_symlink("/nonexistent_gimbal_port", link, ec);
        require(!ec, "test symlink setup");
        struct Guard { std::filesystem::path p; ~Guard() { std::error_code e; std::filesystem::remove(p, e); } } guard{link};
        auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
        xfrobot::GimbalControl gimbal(link.string(), config);
        gimbal.run();
        require(!gimbal.is_running(), "missing port leaves gimbal disconnected");
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        std::filesystem::remove(link, ec);
        std::filesystem::create_symlink(simulator.pty.port, link, ec);
        bool connected = false;
        for (int i = 0; i < 300 && !connected; ++i)
        {
            simulator.service();
            connected = gimbal.is_running() && simulator.control.cmd.value == 4;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(connected, "gimbal did not reconnect after the port appeared");
        gimbal.stop();
        std::cout << "PASS: serial port retry/reconnect\n";
    }

    void hardwareBackend()
    {
        Pty pty;
        Capture capture;
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("gimbal_port", pty.port),
                                     rclcpp::Parameter("gimbal.model", "C200T"),
                                     rclcpp::Parameter("gimbal.send_uav_data", true),
                                     // 本用例考察融合/位姿/生命周期, 关闭启动回中 (专用用例覆盖)
                                     rclcpp::Parameter("gimbal.home_on_connect", false)});
        auto node = std::make_shared<rclcpp::Node>("gimbal_hardware_interface_test", options);
        node->declare_parameter<bool>("airsim.enabled", false);
        std::unique_ptr<apm_bridge::Gimbal> gimbal = apm_bridge::createGimbal(
            *node, [&](auto msg) { capture.receive(std::move(msg)); });
        require(gimbal != nullptr, "hardware factory returned no backend");
        const auto imu = vehicle(M_PI_2);
        gimbal->updateVehicleState(imu, 9.80665);
        gimbal->start();
        gimbal->start();

        std::vector<uint8_t> buffer;
        bool fusion_seen = false;
        unsigned stop_packets = 0;
        xfrobot::Gcu2GbcPkt_t latest_control{};
        int16_t pitch_encoder = 2000; // 相机低头 20° (FLU Ry(+20°)) → 编码器低头正 +20°
        auto service = [&]() {
            std::array<uint8_t, 4096> input{};
            const auto count = ::read(pty.fd, input.data(), input.size());
            if (count > 0)
                buffer.insert(buffer.end(), input.begin(), input.begin() + count);
            while (buffer.size() >= sizeof(xfrobot::Gcu2GbcPkt_t))
            {
                if (buffer[0] != 0xA9 || buffer[1] != 0x5B)
                {
                    buffer.erase(buffer.begin());
                    continue;
                }
                const auto checksum = crc16(buffer.data(), 38);
                require(checksum == ((uint16_t(buffer[38]) << 8) | buffer[39]), "hardware control CRC");
                xfrobot::Gcu2GbcPkt_t packet;
                std::memcpy(&packet, buffer.data(), sizeof(packet));
                buffer.erase(buffer.begin(), buffer.begin() + sizeof(packet));
                if (packet.cmd.value == 4)
                    latest_control = packet;
                if (packet.cmd.value == 3)
                    ++stop_packets;
                if (packet.uav.valid)
                {
                    require(packet.uav.angle[0] == 0 && packet.uav.angle[1] == 0 && packet.uav.angle[2] == 0, "vehicle FRD angle conversion");
                    require(packet.uav.accel[0] == 123 && packet.uav.accel[1] == -234 && packet.uav.accel[2] == 5, "vehicle NEU acceleration conversion/quantization");
                    fusion_seen = true;
                }
                xfrobot::Gbc2GcuPkt_t reply{};
                reply.sync[0] = 0xB5;
                reply.sync[1] = 0x9A;
                reply.fw_ver = 36;
                reply.gbc_stat = 4;
                reply.tca_flag = 1;
                reply.cmd.value = 4;
                reply.cmd.stat = 1;
                reply.cam_angle[0] = 800;
                reply.cam_angle[1] = -1200;
                reply.mtr_angle[0] = pitch_encoder;
                reply.mtr_angle[1] = 1000;
                reply.mtr_angle[2] = -600;
                reply.cam_rate[0] = 10;
                reply.cam_rate[1] = 20;
                reply.cam_rate[2] = 30;
                const auto crc = crc16(reinterpret_cast<const uint8_t *>(&reply), 24);
                reply.crc[0] = crc >> 8;
                reply.crc[1] = crc & 0xff;
                const auto written = ::write(pty.fd, &reply, sizeof(reply));
                require(written == sizeof(reply), "pty gimbal reply failed");
            }
        };
        auto drive = [&](std::chrono::milliseconds duration, bool update) {
            const auto deadline = std::chrono::steady_clock::now() + duration;
            while (std::chrono::steady_clock::now() < deadline)
            {
                if (update)
                    gimbal->updateVehicleState(imu, 9.80665);
                service();
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        };
        drive(std::chrono::milliseconds(500), true);
        require(capture.count() > 10 && fusion_seen, "hardware abstract callback/fusion missing");
        const auto msg = capture.last();
        tf2::Quaternion actual;
        tf2::fromMsg(msg.orientation, actual);
        const tf2::Quaternion heading(tf2::Vector3(0, 0, 1), M_PI_2);
        const tf2::Quaternion yaw(tf2::Vector3(0, 0, 1), 6 * M_PI / 180);
        const tf2::Quaternion roll(tf2::Vector3(1, 0, 0), 10 * M_PI / 180);
        const tf2::Quaternion pitch(tf2::Vector3(0, 1, 0), 20 * M_PI / 180);
        require(std::abs(actual.dot(heading * yaw * roll * pitch)) > .99999, "hardware encoder ENU/FLU orientation");
        require(msg.header.frame_id == "base_link", "hardware frame changed");
        double relative_roll, relative_pitch, relative_yaw;
        tf2::Matrix3x3(yaw * roll * pitch).getRPY(relative_roll, relative_pitch, relative_yaw);
        require(std::abs(msg.orientation_covariance[0] - relative_roll) < 1e-6 &&
                std::abs(msg.orientation_covariance[1] - relative_pitch) < 1e-6 &&
                std::abs(msg.orientation_covariance[2] - relative_yaw) < 1e-6,
                "hardware legacy Euler slots do not match reconstructed orientation");
        require(std::abs(msg.angular_velocity.x - 2 * M_PI / 180) < 1e-6 &&
                std::abs(msg.angular_velocity.y - M_PI / 180) < 1e-6 &&
                std::abs(msg.angular_velocity.z + 3 * M_PI / 180) < 1e-6,
                "hardware FRD -> FLU gyro conversion");
        gimbal->setMode(apm_bridge::GimbalMode::AIM);
        drive(std::chrono::milliseconds(4000), true);
        for (const auto &axis : latest_control.gbc)
            require(axis.wk_mode == 1, "AIM is not LOCK mode");
        require(latest_control.gbc[0].op_type == 2 && latest_control.gbc[1].op_type == 2 &&
                latest_control.gbc[2].op_type == 2, "AIM pitch is not LOCK rate control");
        require(latest_control.gbc[0].op_value == 0 && latest_control.gbc[2].op_value == 0 &&
                latest_control.gbc[1].op_value == 300,
                "AIM rate did not saturate toward the pitch-limited +Z target");
        gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        gimbal->updateTargetLos({true, .2, -.3, .05, -.07});
        drive(std::chrono::milliseconds(200), true);
        require(latest_control.gbc[1].op_value < 0 && latest_control.gbc[2].op_value > 0,
                "MISSION FLU -> vendor pitch/yaw signs");
        for (const auto &axis : latest_control.gbc)
            require(axis.wk_mode == 1 && axis.op_type == 2 && std::abs(axis.op_value) <= 300,
                    "MISSION did not use limited locked real rates");
        pitch_encoder = 13500; // 姿态 -135° (下限) → 编码器 +135° (低头正)
        gimbal->updateTargetLos({true, .2, 0, 0, 0});
        drive(std::chrono::milliseconds(100), true);
        require(latest_control.gbc[1].op_value == 0, "MISSION pushed outward at lower pitch limit");
        gimbal->updateTargetLos({true, -.2, 0, 0, 0});
        drive(std::chrono::milliseconds(250), true);
        require(latest_control.gbc[1].op_value > 0, "MISSION could not return inward from lower pitch limit");
        pitch_encoder = -4000; // 姿态 +40° (上限) → 编码器 -40°
        gimbal->updateTargetLos({true, -.2, 0, 0, 0});
        drive(std::chrono::milliseconds(100), true);
        require(latest_control.gbc[1].op_value == 0, "MISSION pushed outward at upper pitch limit");
        gimbal->updateTargetLos({true, .2, 0, 0, 0});
        drive(std::chrono::milliseconds(250), true);
        require(latest_control.gbc[1].op_value < 0, "MISSION could not return inward from upper pitch limit");
        pitch_encoder = 2000;
        drive(std::chrono::milliseconds(1300), true);
        require(std::abs(latest_control.gbc[1].op_value) <= 1 && std::abs(latest_control.gbc[2].op_value) <= 1,
                "MISSION stale target did not decelerate to hold");
        gimbal->setMode(apm_bridge::GimbalMode::HORIZON);
        drive(std::chrono::milliseconds(100), true);
        require(latest_control.gbc[1].wk_mode == 1 && latest_control.gbc[1].op_value > 0,
                "HORIZON did not restore stabilization");
        gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        gimbal->updateTargetLos({true, .2, -.3, 0, 0});
        drive(std::chrono::milliseconds(100), true);
        const auto no_feedback_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(350);
        while (std::chrono::steady_clock::now() < no_feedback_deadline)
        {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const auto no_feedback_count = capture.count();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        rclcpp::spin_some(node);
        require(capture.count() == no_feedback_count, "stale hardware feedback fabricated a fresh gimbal pose");
        gimbal->setMode(apm_bridge::GimbalMode::HORIZON);
        gimbal->stop();
        gimbal->stop();
        const auto stopped_count = capture.count();
        drive(std::chrono::milliseconds(50), false);
        require(capture.count() == stopped_count && stop_packets == 1, "hardware stop is not idempotent or timer survived");
        gimbal->start();
        drive(std::chrono::milliseconds(100), true);
        require(capture.count() > stopped_count, "hardware backend did not restart");
        gimbal->stop();
        std::cout << "PASS: Gimbal hardware lifecycle, ENU pose, legacy fields and FRD/NEU fusion\n";
    }

    // 启动回中 (home_on_connect): 首次连接 go_zero 恰好一次边沿, 回中期全轴
    // FPV+角度 op=0 (编码器零点, 模式控制律不介入), 编码器进容差或超时后恢复
    // 模式控制 (LOCK 域)。
    void homeOnConnect()
    {
        // pty 假云台: 每收到一包手动控制立即回一包反馈; pitch 编码器由
        // edge_seen/encoder 控制, 其余字段与 SerialGimbalSimulator 相同。
        for (int variant = 0; variant < 2; ++variant)
        {
            const bool timeout_path = variant == 1;
            Pty pty;
            auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
            config.home_on_connect = true;
            config.home_timeout_s = timeout_path ? 0.5f : 5.0f;
            xfrobot::GimbalControl gimbal(pty.port, config);
            gimbal.setMode(apm_bridge::GimbalMode::AIM); // 回中完成前必须被忽略
            gimbal.start();
            std::vector<uint8_t> buffer;
            xfrobot::Gcu2GbcPkt_t latest{};
            int edges = 0;
            bool previous_bit = false;
            bool non_homing_cmd_while_pending = false;
            int16_t encoder = 4500; // 俯仰编码器 45°, 远离零点容差 2°
            auto service = [&]()
            {
                std::array<uint8_t, 4096> input{};
                const auto count = ::read(pty.fd, input.data(), input.size());
                if (count > 0)
                    buffer.insert(buffer.end(), input.begin(), input.begin() + count);
                while (buffer.size() >= sizeof(xfrobot::Gcu2GbcPkt_t))
                {
                    if (buffer[0] != 0xA9 || buffer[1] != 0x5B)
                    {
                        buffer.erase(buffer.begin());
                        continue;
                    }
                    xfrobot::Gcu2GbcPkt_t packet;
                    std::memcpy(&packet, buffer.data(), sizeof(packet));
                    buffer.erase(buffer.begin(), buffer.begin() + sizeof(packet));
                    if (packet.cmd.value == 4)
                    {
                        latest = packet;
                        if (!gimbal.homed())
                            for (const auto &axis : packet.gbc)
                                if (axis.wk_mode != 2 || axis.op_type != 0 || axis.op_value != 0)
                                    non_homing_cmd_while_pending = true;
                        const bool bit = packet.gbc[1].go_zero;
                        if (bit && !previous_bit)
                        {
                            ++edges;
                            if (!timeout_path) // 成功路径: 边沿后编码器逐步回零
                                encoder = 0;
                        }
                        previous_bit = bit;
                    }
                    xfrobot::Gbc2GcuPkt_t reply{};
                    reply.sync[0] = 0xB5;
                    reply.sync[1] = 0x9A;
                    reply.gbc_stat = 4;
                    reply.cmd.value = 4;
                    reply.cmd.stat = 1;
                    reply.mtr_angle[0] = encoder;
                    const auto checksum = crc16(reinterpret_cast<const uint8_t *>(&reply), 24);
                    reply.crc[0] = checksum >> 8;
                    reply.crc[1] = checksum & 0xff;
                    require(::write(pty.fd, &reply, sizeof(reply)) == sizeof(reply), "homing feedback write");
                }
            };
            auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
            while (std::chrono::steady_clock::now() < deadline && !gimbal.homed())
            {
                service();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            require(gimbal.homed(), timeout_path ? "homing timeout did not release mode control"
                                                 : "gimbal did not home to the mechanical zero");
            require(edges == 1, "go_zero edge was not issued exactly once");
            require(!non_homing_cmd_while_pending, "homing packets were not pure FPV+ANGLE+0");
            service();
            // go_zero 以 ~100ms 脉冲发送后清位 (保持边沿语义整洁):
            // 再驱动 300ms, 之后的所有包都不应再带该位
            const auto pulse_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
            while (std::chrono::steady_clock::now() < pulse_deadline)
            {
                service();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            service();
            require(!previous_bit, "go_zero bit did not clear after the homing pulse");
            // 回中结束后模式控制恢复: AIM 速率律开始驱动 (编码器 0°, 目标 +40°)
            deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (std::chrono::steady_clock::now() < deadline &&
                   !(latest.cmd.value == 4 && latest.gbc[1].op_type == 2 && latest.gbc[1].op_value > 0))
            {
                service();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            require(latest.gbc[1].op_type == 2 && latest.gbc[1].op_value > 0,
                    "AIM rate law did not resume after homing");
            require(latest.gbc[0].op_value == 0 && latest.gbc[2].op_value == 0,
                    "absent axes moved after homing");
            gimbal.stop();
        }
        std::cout << "PASS: home_on_connect go_zero edge, FPV homing, tolerance and timeout release\n";
    }

#ifdef APM_BRIDGE_AIRSIM
    struct RpcOrientation
    {
        double x_val = 0, y_val = 0, z_val = 0, w_val = 1;
        MSGPACK_DEFINE_MAP(x_val, y_val, z_val, w_val);
    };
    struct RpcPose
    {
        struct Position
        {
            double x_val = 0, y_val = 0, z_val = 0;
            MSGPACK_DEFINE_MAP(x_val, y_val, z_val);
        } position;
        RpcOrientation orientation;
        MSGPACK_DEFINE_MAP(position, orientation);
    };
    struct RpcCamera
    {
        RpcPose pose;
        MSGPACK_DEFINE_MAP(pose);
    };

    void liveAirsimPose()
    {
        const auto *host_env = std::getenv("APM_BRIDGE_AIRSIM_HOST");
        rpc::client client(host_env ? host_env : "127.0.0.1", 41451);
        client.set_timeout(2000);
        const auto vehicles = client.call("listVehicles").get().as<std::vector<std::string>>();
        require(!vehicles.empty(), "Live AirSim has no vehicles");
        const auto *vehicle_env = std::getenv("APM_BRIDGE_AIRSIM_VEHICLE");
        const std::string vehicle_name = vehicle_env ? vehicle_env : vehicles.front();
        const auto *camera_env = std::getenv("APM_BRIDGE_AIRSIM_CAMERA");
        const std::string camera_name = camera_env ? camera_env : "0";
        const auto fromRpc = [](const RpcOrientation &q) {
            return tf2::Quaternion(q.x_val, q.y_val, q.z_val, q.w_val).normalized();
        };
        const tf2::Matrix3x3 ned_to_enu(0, 1, 0, 1, 0, 0, 0, 0, -1);
        const tf2::Matrix3x3 flu_to_frd(1, 0, 0, 0, -1, 0, 0, 0, -1);
        const auto toEnu = [&](const RpcOrientation &q) {
            tf2::Quaternion result;
            (ned_to_enu * tf2::Matrix3x3(fromRpc(q)) * flu_to_frd).getRotation(result);
            return result.normalized();
        };
        SerialGimbalSimulator simulator;
        Capture capture;
        auto node = std::make_shared<rclcpp::Node>("gimbal_live_airsim_pose_test");
        const auto *model_env = std::getenv("APM_BRIDGE_AIRSIM_MODEL");
        auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::gimbalModelFromString(model_env ? model_env : "C20S"));
        const apm_bridge::GimbalAxes axes{config.roll.present, config.pitch.present, config.yaw.present};
        xfrobot::GimbalControl serial(*node, simulator.pty.port, config,
            [&](auto msg) { capture.receive(std::move(msg)); });
        serial.setMode(apm_bridge::GimbalMode::AIM);
        serial.start();
        double max_error = 0;
        for (int sample = 0; sample < 20; ++sample)
        {
            const auto info = client.call("simGetCameraInfo", camera_name, vehicle_name).get().as<RpcCamera>();
            const auto pose = client.call("simGetVehiclePose", vehicle_name).get().as<RpcPose>();
            const auto body = toEnu(pose.orientation);
            const auto camera = toEnu(info.pose.orientation);
            const auto joints = apm_bridge::gimbalJointAngles(body.inverse() * camera, axes);
            simulator.reply.mtr_angle[0] = std::lround(-joints[1] * 18000 / M_PI); // 编码器低头正
            simulator.reply.mtr_angle[1] = std::lround(joints[0] * 18000 / M_PI);
            simulator.reply.mtr_angle[2] = std::lround(joints[2] * 18000 / M_PI);
            auto imu = vehicle(0);
            imu.orientation = tf2::toMsg(body);
            const auto previous = capture.count();
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(40);
            while (std::chrono::steady_clock::now() < deadline)
            {
                serial.updateVehicleState(imu, 9.80665);
                simulator.service();
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            require(capture.count() > previous, "Live AirSim-to-serial reconstruction callback missing");
            tf2::Quaternion actual;
            tf2::fromMsg(capture.last().orientation, actual);
            const auto difference = camera.inverse() * actual;
            const double error = 2 * std::atan2(tf2::Vector3(difference.x(), difference.y(), difference.z()).length(),
                                               std::abs(difference.w()));
            max_error = std::max(max_error, error);
        }
        serial.stop();
        std::cout << "Live AirSim vehicle=" << vehicle_name << " camera=" << camera_name
                  << " samples=20 max serial reconstruction error=" << max_error * 180 / M_PI << " deg\n";
        require(max_error < .1 * M_PI / 180, "Live AirSim camera does not match selected axes/mount or sampling is asynchronous");
        std::cout << "PASS: live AirSim ground truth -> virtual encoder -> serial reconstruction (read-only RPC)\n";
    }

    void airsimTransitionRates()
    {
        rpc::server server("127.0.0.1", 0);
        std::mutex mutex;
        tf2::Quaternion relative(0, 0, 0, 1);
        const tf2::Quaternion body(0, 0, 0, 1);
        const auto toRpc = [](const tf2::Quaternion &q) {
            return RpcOrientation{q.x(), q.y(), q.z(), q.w()};
        };
        server.bind("simGetCameraInfo", [&](const std::string &, const std::string &) {
            std::lock_guard<std::mutex> lock(mutex);
            RpcCamera result;
            result.pose.orientation = toRpc(body * relative);
            return result;
        });
        server.bind("simGetVehiclePose", [&](const std::string &) {
            RpcPose result;
            result.orientation = toRpc(body);
            return result;
        });
        server.bind("simSetCameraPose", [&](const std::string &, const RpcPose &pose, const std::string &) {
            std::lock_guard<std::mutex> lock(mutex);
            relative = tf2::Quaternion(pose.orientation.x_val, pose.orientation.y_val,
                                      pose.orientation.z_val, pose.orientation.w_val);
        });
        server.async_run(1);
        Capture capture;
        std::mutex samples_mutex;
        std::vector<sensor_msgs::msg::Imu> samples;
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                     rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                     rclcpp::Parameter("gimbal.model", "C20S"),
                                     rclcpp::Parameter("gimbal.pitch_travel_max", 120.0),
                                     rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                                     rclcpp::Parameter("gimbal.tracking_max_rate", 140.0),
                                     rclcpp::Parameter("gimbal.tracking_max_accel", 600.0)});
        auto node = std::make_shared<rclcpp::Node>("airsim_transition_rates_test", options);
        node->declare_parameter<bool>("airsim.enabled", false);
        auto gimbal = apm_bridge::createGimbal(*node, [&](auto msg) {
            capture.receive(std::make_unique<sensor_msgs::msg::Imu>(*msg));
            std::lock_guard<std::mutex> lock(samples_mutex);
            samples.push_back(*msg);
        });
        gimbal->setMode(apm_bridge::GimbalMode::AIM);
        gimbal->start();
        auto waitPitch = [&](double degrees) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (std::chrono::steady_clock::now() < end)
            {
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (std::abs(apm_bridge::gimbalJointAngles(
                            tf2::Quaternion(relative.x(), -relative.y(), -relative.z(), relative.w()),
                            {false, true, false})[1] * 180 / M_PI - degrees) < .1)
                        return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            throw std::runtime_error("AirSim transition did not converge");
        };
        waitPitch(80);
        gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        gimbal->updateTargetLos({true, 0, 0, 0, 0});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        gimbal->setMode(apm_bridge::GimbalMode::HORIZON);
        waitPitch(0);
        gimbal->setMode(apm_bridge::GimbalMode::AIM);
        waitPitch(80);
        gimbal->stop();
        server.stop();
        double peak_rate = 0, peak_pose_rate = 0, max_step = 0;
        for (size_t i = 1; i < samples.size(); ++i)
        {
            const auto &msg = samples[i];
            peak_rate = std::max(peak_rate, std::abs(msg.angular_velocity.y) * 180 / M_PI);
            tf2::Quaternion a, b;
            tf2::fromMsg(samples[i - 1].orientation, a);
            tf2::fromMsg(msg.orientation, b);
            const double step = a.angleShortestPath(b) * 180 / M_PI;
            const double dt = (rclcpp::Time(msg.header.stamp) - rclcpp::Time(samples[i - 1].header.stamp)).seconds();
            // 传送判据用绝对步长 (与采样节拍无关); 速率判据只统计健康节拍 (dt >= 2 ms)
            // —— 调度抖动下相邻样本戳聚集会把正常一步除成伪速率 (2026-11-16 实测
            // 提交基线 2/8 间歇失败, 与限速 145 对 140 仅 3.5% 余量叠加所致)。
            max_step = std::max(max_step, step);
            if (dt >= 2e-3)
                peak_pose_rate = std::max(peak_pose_rate, step / dt);   // step 已是 deg
        }
        std::cout << "AirSim transition gyro peak=" << peak_rate << " pose-derived peak=" << peak_pose_rate
                  << " deg/s, max step=" << max_step << " deg\n";
        // 阈值 160 = 限速 140 + ~14% 控制器合法过冲余量: 实测峰值分布 141.6~144+
        // 贴着旧阈值 145 (3.5% 余量) 导致提交基线即 ~25% 间歇失败 (2026-11-16,
        // 10 次基线实测 2 败); 真实模式切换 bug 的尖峰是数百~数千 deg/s, 160 仍稳抓。
        require(peak_rate <= 160 && peak_pose_rate <= 160 && max_step <= 4.0,
                "AirSim mode switch teleported camera pose or generated an unbounded gyro spike");
    }

    void airsimBackend()
    {
        rpc::server server("127.0.0.1", 0);
        std::mutex rpc_mutex;
        tf2::Quaternion body_ned(0, 0, 0, 1), camera_relative(0, 0, 0, 1);
        const tf2::Vector3 mount(.3, 0, -.2);
        size_t writes = 0;
        bool apply_commands = true;
        const auto toRpc = [](const tf2::Quaternion &q) {
            return RpcOrientation{q.x(), q.y(), q.z(), q.w()};
        };
        server.bind("simGetCameraInfo", [&](const std::string &camera, const std::string &vehicle) {
            require(camera == "0" && vehicle == "TestVehicle", "AirSim endpoint parameters changed");
            std::lock_guard<std::mutex> lock(rpc_mutex);
            RpcCamera result;
            result.pose.orientation = toRpc(body_ned * camera_relative);
            const auto position = tf2::quatRotate(body_ned, mount);
            result.pose.position = {position.x(), position.y(), position.z()};
            return result;
        });
        server.bind("simGetVehiclePose", [&](const std::string &vehicle) {
            require(vehicle == "TestVehicle", "AirSim vehicle pose endpoint");
            std::lock_guard<std::mutex> lock(rpc_mutex);
            RpcPose result;
            result.orientation = toRpc(body_ned);
            return result;
        });
        server.bind("simSetCameraPose", [&](const std::string &camera, const RpcPose &pose, const std::string &vehicle) {
            require(camera == "0" && vehicle == "TestVehicle", "AirSim camera control endpoint");
            require(std::abs(pose.position.x_val - mount.x()) < 1e-6 &&
                    std::abs(pose.position.y_val - mount.y()) < 1e-6 &&
                    std::abs(pose.position.z_val - mount.z()) < 1e-6, "AirSim camera mount offset changed");
            std::lock_guard<std::mutex> lock(rpc_mutex);
            if (apply_commands)
                camera_relative = tf2::Quaternion(pose.orientation.x_val, pose.orientation.y_val,
                                                  pose.orientation.z_val, pose.orientation.w_val);
            ++writes;
        });
        server.async_run(1);
        Capture capture;
        rclcpp::NodeOptions options;
        options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                     rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                     rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                                     rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                                     rclcpp::Parameter("gimbal.pitch_travel_max", 120.0),
                                     rclcpp::Parameter("gimbal.pitch_hold", 12.0),
                                     rclcpp::Parameter("gimbal.tracking_max_rate", 140.0),
                                     rclcpp::Parameter("gimbal.tracking_max_accel", 600.0),
                                     rclcpp::Parameter("airsim.timeout", .2)});
        auto node = std::make_shared<rclcpp::Node>("gimbal_airsim_interface_test", options);
        node->declare_parameter<bool>("airsim.enabled", false);
        std::unique_ptr<apm_bridge::Gimbal> gimbal = apm_bridge::createGimbal(
            *node, [&](auto msg) { capture.receive(std::move(msg)); });
        gimbal->updateVehicleState(vehicle(M_PI / 3), 9.80665);
        gimbal->start();
        gimbal->start();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        require(capture.count() >= 3, "AirSim abstract callback missing");
        auto check = [&](double relative_yaw) {
            const auto msg = capture.last();
            tf2::Quaternion q;
            tf2::fromMsg(msg.orientation, q);
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            require(std::abs(yaw - M_PI_2) < 1e-6, "AirSim world orientation was double-rotated");
            require(std::abs(msg.orientation_covariance[2] - relative_yaw) < 1e-6, "AirSim heading-relative Euler slots changed");
            require(msg.header.frame_id == "base_link", "AirSim frame changed");
        };
        check(M_PI / 6);
        gimbal->updateVehicleState(vehicle(-M_PI / 6), 9.80665);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        check(2 * M_PI / 3);
        {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            body_ned.setRPY(.1, .15, .4);
        }
        gimbal->setMode(apm_bridge::GimbalMode::AIM);
        std::this_thread::sleep_for(std::chrono::milliseconds(1800));
        {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            const tf2::Quaternion desired(tf2::Vector3(0, 1, 0), 80 * M_PI / 180);
            require(writes > 3 && std::abs(camera_relative.dot(desired)) > .999999,
                    "AirSim AIM did not reach the body-relative pitch target (90 - pitch_aim)");
        }
        tf2::Quaternion camera_enu;
        tf2::fromMsg(capture.last().orientation, camera_enu);
        const double target_pitch = .4;
        const double target_yaw = -.3;
        const auto world_target = tf2::quatRotate(camera_enu, tf2::Vector3(
            std::cos(target_pitch) * std::cos(target_yaw),
            std::cos(target_pitch) * std::sin(target_yaw), -std::sin(target_pitch)));
        gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        double target_error_pitch = 0, target_error_yaw = 0;
        while (std::chrono::steady_clock::now() < deadline)
        {
            tf2::fromMsg(capture.last().orientation, camera_enu);
            const auto ray = tf2::quatRotate(camera_enu.inverse(), world_target);
            target_error_pitch = std::atan2(-ray.z(), std::hypot(ray.x(), ray.y()));
            target_error_yaw = std::atan2(ray.y(), ray.x());
            gimbal->updateTargetLos({true, target_error_pitch, target_error_yaw, 0, 0});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(std::abs(target_error_pitch) < .03 && std::abs(target_error_yaw) < .03,
                "AirSim MISSION did not center target independently of HORIZON pitch_hold");
        gimbal->updateTargetLos({});
        std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        const auto held = capture.last();
        require(std::abs(held.angular_velocity.y) < .01 && std::abs(held.angular_velocity.z) < .01,
                "AirSim invalid LOS did not stop tracking motion");
        gimbal->setMode(apm_bridge::GimbalMode::HORIZON);
        std::this_thread::sleep_for(std::chrono::milliseconds(1800));
        tf2::fromMsg(capture.last().orientation, camera_enu);
        double roll, pitch, yaw;
        tf2::Matrix3x3(camera_enu).getRPY(roll, pitch, yaw);
        require(std::abs(roll) < 1e-6 && std::abs(pitch + 12 * M_PI / 180) < 1e-6,
                "AirSim HORIZON does not hold world pitch");
        gimbal->stop();
        gimbal->stop();
        const auto stopped = capture.count();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        require(capture.count() == stopped, "AirSim callback survived stop");
        gimbal->start();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        require(capture.count() > stopped, "AirSim backend did not restart");
        gimbal->stop();

        Capture pole_capture;
        options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                     rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                     rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                                     rclcpp::Parameter("gimbal.model", "C20S"),
                                     rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                                     rclcpp::Parameter("gimbal.pitch_travel_max", 120.0),
                                     rclcpp::Parameter("gimbal.pitch_hold", -7.0),
                                     rclcpp::Parameter("gimbal.tracking_max_rate", 140.0),
                                     rclcpp::Parameter("gimbal.tracking_max_accel", 600.0)});
        auto pole_node = std::make_shared<rclcpp::Node>("gimbal_c20s_pole_test", options);
        pole_node->declare_parameter<bool>("airsim.enabled", false);
        auto pole_gimbal = apm_bridge::createGimbal(*pole_node,
            [&](auto msg) { pole_capture.receive(std::move(msg)); });
        pole_gimbal->setMode(apm_bridge::GimbalMode::AIM);
        pole_gimbal->start();
        std::this_thread::sleep_for(std::chrono::milliseconds(1800));
        tf2::Quaternion pole_camera;
        tf2::fromMsg(pole_capture.last().orientation, pole_camera);
        const auto pole_target = tf2::quatRotate(pole_camera, tf2::Vector3(std::cos(.2), 0, -std::sin(.2)));
        pole_gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        const auto pole_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
        double pole_error = 0;
        while (std::chrono::steady_clock::now() < pole_deadline)
        {
            tf2::fromMsg(pole_capture.last().orientation, pole_camera);
            const auto ray = tf2::quatRotate(pole_camera.inverse(), pole_target);
            pole_error = std::atan2(-ray.z(), std::hypot(ray.x(), ray.y()));
            pole_gimbal->updateTargetLos({true, pole_error, 0, 0, 0});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(std::abs(pole_error) < .03, "C20S body-Z AIM falsely triggered inverted-roll protection");
        pole_gimbal->stop();

        // The vehicle's installation (2026-12-14): the C20S is mounted upright, joint zero = camera
        // along body +Z. AIM is the same body-relative pose as above (joint -10 instead of 80), and
        // the MISSION window is the camera's pitch relative to the body, so its joint bounds shift
        // with the mount and a target below the AIM line is centred. With the bounds left
        // unshifted, joint -10 sat below the lower bound 20 and every correction toward the target
        // was zeroed (reproduced on the real gimbal the same day).
        Capture upright_capture;
        options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                     rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                     rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                                     rclcpp::Parameter("gimbal.model", "C20S"),
                                     rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                                     rclcpp::Parameter("gimbal.pitch_hold", -7.0),
                                     rclcpp::Parameter("gimbal.pitch_travel_min", -110.0),
                                     rclcpp::Parameter("gimbal.pitch_travel_max", 110.0),
                                     rclcpp::Parameter("gimbal.pitch_mission_min", -20.0),
                                     rclcpp::Parameter("gimbal.pitch_mission_max", 70.0),
                                     rclcpp::Parameter("gimbal.tracking_max_rate", 140.0),
                                     rclcpp::Parameter("gimbal.tracking_max_accel", 600.0),
                                     rclcpp::Parameter("gimbal.roll_hold_enter", 75.0),
                                     rclcpp::Parameter("gimbal.roll_hold_exit", 70.0),
                                     rclcpp::Parameter("gimbal.mount_rotation",
                                         std::vector<double>{0, 0, -1, 0, 1, 0, 1, 0, 0})});
        auto upright_node = std::make_shared<rclcpp::Node>("gimbal_c20s_upright_test", options);
        upright_node->declare_parameter<bool>("airsim.enabled", false);
        auto upright_gimbal = apm_bridge::createGimbal(*upright_node,
            [&](auto msg) { upright_capture.receive(std::move(msg)); });
        upright_gimbal->setMode(apm_bridge::GimbalMode::AIM);
        upright_gimbal->start();
        std::this_thread::sleep_for(std::chrono::milliseconds(1800));
        {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            // the mount relabels the joint (-10 instead of 80); it must not be multiplied into the
            // AIM pose itself (that pointed the camera 170 deg above the nose on 2026-11-13)
            const tf2::Quaternion desired(tf2::Vector3(0, 1, 0), 80 * M_PI / 180);
            require(std::abs(camera_relative.dot(desired)) > .999999,
                    "upright mount: AIM must stay the body-relative pose (mount must not rotate the AIM target)");
        }
        tf2::Quaternion upright_camera, aim_camera;
        tf2::fromMsg(upright_capture.last().orientation, aim_camera);   // the AIM line, in the world
        const auto upright_target = tf2::quatRotate(aim_camera, tf2::Vector3(std::cos(.2), 0, -std::sin(.2)));
        upright_gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        const auto upright_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
        double upright_error = 0;
        while (std::chrono::steady_clock::now() < upright_deadline)
        {
            tf2::fromMsg(upright_capture.last().orientation, upright_camera);
            const auto ray = tf2::quatRotate(upright_camera.inverse(), upright_target);
            upright_error = std::atan2(-ray.z(), std::hypot(ray.x(), ray.y()));
            upright_gimbal->updateTargetLos({true, upright_error, 0, 0, 0});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(std::abs(upright_error) < .03,
                "upright mount: MISSION did not centre a target below the AIM line (window bounds not shifted with the mount)");
        // ...and the shifted window still bounds the joint: -20/70 is 20 deg above the nose to 20 deg
        // past the zenith, i.e. joint [-70, 20] here, 30 deg above the AIM line. A target 40 deg
        // (0.7 rad) above the AIM line asks for joint 30; the camera must stop 30 deg up, 10 deg short.
        const auto high_target = tf2::quatRotate(aim_camera, tf2::Vector3(std::cos(.7), 0, std::sin(.7)));
        const auto high_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
        double high_error = 0;
        while (std::chrono::steady_clock::now() < high_deadline)
        {
            tf2::fromMsg(upright_capture.last().orientation, upright_camera);
            const auto ray = tf2::quatRotate(upright_camera.inverse(), high_target);
            high_error = std::atan2(-ray.z(), std::hypot(ray.x(), ray.y()));
            upright_gimbal->updateTargetLos({true, high_error, 0, 0, 0});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(std::abs(high_error + (.7 - 30 * M_PI / 180)) < .02,
                "upright mount: MISSION window must stop the joint at 20 deg (20 deg past the zenith) for this mount");
        // ...and when that engagement ends in flight the selector hands the camera to HORIZON parked
        // 20 deg past the world zenith. The latch keys on the vehicle's quantity, the tilt of the
        // pitch axis from horizontal (vendor cam_angle[0]); fed with the ZYX Euler roll of the camera
        // attitude it folded to 180 deg there and HORIZON held the camera overhead instead of
        // levelling it (2026-12-14; the real gimbal reports the base's -4 deg of roll at 95 and
        // 110 deg of pitch). That latch is a BAND on the tilt (75 deg in, 70 deg out, as both
        // parameter files fly it): on a level-pitch airframe, 75..110 deg of bank. Inside the band
        // HORIZON holds; past it the pitch axis is coming back to horizontal (the airframe is
        // getting inverted) and HORIZON levels again.
        const auto level_horizon = [&](const char *what) {
            tf2::fromMsg(upright_capture.last().orientation, upright_camera);
            double r, p, y;
            tf2::Matrix3x3(upright_camera).getRPY(r, p, y);
            // pitch_hold -7: the optical axis 7 deg below the horizon (tf2 pitch +7)
            require(std::abs(r) < 1e-3 && std::abs(p - 7 * M_PI / 180) < 1e-3, what);
        };
        // The pitch joint the simulator currently holds. On the upright mount the camera's pose
        // relative to the airframe (FRD, as the fake simulator stores it) is a rotation about Y by
        // 90 + joint; level with pitch_hold -7 is joint -97.
        const auto relative_joint = [&]() {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            const tf2::Matrix3x3 relative(camera_relative);
            return std::atan2(relative[0][2], relative[0][0]) * 180 / M_PI - 90;
        };
        const auto set_airframe = [&](double roll, double pitch) {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            body_ned.setRPY(roll, pitch, .4);
        };
        set_airframe(0, 0);
        upright_gimbal->setMode(apm_bridge::GimbalMode::HORIZON);
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
        level_horizon("upright mount: HORIZON must level a camera parked past the zenith (false roll protection)");
        require(std::abs(relative_joint() + 97) < .5, "upright mount: HORIZON did not put the joint at -97 (level)");
        // 80 deg of pitch-axis tilt: latched. The camera keeps the pose it had relative to the
        // airframe (the fake carries it along with the roll), joint -97. An unprotected single axis
        // is driven to joint about -89 by the horizon target projected on its axis.
        set_airframe(100 * M_PI / 180, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        require(std::abs(relative_joint() + 97) < .5,
                "upright mount: HORIZON roll protection must still hold the camera at 80 deg of pitch-axis tilt");
        // 60 deg of tilt: released. The old input (the ZYX roll of the camera attitude, 120 deg
        // here) stayed latched to 180 deg of bank; the vehicle's quantity lets the single axis
        // level again: joint about -86.5, the optical axis about 1.8 deg below the horizon.
        set_airframe(120 * M_PI / 180, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        tf2::fromMsg(upright_capture.last().orientation, upright_camera);
        const auto released_axis = tf2::quatRotate(upright_camera, tf2::Vector3(1, 0, 0));
        require(relative_joint() < -85 && relative_joint() > -88.5 &&
                    std::abs(std::asin(std::max(-1.0, std::min(1.0, released_axis.z()))) + 1.75 * M_PI / 180) < 1.5 * M_PI / 180,
                "upright mount: HORIZON must level again at 60 deg of pitch-axis tilt (the latch is a band on the tilt)");
        set_airframe(0, .2);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
        level_horizon("upright mount: HORIZON must stabilise again once the bank comes off");

        // MISSION keys its latch on the same tilt. It used to key on the bank about the body's
        // longitudinal axis, which stays past the threshold while the airframe is inverted. With
        // a target 8.6 deg above the optical axis (a negative pitch error: the camera starts 7 deg
        // below the horizon, below the MISSION window, which only lets it move up): track with the
        // axis level, hold at 85 deg of tilt, track again at 65 deg.
        set_airframe(0, 0);
        upright_gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        const auto feed = [&](double seconds) {
            const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
            while (std::chrono::steady_clock::now() < until)
            {
                upright_gimbal->updateTargetLos({true, -.15, 0, 0, 0});
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        };
        const auto world_attitude = [&]() {
            tf2::fromMsg(upright_capture.last().orientation, upright_camera);
            return upright_camera;
        };
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        auto before = world_attitude();
        feed(.6);
        require(before.angleShortestPath(world_attitude()) > 3 * M_PI / 180,
                "upright mount: MISSION did not track with the pitch axis level");
        set_airframe(85 * M_PI / 180, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        before = world_attitude();
        feed(.6);
        require(before.angleShortestPath(world_attitude()) < .5 * M_PI / 180,
                "upright mount: MISSION must hold at 85 deg of pitch-axis tilt (single-axis roll protection)");
        set_airframe(115 * M_PI / 180, 0);
        // the fake carries the camera along with every airframe step, latched or not: compare
        // against the attitude AFTER the step, so only the response to the target counts
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        before = world_attitude();
        feed(.8);
        require(before.angleShortestPath(world_attitude()) > 3 * M_PI / 180,
                "upright mount: MISSION must track again at 65 deg of pitch-axis tilt");
        upright_gimbal->stop();

        const tf2::Matrix3x3 ned_to_enu(0, 1, 0, 1, 0, 0, 0, 0, -1);
        const tf2::Matrix3x3 flu_to_frd(1, 0, 0, 0, -1, 0, 0, 0, -1);
        {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            apply_commands = false;
        }
        for (double joint_pitch : {75.0, 89.0, 90.0, 91.0, 110.0})
        {
            Capture reconstructed;
            options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                         rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                         rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                                         rclcpp::Parameter("gimbal.model", "C20S"),
                                         rclcpp::Parameter("gimbal.pitch_aim", 90 - joint_pitch),
                                         rclcpp::Parameter("gimbal.pitch_travel_max", 120.0)});
            auto mixed_node = std::make_shared<rclcpp::Node>("gimbal_c20s_reconstruction_test", options);
            mixed_node->declare_parameter<bool>("airsim.enabled", false);
            auto mixed_gimbal = apm_bridge::createGimbal(*mixed_node,
                [&](auto msg) { reconstructed.receive(std::move(msg)); });
            mixed_gimbal->setMode(apm_bridge::GimbalMode::AIM);
            mixed_gimbal->start();
            for (const auto &attitude : {std::array<double, 3>{.3, .4, 1.1},
                                        std::array<double, 3>{-.5, -.25, -2.0}})
            {
                {
                    std::lock_guard<std::mutex> lock(rpc_mutex);
                    body_ned.setRPY(attitude[0], attitude[1], attitude[2]);
                    camera_relative.setRotation(tf2::Vector3(0, 1, 0), joint_pitch * M_PI / 180);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(120));
                require(reconstructed.count() > 0, "AirSim C20S reconstruction callback missing");
                tf2::Quaternion measured;
                tf2::fromMsg(reconstructed.last().orientation, measured);
                std::lock_guard<std::mutex> lock(rpc_mutex);
                const auto expected = ned_to_enu * tf2::Matrix3x3(body_ned) *
                    tf2::Matrix3x3(camera_relative) * flu_to_frd;
                const auto actual = tf2::Matrix3x3(measured);
                for (int axis = 0; axis < 3; ++axis)
                    require((actual.getColumn(axis) - expected.getColumn(axis)).length() < 1e-6,
                            "AirSim C20S reconstructed pose differs from independent simulator ground truth");
            }
            mixed_gimbal->stop();
        }
        {
            std::lock_guard<std::mutex> lock(rpc_mutex);
            apply_commands = false;
        }
        for (const auto &model : {std::string("C20S"), std::string("C40D"), std::string("C200T")})
        {
            Capture reconstructed;
            options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                         rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                         rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                                         rclcpp::Parameter("gimbal.model", model)});
            auto model_node = std::make_shared<rclcpp::Node>("gimbal_all_model_pose_test", options);
            model_node->declare_parameter<bool>("airsim.enabled", false);
            auto model_gimbal = apm_bridge::createGimbal(*model_node,
                [&](auto msg) { reconstructed.receive(std::move(msg)); });
            for (double sign : {-1.0, 1.0})
            {
                {
                    std::lock_guard<std::mutex> lock(rpc_mutex);
                    body_ned.setRPY(.4 * sign, -.3, 1.1 * sign);
                    const double roll = model == "C20S" ? 0 : .4 * sign;
                    const double yaw = model == "C200T" ? -.7 * sign : 0;
                    const auto relative_flu = jointRotation(roll, sign * 110 * M_PI / 180, yaw);
                    (flu_to_frd * relative_flu * flu_to_frd).getRotation(camera_relative);
                }
                model_gimbal->start();
                std::this_thread::sleep_for(std::chrono::milliseconds(120));
                require(reconstructed.count() > 0, "All-model AirSim callback missing");
                tf2::Quaternion actual;
                tf2::fromMsg(reconstructed.last().orientation, actual);
                {
                    std::lock_guard<std::mutex> lock(rpc_mutex);
                    const auto expected = ned_to_enu * tf2::Matrix3x3(body_ned * camera_relative) * flu_to_frd;
                    for (int axis = 0; axis < 3; ++axis)
                        require((tf2::Matrix3x3(actual).getColumn(axis) - expected.getColumn(axis)).length() < 1e-6,
                                "AirSim model reconstruction differs from independent simulator ground truth");
                }
                model_gimbal->stop();
            }
        }
        server.stop();
        std::cout << "PASS: all-model AirSim encoder reconstruction, lifecycle, mount and AIM/MISSION/HORIZON tracking\n";
    }

    // airsim.world_orientation_commands: MISSION and HORIZON give the simulator the camera's WORLD
    // orientation (RPC simSetCameraOrientationWorld, the setpoint of the simulator's gimbal plant)
    // instead of a pose relative to an airframe pose read a few ms earlier (2026-11-27). Against a
    // fake simulator that answers each RPC the way the real one does:
    //   routing      MISSION/HORIZON send only world orientations, AIM only relative poses
    //   equivalence  with an airframe that does not move, both paths put the camera in the same
    //                world orientation
    //   read-to-land  a relative pose is resolved against the airframe when it lands, so the body's
    //                rotation since the pose this loop read goes straight into the camera; a world
    //                orientation has no such window.
    void airsimWorldOrientations()
    {
        rpc::server server("127.0.0.1", 0);
        std::mutex mutex;
        tf2::Quaternion read_body(0, 0, 0, 1);     // what simGetVehiclePose answers (NED)
        tf2::Quaternion landing_body(0, 0, 0, 1);  // what a relative pose is resolved against when it lands
        tf2::Quaternion camera_world(0, 0, 0, 1);  // where the camera points (NED)
        tf2::Quaternion last_world(0, 0, 0, 1);
        size_t relative_writes = 0, world_writes = 0;
        const auto toRpc = [](const tf2::Quaternion &q) { return RpcOrientation{q.x(), q.y(), q.z(), q.w()}; };
        const auto fromRpc = [](const RpcOrientation &q) {
            return tf2::Quaternion(q.x_val, q.y_val, q.z_val, q.w_val).normalized();
        };
        server.bind("simGetCameraInfo", [&](const std::string &, const std::string &) {
            std::lock_guard<std::mutex> lock(mutex);
            RpcCamera result;
            result.pose.orientation = toRpc(camera_world);
            return result;
        });
        server.bind("simGetVehiclePose", [&](const std::string &) {
            std::lock_guard<std::mutex> lock(mutex);
            RpcPose result;
            result.orientation = toRpc(read_body);
            return result;
        });
        server.bind("simSetCameraPose", [&](const std::string &, const RpcPose &pose, const std::string &) {
            std::lock_guard<std::mutex> lock(mutex);
            camera_world = landing_body * fromRpc(pose.orientation);   // rigid, against the airframe at landing
            ++relative_writes;
        });
        server.bind("simSetCameraOrientationWorld",
            [&](const std::string &, const RpcOrientation &orientation, const std::string &) {
            std::lock_guard<std::mutex> lock(mutex);
            camera_world = last_world = fromRpc(orientation);          // what the plant holds (ideal servo)
            ++world_writes;
        });
        server.async_run(1);
        const tf2::Matrix3x3 ned_to_enu(0, 1, 0, 1, 0, 0, 0, 0, -1);
        const tf2::Matrix3x3 flu_to_frd(1, 0, 0, 0, -1, 0, 0, 0, -1);
        const auto toEnu = [&](const tf2::Quaternion &q) {
            tf2::Quaternion result;
            (ned_to_enu * tf2::Matrix3x3(q) * flu_to_frd).getRotation(result);
            return result.normalized();
        };
        tf2::Quaternion body;
        body.setRPY(.1, .15, .4);
        const double turn = 15 * M_PI / 180;
        tf2::Quaternion turned;
        turned.setRPY(.1, .15 - turn, .4);
        struct Result
        {
            size_t relative_in_horizon = 0, world_in_horizon = 0;
            size_t relative_in_aim = 0, world_in_aim = 0, relative_in_mission = 0;
            // the fake's camera and the last world command (NED); the attitude the node published (bridge frame)
            tf2::Quaternion camera = tf2::Quaternion(0, 0, 0, 1), last_world = tf2::Quaternion(0, 0, 0, 1);
            tf2::Quaternion published = tf2::Quaternion(0, 0, 0, 1);
            double roll = 0, pitch = 0, yaw = 0, mission_error = 0;
        };
        const auto run = [&](bool world_commands, bool turning, bool aim_and_mission, const char *node_name) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                read_body = body;
                landing_body = turning ? turned : body;
                camera_world = body;
                relative_writes = world_writes = 0;
            }
            rclcpp::NodeOptions options;
            options.parameter_overrides({rclcpp::Parameter("airsim.enabled", true),
                                         rclcpp::Parameter("airsim.port", static_cast<int64_t>(server.port())),
                                         rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                                         rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                                         rclcpp::Parameter("gimbal.pitch_travel_max", 120.0),
                                         rclcpp::Parameter("gimbal.pitch_hold", 12.0),
                                         rclcpp::Parameter("gimbal.tracking_max_rate", 140.0),
                                         rclcpp::Parameter("gimbal.tracking_max_accel", 600.0),
                                         rclcpp::Parameter("airsim.timeout", .2),
                                         rclcpp::Parameter("airsim.world_orientation_commands", world_commands)});
            auto node = std::make_shared<rclcpp::Node>(node_name, options);
            node->declare_parameter<bool>("airsim.enabled", false);
            Capture capture;
            auto gimbal = apm_bridge::createGimbal(*node, [&](auto msg) { capture.receive(std::move(msg)); });
            Result result;
            gimbal->start();   // starts in HORIZON
            std::this_thread::sleep_for(std::chrono::milliseconds(900));
            require(capture.count() > 10, "AirSim world orientation callback missing");
            {
                std::lock_guard<std::mutex> lock(mutex);
                result.camera = camera_world;
                result.last_world = last_world;
                result.relative_in_horizon = relative_writes;
                result.world_in_horizon = world_writes;
            }
            tf2::Quaternion camera_enu;
            tf2::fromMsg(capture.last().orientation, camera_enu);
            result.published = camera_enu;
            tf2::Matrix3x3(camera_enu).getRPY(result.roll, result.pitch, result.yaw);
            if (aim_and_mission)
            {
                gimbal->setMode(apm_bridge::GimbalMode::AIM);
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    result.relative_in_aim = relative_writes - result.relative_in_horizon;
                    result.world_in_aim = world_writes - result.world_in_horizon;
                }
                // a world direction 23 deg below and 17 deg left of where the AIM camera points now
                const double target_pitch = .4, target_yaw = -.3;
                tf2::fromMsg(capture.last().orientation, camera_enu);
                const auto world_target = tf2::quatRotate(camera_enu, tf2::Vector3(
                    std::cos(target_pitch) * std::cos(target_yaw),
                    std::cos(target_pitch) * std::sin(target_yaw), -std::sin(target_pitch)));
                gimbal->setMode(apm_bridge::GimbalMode::MISSION);
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1500);
                while (std::chrono::steady_clock::now() < deadline)
                {
                    tf2::fromMsg(capture.last().orientation, camera_enu);
                    const auto ray = tf2::quatRotate(camera_enu.inverse(), world_target);
                    const double error_pitch = std::atan2(-ray.z(), std::hypot(ray.x(), ray.y()));
                    const double error_yaw = std::atan2(ray.y(), ray.x());
                    result.mission_error = std::max(std::abs(error_pitch), std::abs(error_yaw));
                    gimbal->updateTargetLos({true, error_pitch, error_yaw, 0, 0});
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    result.relative_in_mission = relative_writes - result.relative_in_horizon - result.relative_in_aim;
                }
            }
            gimbal->stop();
            return result;
        };
        const auto on = run(true, false, true, "gimbal_world_orientation_test");
        const auto off = run(false, false, false, "gimbal_relative_pose_test");
        const auto on_turned = run(true, true, false, "gimbal_world_orientation_turn_test");
        const auto off_turned = run(false, true, false, "gimbal_relative_pose_turn_test");
        server.stop();

        const auto angle = [](const tf2::Quaternion &a, const tf2::Quaternion &b) { return a.angleShortestPath(b); };
        // routing
        require(on.world_in_horizon > 10 && on.relative_in_horizon == 0,
                "world orientations on: HORIZON must send only simSetCameraOrientationWorld");
        require(on.relative_in_aim > 3 && on.world_in_aim == 0,
                "world orientations on: AIM must keep sending relative poses only");
        require(on.relative_in_mission == 0 && on.mission_error < .03,
                "world orientations on: MISSION did not centre the target with world orientations only");
        require(off.world_in_horizon == 0 && off.relative_in_horizon > 10,
                "world orientations off: HORIZON must send relative poses only");
        // equivalence on a still airframe, level horizon, published attitude = the camera's
        require(angle(on.camera, off.camera) < 1e-5,
                "world and relative commands disagree on a still airframe");
        // 1e-4 rad: the node rebuilds the orientation from its joint angles in single precision.
        // The bridge frame is ENU, so the airframe's NED yaw of 0.4 is a heading of pi/2 - 0.4.
        require(std::abs(on.roll) < 1e-4 && std::abs(on.pitch + 12 * M_PI / 180) < 1e-4 &&
                    std::abs(on.yaw - (M_PI_2 - .4)) < 1e-4,
                "HORIZON world orientation does not hold the level horizon and the airframe's heading");
        require(angle(on.published, toEnu(on.last_world)) < 1e-5,
                "the published attitude is not the world orientation the simulator holds");
        // read-to-land
        require(angle(on_turned.camera, on.camera) < 1e-5,
                "the airframe's rotation between the read and the landing entered a world orientation");
        require(std::abs(angle(off_turned.camera, off.camera) - turn) < 1e-4,
                "relative poses are expected to take the airframe's rotation between the read and the landing");
        std::cout << "PASS: world camera orientations (routing, equivalence with relative poses, "
                     "read-to-landing turn " << angle(off_turned.camera, off.camera) * 180 / M_PI << " deg vs "
                  << angle(on_turned.camera, on.camera) * 180 / M_PI << " deg)\n";
    }
#else
    void airsimBackend()
    {
        auto node = std::make_shared<rclcpp::Node>("gimbal_no_sdk_test");
        node->declare_parameter<bool>("airsim.enabled", true);
        bool rejected = false;
        try { apm_bridge::createGimbal(*node, [](auto) {}); }
        catch (const std::runtime_error &) { rejected = true; }
        require(rejected, "SDK-free build silently accepted AirSim gimbal");
        std::cout << "PASS: missing AirSim SDK is an explicit error\n";
    }
#endif

    // ---- The guidance node's MISSION rate command through the executors (2026-12-29) ----
    // Run as its own process (--external-command): these are wall-clock closed loops, and
    // boresightElevation() in the main run is sensitive to what precedes it. The command is
    // refreshed every tick the way the node's subscription delivers it (a command older than
    // gimbal.command_timeout is not executed); the profile is the vehicle's and the simulator's
    // (600 deg/s, 900 deg/s^2): +1 rad/s is 57.30 deg/s, i.e. op_value -573 in the vendor's
    // nose-up sign, reached from rest in 64 ms.
    //
    // The C20S fake: every control packet is parsed; `feedback` is answered once per pump while
    // `answer` is true. Without answers the gimbal sees no feedback while the packets it keeps
    // sending are still read, so what the law outputs without feedback can be asserted.
    class FakeC20S
    {
    public:
        FakeC20S()
        {
            feedback.sync[0] = 0xB5;
            feedback.sync[1] = 0x9A;
            feedback.gbc_stat = 4;
            feedback.cmd.value = 4;
            feedback.cmd.stat = 1;
        }
        void pump(bool answer)
        {
            std::array<uint8_t, 4096> input{};
            const auto count = ::read(pty.fd, input.data(), input.size());
            if (count > 0)
                buffer.insert(buffer.end(), input.begin(), input.begin() + count);
            while (buffer.size() >= sizeof(xfrobot::Gcu2GbcPkt_t))
            {
                if (buffer[0] != 0xA9 || buffer[1] != 0x5B)
                {
                    buffer.erase(buffer.begin());
                    continue;
                }
                const auto crc = crc16(buffer.data(), 38);
                require(crc == ((uint16_t(buffer[38]) << 8) | buffer[39]), "C20S control CRC");
                xfrobot::Gcu2GbcPkt_t packet;
                std::memcpy(&packet, buffer.data(), sizeof(packet));
                buffer.erase(buffer.begin(), buffer.begin() + sizeof(packet));
                if (packet.cmd.value != 4)
                    continue;
                last = packet;
                ++manual;
                for (int i = 0; i < 3; ++i)
                {
                    min_op[i] = std::min(min_op[i], packet.gbc[i].op_value);
                    max_op[i] = std::max(max_op[i], packet.gbc[i].op_value);
                }
            }
            if (!answer)
                return;
            const auto checksum = crc16(reinterpret_cast<const uint8_t *>(&feedback), 24);
            feedback.crc[0] = checksum >> 8;
            feedback.crc[1] = checksum & 0xff;
            require(::write(pty.fd, &feedback, sizeof(feedback)) == sizeof(feedback), "C20S feedback write");
        }
        // Extremes of op_value over the manual-control packets seen since the last arm().
        void arm()
        {
            for (int i = 0; i < 3; ++i)
            {
                min_op[i] = 32767;
                max_op[i] = -32768;
            }
        }
        int16_t op(int axis) const { return last.gbc[axis].op_value; }
        Pty pty;
        xfrobot::Gbc2GcuPkt_t feedback{};
        xfrobot::Gcu2GbcPkt_t last{};
        int manual = 0;
        int16_t min_op[3] = {32767, 32767, 32767}, max_op[3] = {-32768, -32768, -32768};
    private:
        std::vector<uint8_t> buffer;
    };

    // A C20S over a PTY with the pose callback: configured from parameters (the node's path:
    // gimbal.model, gimbal.mission_command_from_interceptor, gimbal.command_timeout) or from a
    // C++ config (the tools' path).
    struct Rig
    {
        explicit Rig(const rclcpp::NodeOptions &node_options)
            : node(std::make_shared<rclcpp::Node>(name(), node_options)), config(xfrobot::GimbalConfig::fromParameters(*node))
        {
            build();
        }
        explicit Rig(const xfrobot::GimbalConfig &given)
            : node(std::make_shared<rclcpp::Node>(name())), config(given)
        {
            build();
        }
        // The MISSION window as the two profiles fly it (20..40: the camera's pitch relative to
        // the body from 50 to 70 deg above the nose), the vehicle's tracking numbers, the
        // vehicle's 75/70 protection band, no homing.
        static rclcpp::NodeOptions options(bool from_interceptor, const std::vector<double> &mount = {},
                                          double mission_min = -1000, double mission_max = 1000, double pitch_hold = 0.0)
        {
            std::vector<rclcpp::Parameter> overrides{
                rclcpp::Parameter("gimbal.model", "C20S"),
                rclcpp::Parameter("gimbal.mission_command_from_interceptor", from_interceptor),
                rclcpp::Parameter("gimbal.command_timeout", 0.1),
                rclcpp::Parameter("gimbal.tracking_gain", 2.0),
                rclcpp::Parameter("gimbal.tracking_rate_feedforward", 1.0),
                rclcpp::Parameter("gimbal.tracking_max_rate", 600.0),
                rclcpp::Parameter("gimbal.tracking_max_accel", 900.0),
                rclcpp::Parameter("gimbal.tracking_filter_tau", 0.12),
                rclcpp::Parameter("gimbal.los_timeout", 0.5),
                rclcpp::Parameter("gimbal.pitch_travel_min", -110.0),
                rclcpp::Parameter("gimbal.pitch_travel_max", 110.0),
                rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                rclcpp::Parameter("gimbal.pitch_hold", pitch_hold),
                rclcpp::Parameter("gimbal.roll_hold_enter", 75.0),
                rclcpp::Parameter("gimbal.roll_hold_exit", 70.0),
                rclcpp::Parameter("gimbal.home_on_connect", false),
                rclcpp::Parameter("gimbal.pitch_mission_min", mission_min),
                rclcpp::Parameter("gimbal.pitch_mission_max", mission_max)};
            if (!mount.empty())
                overrides.emplace_back("gimbal.mount_rotation", mount);
            rclcpp::NodeOptions result;
            result.parameter_overrides(overrides);
            return result;
        }
        void start(apm_bridge::GimbalMode mode)
        {
            gimbal->setMode(mode);
            gimbal->start();
        }
        void stop() { gimbal->stop(); }
        // tick: the per-iteration inputs (the command, the box, the fake's feedback fields)
        void drive(int milliseconds, bool answer, const std::function<void()> &tick = {})
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
            while (std::chrono::steady_clock::now() < deadline)
            {
                if (tick)
                    tick();
                fake.pump(answer);
                gimbal->updateVehicleState(imu, 9.80665);
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        FakeC20S fake;
        Capture capture;
        rclcpp::Node::SharedPtr node;
        xfrobot::GimbalConfig config;
        std::unique_ptr<xfrobot::GimbalControl> gimbal;
        sensor_msgs::msg::Imu imu = vehicle(0);
    private:
        static std::string name()
        {
            static int counter = 0;
            return "gimbal_external_command_test_" + std::to_string(++counter);
        }
        void build()
        {
            gimbal = std::make_unique<xfrobot::GimbalControl>(*node, fake.pty.port, config,
                [&](auto msg) { capture.receive(std::move(msg)); });
        }
    };

    const apm_bridge::GimbalRateCommand kPitchDown{true, {0, 1, 0}, 0}; // camera FLU: +1 rad/s pitch-down
    const apm_bridge::GimbalRateCommand kPitchUp{true, {0, -1, 0}, 0};  // camera FLU: 1 rad/s pitch-up

    void externalCommandSustainedOnHardware()
    {
        Rig rig(Rig::options(true));
        rig.start(apm_bridge::GimbalMode::MISSION);
        rig.fake.arm();
        rig.drive(150, true, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        require(rig.fake.manual > 20, "no manual control packets from the gimbal");
        const auto &pitch = rig.fake.last.gbc[1];
        require(pitch.wk_mode == 1 && pitch.op_type == 2 && pitch.op_value == -573,
                "hardware MISSION executes a fresh +1 rad/s pitch-down command as LOCK/REAL_SPEED op -573 exactly (no low-pass)");
        const auto &roll = rig.fake.last.gbc[0];
        const auto &yaw = rig.fake.last.gbc[2];
        require(roll.op_value == 0 && yaw.op_value == 0 && roll.wk_mode == 1 && yaw.wk_mode == 1 &&
                roll.op_type == 2 && yaw.op_type == 2,
                "on the C20S the absent roll and yaw axes are locked at zero real speed under the command");
        require(rig.fake.max_op[1] <= 0 && rig.fake.min_op[1] >= -573,
                "the slew approaches the command from zero and never overshoots it");
        rig.drive(200, true, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        require(rig.fake.op(1) == -573, "sustained: the command is executed as long as it is fresh");
        rig.stop();
        std::cout << "PASS: hardware MISSION executes a fresh +1 rad/s command as -573 exactly, absent axes 0, sustained\n";
    }

    void externalCommandWindowGateOnHardware()
    {
        // The MISSION window gates the external command exactly as it gates the own law: only
        // motion out of the window is blocked, inward motion goes. The bounds are the camera's
        // pitch relative to the body through the mount (missionJointMin/MaxDeg); the encoder is
        // placed half a degree outside each.
        struct Case { const char *label; std::vector<double> mount; double boresight; };
        const Case cases[] = {{"identity mount", {}, 0.0},
                              {"upright mount", {0, 0, -1, 0, 1, 0, 1, 0, 0}, 90.0}};
        for (const auto &c : cases)
        {
            Rig rig(Rig::options(true, c.mount, 20, 40));
            const double lower = rig.config.missionJointMinDeg(), upper = rig.config.missionJointMaxDeg();
            require(upper - lower > 10, "MISSION window bounds were not converted through the mount");
            const auto at_joint = [&](double joint) {
                rig.fake.feedback.mtr_angle[0] = static_cast<int16_t>(std::lround(-joint * 100)); // encoder: nose-down positive
                rig.fake.feedback.cam_angle[1] = static_cast<int16_t>(std::lround((joint + c.boresight) * 100));
            };
            const auto check = [&](bool condition, const char *what) {
                if (!condition)
                    throw std::runtime_error(std::string(c.label) + ": " + what);
            };
            rig.start(apm_bridge::GimbalMode::MISSION);
            rig.drive(300, true, [&] { at_joint(lower - .5); rig.gimbal->updateRateCommand(kPitchDown); });
            check(rig.fake.op(1) == 0, "lower MISSION bound did not block an outward (pitch-down) command");
            rig.drive(300, true, [&] { at_joint(lower - .5); rig.gimbal->updateRateCommand(kPitchUp); });
            check(rig.fake.op(1) == 573, "lower MISSION bound did not let the inward (pitch-up) command through");
            rig.drive(300, true, [&] { at_joint(upper + .5); rig.gimbal->updateRateCommand(kPitchUp); });
            check(rig.fake.op(1) == 0, "upper MISSION bound did not block an outward (pitch-up) command");
            rig.drive(300, true, [&] { at_joint(upper + .5); rig.gimbal->updateRateCommand(kPitchDown); });
            check(rig.fake.op(1) == -573, "upper MISSION bound did not let the inward (pitch-down) command through");
            rig.stop();
        }
        std::cout << "PASS: the MISSION window gates the external command at both bounds through the mount "
                     "(identity and upright), inward allowed\n";
    }

    void externalCommandUnderRollProtection()
    {
        Rig rig(Rig::options(true));
        rig.start(apm_bridge::GimbalMode::MISSION);
        const auto tick = [&] { rig.gimbal->updateRateCommand(kPitchDown); };
        rig.drive(200, true, tick);
        require(rig.fake.op(1) == -573, "before the band the command is executed");
        rig.fake.feedback.cam_angle[0] = 8000; // 80 deg of pitch-axis tilt: inside the 75/70 band
        rig.drive(250, true, tick);
        rig.fake.arm();
        rig.drive(60, true, tick);
        require(rig.fake.max_op[0] == 0 && rig.fake.max_op[1] == 0 && rig.fake.max_op[2] == 0 &&
                rig.fake.last.gbc[1].op_type == 2 && rig.fake.last.gbc[1].wk_mode == 1,
                "80 deg of pitch-axis tilt: the C20S roll protection zeroes a fresh command on every axis");
        // 65 deg: below the exit. The controller was reset throughout the band, so the command
        // is re-applied slewed from zero: the first motion is slower than the command.
        rig.fake.feedback.cam_angle[0] = 6500;
        rig.fake.arm();
        int16_t first_motion = 0;
        const auto release_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
        while (std::chrono::steady_clock::now() < release_deadline)
        {
            tick();
            rig.fake.pump(true);
            if (first_motion == 0 && rig.fake.op(1) != 0)
                first_motion = rig.fake.op(1);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        require(first_motion < 0 && first_motion > -573,
                "released from the band: the command is re-applied slewed from zero (not jumped to -573)");
        require(rig.fake.op(1) == -573 && rig.fake.op(0) == 0 && rig.fake.op(2) == 0,
                "65 deg: released below the exit, the fresh command is executed again");
        rig.stop();
        std::cout << "PASS: the C20S roll protection dominates a fresh command (80 deg: all op 0; 65 deg: slewed back to -573)\n";
    }

    void externalCommandWithoutFeedback()
    {
        Rig rig(Rig::options(true));
        rig.start(apm_bridge::GimbalMode::MISSION);
        const auto tick = [&] { rig.gimbal->updateRateCommand(kPitchDown); };
        rig.drive(200, true, tick);
        require(rig.fake.op(1) == -573 && rig.capture.count() > 0,
                "with feedback: the command is executed and poses are published");
        // Feedback stops; the command keeps arriving.
        rig.drive(250, false, tick);
        rig.fake.arm();
        rig.drive(100, false, tick);
        require(rig.fake.max_op[0] == 0 && rig.fake.max_op[1] == 0 && rig.fake.max_op[2] == 0 && rig.fake.manual > 5,
                "200 ms without feedback: the law is stopped (op 0) although the command is fresh");
        const auto count = rig.capture.count();
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        rclcpp::spin_some(rig.node);
        require(rig.capture.count() == count, "without feedback no camera pose is published");
        rig.drive(200, true, tick);
        require(rig.fake.op(1) == -573 && rig.capture.count() > count,
                "feedback back: the command is executed and the poses return");
        rig.stop();
        std::cout << "PASS: no feedback for 350 ms stops a fresh command (op 0) and publishes no pose; it recovers\n";
    }

    void externalCommandIgnoredOutsideMission()
    {
        Rig rig(Rig::options(true, {}, -1000, 1000, -7.0));
        rig.start(apm_bridge::GimbalMode::AIM);
        rig.drive(300, true);
        require(rig.fake.last.gbc[1].op_type == 2 && rig.fake.op(1) == 6000,
                "AIM: the rate toward pitch_aim saturates at 600 deg/s (camera level, 80 deg to go)");
        const auto aim_op = rig.fake.op(1);
        rig.drive(300, true, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        require(rig.fake.last.gbc[1].op_type == 2 && rig.fake.op(1) == aim_op,
                "AIM: a fresh command changes nothing (still its rate toward pitch_aim)");
        rig.gimbal->setMode(apm_bridge::GimbalMode::HORIZON);
        rig.drive(1500, true); // the LOCK angle trajectory settles on pitch_hold
        require(rig.fake.last.gbc[1].op_type == 0 && rig.fake.op(1) == -700,
                "HORIZON: LOCK angle toward pitch_hold -7 (op -700) once settled");
        const auto horizon_op = rig.fake.op(1);
        rig.drive(300, true, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        require(rig.fake.last.gbc[1].op_type == 0 && rig.fake.op(1) == horizon_op,
                "HORIZON: a fresh command changes nothing (still the angle toward pitch_hold)");
        rig.gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        rig.drive(200, true, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        require(rig.fake.last.gbc[1].op_type == 2 && rig.fake.op(1) == -573, "entering MISSION: the command is executed");
        rig.stop();
        std::cout << "PASS: a fresh command is not executed in AIM or HORIZON; entering MISSION executes it\n";
    }

    void externalCommandExpiryOnHardware()
    {
        Rig rig(Rig::options(true));
        rig.start(apm_bridge::GimbalMode::MISSION);
        const apm_bridge::TargetLos box{true, .2, 0, 0, 0}; // 0.2 rad below the optical axis
        const auto feed_box = [&] { rig.gimbal->updateTargetLos(box); };
        rig.drive(1200, true, feed_box);
        require(rig.fake.op(1) == -229,
                "own law with a fresh box 0.2 rad down: gain 2 -> 0.4 rad/s = 22.9 deg/s pitch-down (op -229)");
        rig.drive(300, true, [&] { feed_box(); rig.gimbal->updateRateCommand(kPitchUp); });
        require(rig.fake.op(1) == 573, "a fresh command replaces the own law");
        // The command stops coming (its last copy expires after 0.1 s); the box stays fresh.
        rig.drive(1300, true, feed_box);
        require(rig.fake.op(1) == -229, "expired: the own law's output again with a fresh box");
        // No box either: the rates decay to zero.
        rig.drive(1500, true, [&] { rig.gimbal->updateTargetLos({}); });
        require(rig.fake.op(1) == 0 && rig.fake.op(0) == 0 && rig.fake.op(2) == 0,
                "expired with no box: the rates decay to 0");
        rig.stop();
        std::cout << "PASS: an expired command hands MISSION back to the own law (fresh box: op -229; no box: 0)\n";
    }

    void externalCommandSwitchedOffOnHardware()
    {
        // gimbal.mission_command_from_interceptor false (the parameter), and the C++ default
        // path the tools use: a stored command changes nothing.
        for (int variant = 0; variant < 2; ++variant)
        {
            std::unique_ptr<Rig> rig;
            if (variant == 0)
            {
                rig = std::make_unique<Rig>(Rig::options(false));
            }
            else
            {
                auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
                config.pitch.min_deg = -110;
                config.pitch.max_deg = 110;
                config.pitch_aim_deg = 10;
                config.tracking.max_rate_dps = 600;
                config.tracking.max_accel_dps2 = 900;
                config.tracking.filter_tau = .12;
                config.tracking.los_timeout = .5;
                require(!config.tracking.external_command, "the C++ default keeps the external command off");
                rig = std::make_unique<Rig>(config);
            }
            require(!rig->config.tracking.external_command, "the switch must be off in this loop");
            rig->start(apm_bridge::GimbalMode::MISSION);
            const apm_bridge::TargetLos box{true, .2, 0, 0, 0};
            const auto feed_box = [&] { rig->gimbal->updateTargetLos(box); };
            rig->drive(1200, true, feed_box);
            require(rig->fake.op(1) == -229, "own law before the command");
            rig->drive(300, true, [&] { feed_box(); rig->gimbal->updateRateCommand(kPitchUp); });
            require(rig->fake.op(1) == -229, "switch off: a fresh command changes nothing (the own law's output stays)");
            rig->stop();
        }
        std::cout << "PASS: with the switch off (parameter false, C++ default) a fresh command is not executed\n";
    }

    void externalCommandRejectedOnHardware()
    {
        Rig rig(Rig::options(true));
        rig.start(apm_bridge::GimbalMode::MISSION);
        const auto tick = [&] { rig.gimbal->updateRateCommand(kPitchDown); };
        const auto rejected = [&](const apm_bridge::GimbalRateCommand &command, const char *what) {
            bool thrown = false;
            try { rig.gimbal->updateRateCommand(command); }
            catch (const std::invalid_argument &) { thrown = true; }
            require(thrown, what);
            // No refresh for 30 ms: the previous command must still be in force.
            rig.drive(30, true);
            require(rig.fake.op(1) == -573, "after a rejected command the previous command stays in force");
        };
        rig.drive(200, true, tick);
        rejected({true, {0, std::numeric_limits<double>::quiet_NaN(), 0}, 0}, "a NaN rate is rejected at the executor");
        rig.drive(100, true, tick);
        rejected({true, {0, std::numeric_limits<double>::infinity(), 0}, 0}, "an infinite rate is rejected at the executor");
        rig.drive(100, true, tick);
        rejected({true, {0, 1, 0}, -.05}, "a stamp ahead of the clock (negative age) is rejected at the executor");
        rig.stop();
        std::cout << "PASS: NaN/inf rates and a stamp ahead of the clock are rejected; the previous command stays\n";
    }

#ifdef APM_BRIDGE_AIRSIM
    // The simulator as an RPC capture: the camera is an ideal servo on the world orientation
    // MISSION/HORIZON send (simSetCameraOrientationWorld); AIM's relative poses land against the
    // still airframe. Every world orientation is recorded with its arrival time.
    class FakeAirSim
    {
    public:
        FakeAirSim() : server("127.0.0.1", 0)
        {
            server.bind("simGetCameraInfo", [&](const std::string &, const std::string &) {
                std::lock_guard<std::mutex> lock(mutex);
                RpcCamera result;
                result.pose.orientation = toRpc(camera_world);
                return result;
            });
            server.bind("simGetVehiclePose", [&](const std::string &) {
                std::lock_guard<std::mutex> lock(mutex);
                RpcPose result;
                result.orientation = toRpc(body_ned);
                return result;
            });
            server.bind("simSetCameraPose", [&](const std::string &, const RpcPose &pose, const std::string &) {
                std::lock_guard<std::mutex> lock(mutex);
                camera_world = body_ned * fromRpc(pose.orientation);
                ++relative_writes;
            });
            server.bind("simSetCameraOrientationWorld",
                [&](const std::string &, const RpcOrientation &orientation, const std::string &) {
                    std::lock_guard<std::mutex> lock(mutex);
                    camera_world = fromRpc(orientation);
                    world.push_back(WorldCommand{camera_world, std::chrono::steady_clock::now()});
                });
            server.async_run(1);
        }
        ~FakeAirSim() { server.stop(); }
        struct WorldCommand
        {
            tf2::Quaternion orientation; // NED, what the plant holds
            std::chrono::steady_clock::time_point stamp;
        };
        std::vector<WorldCommand> worldCommands() const
        {
            std::lock_guard<std::mutex> lock(mutex);
            return world;
        }
        size_t relativeWrites() const
        {
            std::lock_guard<std::mutex> lock(mutex);
            return relative_writes;
        }
        // The pitch joint the camera holds relative to the still airframe (the upright mount: a
        // rotation about Y by 90 + joint), the quantity the MISSION window gates on.
        double joint() const
        {
            std::lock_guard<std::mutex> lock(mutex);
            const tf2::Matrix3x3 relative(camera_world);
            return std::atan2(relative[0][2], relative[0][0]) * 180 / M_PI - 90;
        }
        int port() const { return server.port(); }
    private:
        static RpcOrientation toRpc(const tf2::Quaternion &q) { return RpcOrientation{q.x(), q.y(), q.z(), q.w()}; }
        static tf2::Quaternion fromRpc(const RpcOrientation &q)
        {
            return tf2::Quaternion(q.x_val, q.y_val, q.z_val, q.w_val).normalized();
        }
        rpc::server server;
        mutable std::mutex mutex;
        tf2::Quaternion camera_world{0, 0, 0, 1};
        const tf2::Quaternion body_ned{0, 0, 0, 1};
        std::vector<WorldCommand> world;
        size_t relative_writes = 0;
    };

    // The AirSim executor over the RPC capture, configured as the simulator flies it
    // (world orientation commands, the vehicle's tracking numbers, no homing).
    struct AirsimRig
    {
        AirsimRig(const FakeAirSim &simulator, const std::vector<rclcpp::Parameter> &extra)
            : node(std::make_shared<rclcpp::Node>(name(), options(simulator, extra)))
        {
            node->declare_parameter<bool>("airsim.enabled", false);
            gimbal = apm_bridge::createGimbal(*node, [&](auto msg) { capture.receive(std::move(msg)); });
            require(gimbal != nullptr, "AirSim gimbal missing");
        }
        static rclcpp::NodeOptions options(const FakeAirSim &simulator, const std::vector<rclcpp::Parameter> &extra)
        {
            std::vector<rclcpp::Parameter> overrides{
                rclcpp::Parameter("airsim.enabled", true),
                rclcpp::Parameter("airsim.port", static_cast<int64_t>(simulator.port())),
                rclcpp::Parameter("airsim.vehicle_name", "TestVehicle"),
                rclcpp::Parameter("airsim.timeout", .2),
                rclcpp::Parameter("airsim.world_orientation_commands", true),
                rclcpp::Parameter("gimbal.model", "C20S"),
                rclcpp::Parameter("gimbal.mission_command_from_interceptor", true),
                rclcpp::Parameter("gimbal.command_timeout", 0.1),
                rclcpp::Parameter("gimbal.tracking_gain", 2.0),
                rclcpp::Parameter("gimbal.tracking_rate_feedforward", 1.0),
                rclcpp::Parameter("gimbal.tracking_max_rate", 600.0),
                rclcpp::Parameter("gimbal.tracking_max_accel", 900.0),
                rclcpp::Parameter("gimbal.tracking_filter_tau", 0.12),
                rclcpp::Parameter("gimbal.los_timeout", 0.5),
                rclcpp::Parameter("gimbal.pitch_travel_min", -110.0),
                rclcpp::Parameter("gimbal.pitch_travel_max", 110.0),
                rclcpp::Parameter("gimbal.pitch_aim", 10.0),
                rclcpp::Parameter("gimbal.pitch_hold", -7.0),
                rclcpp::Parameter("gimbal.roll_hold_enter", 75.0),
                rclcpp::Parameter("gimbal.roll_hold_exit", 70.0),
                rclcpp::Parameter("gimbal.home_on_connect", false)};
            overrides.insert(overrides.end(), extra.begin(), extra.end());
            rclcpp::NodeOptions result;
            result.parameter_overrides(overrides);
            return result;
        }
        void drive(int milliseconds, const std::function<void()> &tick = {})
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
            while (std::chrono::steady_clock::now() < deadline)
            {
                if (tick)
                    tick();
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }
        Capture capture;
        rclcpp::Node::SharedPtr node;
        std::unique_ptr<apm_bridge::Gimbal> gimbal;
    private:
        static std::string name()
        {
            static int counter = 0;
            return "gimbal_external_command_airsim_test_" + std::to_string(++counter);
        }
    };

    const tf2::Quaternion nedToEnuFlu(const tf2::Quaternion &ned)
    {
        // NED/FRD -> ENU/FLU: the frame the node computes in and publishes
        const tf2::Matrix3x3 ned_to_enu(0, 1, 0, 1, 0, 0, 0, 0, -1);
        const tf2::Matrix3x3 flu_to_frd(1, 0, 0, 0, -1, 0, 0, 0, -1);
        tf2::Quaternion result;
        (ned_to_enu * tf2::Matrix3x3(ned) * flu_to_frd).getRotation(result);
        return result.normalized();
    }

    void externalCommandAirsimRate()
    {
        FakeAirSim fake;
        AirsimRig rig(fake, {});
        rig.gimbal->updateVehicleState(vehicle(0), 9.80665);
        rig.gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        rig.gimbal->start();
        rig.drive(1000, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        rig.gimbal->stop();
        const auto world = fake.worldCommands();
        require(world.size() > 20, "AirSim MISSION sent no world orientations");
        size_t checked = 0;
        double total_angle = 0, total_time = 0;
        for (size_t i = 1; i < world.size(); ++i)
        {
            const double dt = std::chrono::duration<double>(world[i].stamp - world[i - 1].stamp).count();
            if (dt < .005 || dt > .1)
                continue;
            // the slew (64 ms) and the mode-change transient are over: every step is at the command
            if (std::chrono::duration<double>(world[i - 1].stamp - world.front().stamp).count() < .25)
                continue;
            const auto previous = nedToEnuFlu(world[i - 1].orientation), current = nedToEnuFlu(world[i].orientation);
            auto delta = previous.inverse() * current;
            if (delta.w() < 0)
                delta = tf2::Quaternion(-delta.x(), -delta.y(), -delta.z(), -delta.w());
            const tf2::Vector3 axis(delta.x(), delta.y(), delta.z());
            const double angle = 2 * std::atan2(axis.length(), delta.w());
            require(axis.normalized().y() > .999, "AirSim MISSION: the world orientation must turn about the camera's y axis");
            // measured on the development machine: every step within 1% (the node's dt and the
            // arrival stamps are taken a few ms apart); 5% leaves room for scheduling jitter
            require(std::abs(angle - dt) < .05 * dt + 1e-4, "AirSim MISSION: consecutive world orientations must differ by 1 rad/s x dt");
            total_angle += angle;
            total_time += dt;
            ++checked;
        }
        require(checked > 15 && std::abs(total_angle / total_time - 1.0) < .03,
                "AirSim MISSION: a fresh +1 rad/s command turns the camera at 1 rad/s about its y axis");
        std::cout << "PASS: AirSim MISSION executes a fresh +1 rad/s command as a world turn about the camera's y axis at "
                  << total_angle / total_time << " rad/s over " << checked << " steps\n";
    }

    void externalCommandAirsimWindowGate()
    {
        FakeAirSim fake;
        const std::vector<double> upright{0, 0, -1, 0, 1, 0, 1, 0, 0};
        const std::vector<rclcpp::Parameter> window{rclcpp::Parameter("gimbal.mount_rotation", upright),
                                                    rclcpp::Parameter("gimbal.pitch_mission_min", -20.0),
                                                    rclcpp::Parameter("gimbal.pitch_mission_max", 45.0)};
        {
            // The window's joint bounds as the bridge converts them: 20..45 deg above the nose
            // is joint [-45, 20] on the upright mount.
            auto twin = std::make_shared<rclcpp::Node>("gimbal_external_command_bounds", AirsimRig::options(fake, window));
            const auto config = xfrobot::GimbalConfig::fromParameters(*twin);
            require(std::abs(config.missionJointMinDeg() + 45) < 1e-6 && std::abs(config.missionJointMaxDeg() - 20) < 1e-6,
                    "upright mount: the window -20/45 must be joint [-45, 20]");
        }
        AirsimRig rig(fake, window);
        rig.gimbal->updateVehicleState(vehicle(0), 9.80665);
        rig.gimbal->setMode(apm_bridge::GimbalMode::AIM);
        rig.gimbal->start();
        rig.drive(1500);
        require(std::abs(fake.joint() + 10) < 1, "AIM did not put the joint at -10 (80 deg above the nose)");
        tf2::Quaternion aim_camera;
        tf2::fromMsg(rig.capture.last().orientation, aim_camera);
        // a world target 0.2 rad below the AIM line (joint about -21.5: inside the window)
        const auto target = tf2::quatRotate(aim_camera, tf2::Vector3(std::cos(.2), 0, -std::sin(.2)));
        rig.gimbal->setMode(apm_bridge::GimbalMode::MISSION);
        // Pitch-up: the joint runs to the upper window bound and is pinned there while the
        // command keeps asking for more (no target is fed: the own law alone would hold). The
        // gate acts on the measured joint, so the pin sits at most one step (57 deg/s x dt) past
        // the bound: 20.4 in practice.
        rig.drive(1500, [&] { rig.gimbal->updateRateCommand(kPitchUp); });
        const double upper = fake.joint();
        require(upper >= 19.99 && upper <= 26, "AirSim MISSION window: the upper bound must pin the joint at 20 deg under the command");
        rig.drive(300, [&] { rig.gimbal->updateRateCommand(kPitchUp); });
        require(std::abs(fake.joint() - upper) < .05, "AirSim MISSION window: the joint must stay pinned at the upper bound");
        // Pitch-down: down to the lower bound.
        rig.drive(2000, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        const double lower = fake.joint();
        require(lower <= -44.99 && lower >= -51, "AirSim MISSION window: the lower bound must pin the joint at -45 deg under the command");
        rig.drive(300, [&] { rig.gimbal->updateRateCommand(kPitchDown); });
        require(std::abs(fake.joint() - lower) < .05, "AirSim MISSION window: the joint must stay pinned at the lower bound");
        // The command stops coming: the own law centres the target fed with updateTargetLos,
        // moving inward from the lower bound.
        double error = 0;
        const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
        while (std::chrono::steady_clock::now() < until)
        {
            tf2::Quaternion camera;
            tf2::fromMsg(rig.capture.last().orientation, camera);
            const auto ray = tf2::quatRotate(camera.inverse(), target);
            error = std::atan2(-ray.z(), std::hypot(ray.x(), ray.y()));
            rig.gimbal->updateTargetLos({true, error, 0, 0, 0});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        require(std::abs(error) < .03, "AirSim: an expired command must hand MISSION to the own law, which centres the target");
        require(fake.joint() > lower + 10, "AirSim: the own law must bring the joint back inward from the lower bound");
        rig.gimbal->stop();
        std::cout << "PASS: AirSim MISSION window pins the joint at 20 / -45 deg under the command; expiry centres a target again\n";
    }
#endif

    void externalCommandLoops()
    {
        externalCommandSustainedOnHardware();
        externalCommandWindowGateOnHardware();
        externalCommandUnderRollProtection();
        externalCommandWithoutFeedback();
        externalCommandIgnoredOutsideMission();
        externalCommandExpiryOnHardware();
        externalCommandSwitchedOffOnHardware();
        externalCommandRejectedOnHardware();
#ifdef APM_BRIDGE_AIRSIM
        externalCommandAirsimRate();
        externalCommandAirsimWindowGate();
#endif
    }
}

    void bodyRatePropagation()
    {
        const tf2::Quaternion level(0, 0, 0, 1);
        const tf2::Quaternion zero_omega_out = apm_bridge::propagateBodyRates(level, tf2::Vector3(0, 0, 0), 0.5);
        require(std::abs(zero_omega_out.dot(level)) > 1 - 1e-12, "zero body rate must leave attitude unchanged");
        // omega = 90 deg/s about +Z for 0.5 s -> 45 deg yaw: boresight (1,0,0) -> (cos45, sin45, 0)
        const auto quarter = apm_bridge::propagateBodyRates(level, tf2::Vector3(0, 0, M_PI_2), 0.5);
        const auto forward = tf2::quatRotate(quarter, tf2::Vector3(1, 0, 0));
        require(std::abs(forward.x() - std::cos(M_PI / 4)) < 1e-9 &&
                std::abs(forward.y() - std::sin(M_PI / 4)) < 1e-9,
                "body-rate propagation produced the wrong rotation angle");
        // RIGHT product = body-frame increment: expected R = R(q) * Rz(omega*dt)
        const tf2::Quaternion rolled(tf2::Vector3(1, 0, 0), 1.1);
        const tf2::Vector3 omega(0.3, -0.7, 0.9);
        const auto propagated = apm_bridge::propagateBodyRates(rolled, omega, 0.2);
        const tf2::Vector3 axis = omega.normalized();
        const tf2::Quaternion step(axis, omega.length() * 0.2);
        const tf2::Quaternion expected = (rolled * step).normalize();
        require(std::abs(propagated.dot(expected)) > 1 - 1e-9,
                "body-rate propagation must right-multiply the increment in the body frame");
        std::cout << "PASS: propagateBodyRates identity, angle and body-frame composition\n";
    }

    void skewAlignedComposition()
    {
        SerialGimbalSimulator simulator;
        Capture capture;
        auto node = std::make_shared<rclcpp::Node>("gimbal_skew_test");
        auto config = xfrobot::GimbalConfig::defaultsFor(xfrobot::GimbalModel::C20S);
        config.pitch.min_deg = -120;
        config.pitch.max_deg = 120;
        xfrobot::GimbalControl gimbal(*node, simulator.pty.port, config,
            [&](auto msg) { capture.receive(std::move(msg)); });
        gimbal.setMode(apm_bridge::GimbalMode::AIM);
        gimbal.start();
        auto imu = vehicle(0);                              // level attitude
        imu.angular_velocity.z = 90.0 * M_PI / 180.0;       // yawing right at 90 deg/s
        const auto drive = [&](int milliseconds, bool update) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
            while (std::chrono::steady_clock::now() < end)
            {
                if (update)
                    gimbal.updateVehicleState(imu, 9.80665);
                simulator.service();
                rclcpp::spin_some(node);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        };
        // Continuous updates keep the attitude/encoder skew under the direct-compose
        // threshold: the published pose must stay at the vehicle attitude (yaw ~ 0).
        drive(150, true);
        require(capture.count() > 0, "skew test gimbal did not publish");
        tf2::Quaternion q;
        double roll, pitch, yaw;
        tf2::fromMsg(capture.last().orientation, q);
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        require(std::abs(yaw) < 1e-3, "negligible skew must compose directly (no propagation)");
        // Stop the attitude stream for ~60 ms: composition must forward-propagate the
        // attitude with the same-message gyro, so the published yaw advances by omega*skew
        // (90 deg/s * ~60 ms = ~5.4 deg). Without propagation it would stay at 0.
        drive(60, false);
        tf2::fromMsg(capture.last().orientation, q);
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        require(yaw > 3.0 * M_PI / 180.0 && yaw < 8.0 * M_PI / 180.0,
                "encoder-epoch pose must reflect gyro forward propagation over the skew");
        // Skew past the hard cap invalidates the pose instead of misreporting it
        // (tightened from the old 200 ms UAV_DATA_TIMEOUT gate).
        drive(80, false);
        require(!gimbal.getOrientationFLU(),
                "camera pose must drop once FC attitude is older than the skew cap");
        drive(80, true);
        require(gimbal.getOrientationFLU() != nullptr, "camera pose did not recover with fresh attitude");
        // Non-finite body rates cannot cover the skew: the pose must drop rather than
        // compose un-propagated epochs.
        imu.angular_velocity.z = std::numeric_limits<double>::quiet_NaN();
        gimbal.updateVehicleState(imu, 9.80665);
        drive(12, false);   // past the direct threshold with invalid rates
        require(!gimbal.getOrientationFLU(),
                "camera pose must drop when FC rates are unavailable to cover the skew");
        gimbal.stop();
        std::cout << "PASS: skew-aligned composition (direct, propagated, capped, invalid rates)\n";
    }

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        // The guidance node's rate command through the executors: its own process (wall-clock
        // closed loops; boresightElevation() below is sensitive to what precedes it).
        if (argc > 1 && std::string(argv[1]) == "--external-command")
        {
            externalCommandLoops();
            rclcpp::shutdown();
            return 0;
        }
#ifdef APM_BRIDGE_AIRSIM
        if (argc > 1 && std::string(argv[1]) == "--airsim-live")
        {
            liveAirsimPose();
            rclcpp::shutdown();
            return 0;
        }
        if (argc > 1 && std::string(argv[1]) == "--world-orientations")
        {
            airsimWorldOrientations();
            rclcpp::shutdown();
            return 0;
        }
#endif
        factoryDisabledAndErrors();
        aimAndMissionLimits();
        strapdownBackend();
        jointKinematics();
        mountRotation();
        bodyRatePropagation();
        skewAlignedComposition();
        for (const auto model : {xfrobot::GimbalModel::C20S, xfrobot::GimbalModel::C40D, xfrobot::GimbalModel::C200T})
            hardwarePose(model);
        hardwareBackend();
        homeOnConnect();
        serialAngleTransitions();
        serialReconnect();
#ifdef APM_BRIDGE_AIRSIM
        airsimTransitionRates();
#endif
        // boresightElevation 放在 airsimTransitionRates 之后: 该测试对前置墙钟
        // 占用边际敏感 (基线 6/6 过, 前面多一个纯数学测试后 ~40% 间歇失败),
        // 保持敏感测试的前置时序与提交基线一致。
        boresightElevation();
        airsimBackend();
        // 2026-12-14 新增的三个串口闭环 (共约 30 s) 放在最后: airsimTransitionRates 对它前面的
        // 墙钟占用敏感 (见上), 不去改变它的前置时序; 这三个各自建 PTY, 不依赖顺序。
        missionPitchWindow();
        aimAngleWrap();
        horizonTravelLimit();
        rclcpp::shutdown();
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
}
