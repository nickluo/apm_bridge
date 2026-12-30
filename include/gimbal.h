#pragma once

#include <string>
#include <array>
#include <cstdint>
#include <functional>
#include <thread>
#include <mutex>
#include <atomic>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "serial/serial.h"
#include "ema_filter.h"
#include "gimbal_interface.h"
#include "gimbal_kinematics.h"


namespace xfrobot
{

// ======================================================================
// 协议定义 (来自 云台私有协议-XF(A5)V1.0.4.pdf P2, P6)
// ======================================================================

// 使用 1 字节对齐
#pragma pack(push, 1)

/**
 * @brief 上位机发送给云台的数据包 (GCU -> GBC)
 * @note 总长度: 40 字节
 */
typedef struct
{
    uint8_t sync[2]; // 0xA9 0x5B

    struct
    {
        uint8_t trig : 3; // 命令触发计数
        uint8_t value : 5; // 命令码
    } cmd;

    struct
    {
        uint8_t : 3;
        int8_t fl_sens : 5; // FPV 跟随灵敏度
    } aux;

    struct
    {
        uint8_t : 3;
        uint8_t go_zero : 1; // 回中触发
        uint8_t wk_mode : 2; // 工作模式 (0-跟随, 1-锁定, 2-FPV)
        uint8_t op_type : 2; // 控制模式 (0-角度, 1-比例角速度, 2-真实角速度)
        int16_t op_value;    // 云台控制量 (单位 0.01deg 或 0.1deg/s)
    } gbc[3];   // 0-滚转, 1-俯仰, 2-偏航

    struct
    {
        uint8_t : 7;
        uint8_t valid : 1;    // 载机惯导数据有效标志 (0-无效, 1-有效)
        int16_t angle[3]; // 载机姿态角 (0.01deg) [滚转, 俯仰, 偏航]
        int16_t accel[3]; // 载机加速度 (0.01m/s2) [北, 东, 天]
    } uav;

    struct
    {
        uint32_t vert_fov1x : 7; // 相机 1x 倍率的垂直视场角 (1deg)
        uint32_t zoom_value : 24; // 相机倍率 (0.001x)
        uint32_t reserved : 1;
        float target_angle[2]; // 目标偏离画面中心的角度 (1deg) [水平右正, 垂直下正] (V1.0.4 注释17, 命令5/6 的控制量)
    } cam;

    uint8_t crc[2]; // CRC16 (大端序)
} Gcu2GbcPkt_t;

/**
 * @brief 云台返回给上位机的数据包 (GBC -> GCU)
 * @note 总长度: 26 字节
 */
typedef struct
{
    uint8_t sync[2]; // 0xB5 0x9A
    uint8_t fw_ver;  // 固件版本号
    uint8_t hw_err;  // 硬件故障

    uint8_t inv_flag : 1; // 吊装(0)/立装(1)标志
    uint8_t gbc_stat : 3; // 云台状态 (1-初始化, 2-停止, 3-保护, 4-手动控制, 5-指点平移)
    uint8_t tca_flag : 1; // 温控就绪标志 (0-未就绪, 1-已就绪)
    uint8_t : 3;

    struct
    {
        uint8_t stat : 3;  // 命令执行状态 (0-执行中, 1-成功, 2-失败)
        uint8_t value : 5; // 命令码回报
    } cmd;

    // 轴序/符号的坐标系依据见 doc/gimbal_protocol_verified.md §3.1 (2026-11-08 修订):
    // 载机系 = FRD (X前Y右Z下); 相机系 = LFD (X左Y前Z下, 与载机系差 90° 偏航)。
    int16_t cam_rate[3];  // 相机体轴角速度 (0.1deg/s) [俯仰, 滚转, 偏航]。
                          // 轴序 = 相机 LFD 系 [X,Y,Z]; 各通道正方向 = 绕对应
                          // LFD 轴右手正转 (低头/右滚/右转为正)
    int16_t cam_angle[3]; // 相机姿态角 (0.01deg) [滚转, 俯仰, 偏航]。
                          // 轴序 = 载机 FRD 系 [X,Y,Z]; 由 LFD 欧拉角按附录2 转换
                          // (cam_angle = [+θ, -φ, +ψ], 右滚/抬头/右转为正),
                          // 欧拉序 Z→Y→X = Yaw→Roll→Pitch (ZXY, 非 ZYX!)
    int16_t mtr_angle[3]; // 相机相对角 (0.01deg) [俯仰, 滚转, 偏航]。
                          // 轴序 = 相机 LFD 系 [X,Y,Z] (同 cam_rate); 俯仰低头正
                          // (实测); 滚转/偏航按 LFD 右手模型预测右滚/右转正
                          // (C40D/C200T 待验)
    uint8_t crc[2];       // CRC16 (大端序)
} Gbc2GcuPkt_t;

// 恢复默认对齐
#pragma pack(pop)

// ======================================================================
// 云台机型 (协议相同, 区别在轴数)
// ======================================================================

/**
 * @brief 支持的云台机型
 *        C-20S: 单轴 (仅俯仰)
 *        C-40D: 卧式两轴 (俯仰 + 滚转)
 *        C-200T: 三轴 (滚转 + 俯仰 + 偏航)
 */
enum class GimbalModel { C20S, C40D, C200T };

/**
 * @brief 机型名解析 ("C-20S"/"C20S"/"c20s" 等大小写与连字符不敏感)
 * @throw std::invalid_argument 未知的机型名
 */
GimbalModel gimbalModelFromString(const std::string &name);

/**
 * @brief 单轴配置
 */
struct GimbalAxisConfig
{
    bool present = true;  // 该轴是否存在电机
    float min_deg = 0.0f; // 机械行程下限 (deg)
    float max_deg = 0.0f; // 机械行程上限 (deg)

    double constrainDegrees(double angle) const;
};

/**
 * @brief 云台整体配置
 */
struct GimbalConfig
{
    GimbalModel model = GimbalModel::C200T;
    GimbalAxisConfig roll;
    GimbalAxisConfig pitch;
    GimbalAxisConfig yaw;

    // 控制增益 (沿用原硬编码的现场调参数值, 仅 C-40D/C-200T 使用)
    float pitch_roll_speed_scale = 12.0f; // 俯仰/滚转速度控制比例系数
    float yaw_speed_scale = 10.0f;        // 偏航速度控制比例系数
    // tracking.max_rate_dps 是统一每轴命令速度上限 (deg/s): MISSION 跟踪、
    // HORIZON 回平及 AIM/HORIZON 角度轨迹共用 (合并了原 max_angle_speed 参数)。
    apm_bridge::GimbalTrackingConfig tracking;

    // AIM: camera +X aims toward body FLU +Z. 相对机身俯仰期望为
    // -90 + pitch_aim (deg, ROS FLU 域: X 轴向 +Z 旋转为负, 向上 = -90°;
    // 正值 pitch_aim 使瞄准线自 +Z 向机身鼻端回摆)。这是**相机相对机身的俯仰**, 与
    // 安装方式无关; 机械行程在关节域, 经 mount 换算后钳制 (aimTargetDegrees)。
    float pitch_aim_deg = 0.0f;
    // MISSION 相对机身俯仰窗口 (deg, 基准同 pitch_aim: ROS FLU +Z(向上) = -90°):
    // 跟踪时**相机相对机身的 FLU 俯仰** (绕机身 Y 轴, 过天顶连续) 限制在
    // [-90+pitch_mission_min, -90+pitch_mission_max]。它是相机指向的约束, 不随安装方式
    // 改变含义; 换算到关节域见 missionJointMin/MaxDeg。
    // 默认 ±1000 = 不额外限制 (退化为机械行程); 窗口须与机械行程相交。
    float pitch_mission_min_deg = -1000.0f;
    float pitch_mission_max_deg = 1000.0f;
    // MISSION 窗口换算到俯仰关节域 (抬头正, 编码器域) 并与机械行程取交:
    // [pitchJointForRosPitch(-90+max), pitchJointForRosPitch(-90+min)] ∩
    // [pitch.min_deg, pitch.max_deg]。恒等安装即 [90-max, 90-min]; 立装 (关节零位
    // 光轴朝天) 整体平移 -90°。真机 updateMissionControl 的限位门与 AirSim 的关节域
    // 门控共用。默认 ±1000 (不设窗口) 时退化为机械行程本身。
    double missionJointMinDeg() const;
    double missionJointMaxDeg() const;
    // 安装换算 (单俯仰轴): mountBoresightElevationDeg() = 关节零位时光轴在机体 X-Z
    // 平面内高出机头的仰角 (恒等安装 0°, 真机立装 +90°)。俯仰轴沿机体 Y 时, 光轴高出
    // 机头的仰角 = 俯仰关节角 + 该值, 所以 "相机相对机身的 FLU 俯仰" 与关节角只差一个
    // 由安装决定的常数 (2026-12-14 真机台架: 立装下窗口未平移, 目标在画面下方的修正
    // 全被门控置零)。
    double mountBoresightElevationDeg() const;
    double boresightElevationDeg(double pitch_joint_deg) const;  // 关节角 -> 光轴高出机头的仰角
    double pitchJointForRosPitch(double ros_pitch_deg) const;     // ROS FLU 相对俯仰 -> 关节角
    // AIM 速率跟随环: 位置增益 (1/s), 与机身俯仰速率前馈 (增益 1) 配合,
    // 目标角误差 → LOCK+真实角速度指令。台架实测滞后 ~0.05s (角度环方案 ~0.15s)。
    float aim_follow_gain = 8.0f;

    // HORIZON alone holds this angle above horizontal; MISSION centers LOS at zero.
    // Positive values retain the vendor nose-up convention.
    // HORIZON is limited by the MECHANICAL TRAVEL only (pitch_travel_min/max, joint domain;
    // 2026-12-14): on the C20S the setpoint is clamped to the pitch the joint can reach for the
    // current nose elevation and mount, and at a stop the camera holds instead of pushing.
    // C-20S HORIZON uses the built-in angle loop:
    // 云台 IMU 滚转角 |cam_angle[0]| > roll_hold_enter 时 (俯仰轴相对水平面的倾角过
    // 门限: 平飞时相当于载机坡度约 enter..180-exit 度, 单轴无法维持水平且可能触发
    // 倾角保护): 切换锁定+真实角速度控制, op_value=0 锁定当前俯仰角;
    // |滚转| < roll_hold_exit 后恢复角度控制 (可将 exit 设小于 enter 构成迟滞)。
    // cam_angle[0] 是俯仰轴 (相机 X) 的倾角, 接近倒飞时回落 —— 台架只实测到 ±31° 和
    // 底座水平的过顶读数, 倒飞附近未实测 (2026-12-14); 仿真后端按同一量实现。
    float pitch_hold_deg = 0.0f;
    float roll_hold_enter_deg = 75.0f;
    float roll_hold_exit_deg = 75.0f;

    // V1.0.4 载机惯导数据融合。协议要求提供不准确的载机数据时必须置 valid=0，
    // 因此默认关闭，实机验证符号约定后再开启。
    bool send_uav_data = false;

    // 云台基座安装旋转 (参数 gimbal.mount_rotation 行主序 3x3, 默认单位阵):
    // camera_to_body = mount * (关节链)。矩阵作用在 ROS FLU 机体 (base_link) 上: 三列依次
    // 是关节零位时相机 X (光轴)、Y (图像左)、Z (图像上) 在机体里的方向 (恒等安装:
    // 光轴朝机头、图像上朝机身上方)。只用于关节域量与相机姿态之间的换算: 位姿融合、
    // AirSim 运动学、pitch_aim 与 MISSION 窗口的关节域边界。AIM/HORIZON 的伺服目标本身
    // (cam_angle 绝对俯仰域) 与机械行程门控 (编码器域) 不做换算 (2026-11-13 实测教训:
    // 对伺服目标硬乘 mount 会把相机推过顶顶住行程门)。
    // 当前真机立装值见 YAML (关节零位光轴沿机体 +Z 朝天, 三轮台架定案)。
    tf2::Quaternion mount{0.0, 0.0, 0.0, 1.0};

    // 启动回中 (机械零点): 首次连接成功后以 FPV+角度 op=0 (编码器零点, 台架实测
    // mtr=-op 精确驱动, fl_sens=15) 主动把各轴编码器拉回机械零点; 各轴编码器进入
    // home_tolerance_deg 容差 (或 home_timeout_s 超时放行) 后才算 homed, 此前不
    // 接受模式控制律。go_zero 回中位在真机 C20S (fw38) 上无任何作用 (不回中、
    // 不干扰命令), 边沿以 ~100ms 脉冲发送仅为其它机型兼容保留。每个对象生命周期
    // 只回中一次 (重连不重复)。C++ 默认 false 保持 harness/工具语义; ROS 参数
    // gimbal.home_on_connect 默认 true (节点启动先回零再 AIM)。
    bool home_on_connect = false;
    float home_timeout_s = 10.0f;     // 回中完成判定超时 (s)
    float home_tolerance_deg = 2.0f;  // 各轴编码器近零容差 (deg)

    /**
     * @brief 按机型生成默认配置
     * @note 行程限位手册正文未给数值 (在图纸)，默认沿用三轴机的现场调参数值，
     *       可通过 ROS 参数按机型覆盖。飞行前务必按图纸实测确认。
     */
    static GimbalConfig defaultsFor(GimbalModel model);

    /**
     * @brief 从 ROS 参数读取配置 (两段式: 先读 gimbal.model，再按机型默认值声明其余参数)
     *
     * 参数: gimbal.model ("C200T"|"C40D"|"C20S")，
     *       gimbal.roll_travel_min/roll_travel_max, gimbal.pitch_travel_min/pitch_travel_max,
     *       gimbal.yaw_travel_min/yaw_travel_max (deg, 机械行程/编码器域),
     *       gimbal.pitch_roll_speed_scale, gimbal.yaw_speed_scale,
     *       gimbal.send_uav_data,
     *       gimbal.pitch_aim, gimbal.aim_follow_gain, gimbal.pitch_hold, gimbal.roll_hold_enter, gimbal.roll_hold_exit,
     *       gimbal.tracking_gain/tracking_rate_feedforward/tracking_max_rate/tracking_max_accel,
     *       gimbal.tracking_filter_tau/los_timeout
     *       (tracking_max_rate 是所有模式的统一每轴角速度上限, 原 max_angle_speed 已并入)
     */
    static GimbalConfig fromParameters(rclcpp::Node &node);
    std::array<double, 3> aimTargetDegrees() const;
    // relative: 机身系下的期望相机姿态。各轴钳制到机械行程 (关节域, 经 mount 换算);
    // MISSION 窗口不在这里钳制 (AirSim 后端用关节域速率门控, 与真机同语义)。
    tf2::Quaternion constrainMissionOrientation(const tf2::Quaternion &relative) const;
};

/**
 * @brief 云台状态快照 (来自 GBC 返回包)
 */
struct GimbalStatus
{
    uint8_t fw_ver = 0;    // 固件版本号
    uint8_t hw_err = 0;    // 硬件故障 (非 0 需返厂)
    uint8_t gbc_stat = 0;  // 云台状态 (0-未定义, 1-初始化, 2-停止, 3-保护, 4-手动控制, 5-指点平移)
    uint8_t cmd_stat = 0;  // 命令执行状态 (0-执行中, 1-成功, 2-失败)
    uint8_t cmd_value = 0; // 命令码回报
    bool tca_ready = false; // 温控就绪 (陀螺仪校准前提)
    bool inv_flag = false;  // 吊装(false)/立装(true)
    bool rx_ok = false;     // 是否收到过有效返回包
};

class GimbalControl : public apm_bridge::Gimbal
{
public:
    /**
     * @brief 构造函数 (按 C-200T 三轴默认配置，兼容旧调用)
     * @param port 串口端口号 (例如 "/dev/ttyUSB0" 或 "COM1")
     */
    explicit GimbalControl(const std::string &port);
    /**
     * @brief 构造函数
     * @param port 串口端口号
     * @param cfg 云台机型配置
     */
    GimbalControl(const std::string &port, const GimbalConfig &cfg);
    GimbalControl(rclcpp::Node &node, const std::string &port, const GimbalConfig &cfg, Callback callback);
    ~GimbalControl() override;

    void run();
    void start() override;
    void stop() override;
    void updateVehicleState(const sensor_msgs::msg::Imu &imu, double gravity) override;
    void setMode(apm_bridge::GimbalMode mode) override;
    void updateTargetLos(const apm_bridge::TargetLos &target) override;
    void updateRateCommand(const apm_bridge::GimbalRateCommand &command) override;

    bool is_running() const;
    // home_on_connect 首次连接回中完成前为 false (期间锁定+零速)。
    bool homed() const override { return homing_done.load(); }

    // Heading-relative camera FLU orientation; requires fresh vehicle attitude.
    sensor_msgs::msg::Imu::UniquePtr getOrientationFLU();

    // -------------------- 状态 --------------------

    using StatusCallback = std::function<void(const GimbalStatus &)>;
    /**
     * @brief 注册状态回调 (在云台工作线程中触发，仅在状态变化时调用)
     */
    void setStatusCallback(StatusCallback cb);
    /**
     * @brief 获取最近一次状态快照
     */
    GimbalStatus getStatus();

    // -------------------- 命令 (V1.0.4) --------------------

    /**
     * @brief 发送一次性命令 (在工作线程中发出一包)
     * @param cmd 命令码: 1-陀螺仪校准, 2-启动云台, 3-停止云台
     * @return false 参数不合法，或陀螺仪校准时温控未就绪
     */
    bool sendCommand(uint8_t cmd);

    /**
     * @brief 请求逐轴回中 (协议注释5: go_zero 位变化触发回中，每次调用翻转一次)
     * @param axis_mask bit0-滚转, bit1-俯仰, bit2-偏航 (不存在的轴自动忽略)
     */
    void requestGoZero(uint8_t axis_mask);

    /**
     * @brief 指点平移 (命令5): 使目标点移向画面中心，一次性
     * @param horiz_deg 目标水平偏移角度 (右为正, deg)
     * @param vert_deg 目标垂直偏移角度 (下为正, deg)
     */
    void sendPointShift(float horiz_deg, float vert_deg);

    /**
     * @brief 云台内置目标跟踪 (命令6, V1.0.4 开放): 持续以目标偏离画面中心的
     *        角度驱动云台内置控制算法
     * @param enable 关闭后恢复手动控制 (命令4)
     * @param horiz_deg 目标水平偏移角度 (右为正, deg)
     * @param vert_deg 目标垂直偏移角度 (下为正, deg)
     */
    void setTargetTracking(bool enable, float horiz_deg, float vert_deg);

    /**
     * @brief 更新载机惯导数据 (uav 融合入口，仅 cfg.send_uav_data 为真时打包发送)
     * @param valid 数据有效标志 (无效/过期时云台包中 valid 置 0)
     * @param angle_cdeg 载机姿态角 (0.01deg) [滚转, 俯仰, 偏航]
     * @param accel_cms2 载机加速度 (0.01m/s2) [北, 东, 天]
     */
    void setUavData(bool valid, const int16_t angle_cdeg[3], const int16_t accel_cms2[3]);

private:
    rclcpp::Node *node = nullptr;
    Callback orientation_callback;
    rclcpp::TimerBase::SharedPtr orientation_timer;
    double vehicle_heading = 0.0;
    tf2::Quaternion vehicle_orientation{0, 0, 0, 1};
    std::chrono::steady_clock::time_point vehicle_stamp{};
    // 同帧 FC 体轴角速度 (rad/s, FLU)：合成相机姿态时把 vehicle_orientation 前推到
    // 编码器采样时戳用（见 COMPOSE_SKEW_* 门控）。非有限输入置 valid=false。
    tf2::Vector3 vehicle_rates{0, 0, 0};
    bool vehicle_rates_valid = false;
    tf2::Quaternion camera_orientation{0, 0, 0, 1};
    double camera_heading = 0.0;
    bool camera_pose_valid = false;
    std::string port_name;
    serial::Serial serial_port;
    bool is_open;
    std::atomic_bool running;
    std::atomic_bool homing_done; // home_on_connect 回中完成标志 (未启用则构造即 true)
    GimbalConfig cfg;
    std::array<double, 3> aim_target_degrees;
    apm_bridge::GimbalTrackingController tracking_controller;
    bool external_command_active = false; // MISSION 的速率来自导引节点的指令 (仅工作线程读写)
    apm_bridge::GimbalAngleTrajectory angle_trajectory;
    bool angle_trajectory_ready = false;
    std::array<bool, 3> angle_axes{};
    std::atomic<apm_bridge::GimbalMode> mode{apm_bridge::GimbalMode::HORIZON};
    apm_bridge::GimbalMode control_mode = apm_bridge::GimbalMode::HORIZON;
    double body_elevation_deg = 0;    // 载机抬头角缓存 (deg, 抬头正; FC 姿态过期时冻结): AIM 跟随项
                                      // 与 C-20S HORIZON 的行程可达范围共用
    double vehicle_pitch_rate_up = 0; // 载机抬头角速率 (deg/s, AIM 前馈)
    // 刷新载机抬头角缓存并返回它: FC 姿态新鲜时更新, 近垂直 (>= 85°) 与数据过期时冻结。
    double refreshBodyElevation(std::chrono::steady_clock::time_point now);
    // AIM / HORIZON 的转向选择: cam_angle 在 ±180° 回绕, 而伺服比较的是它。cam 与俯仰
    // 关节只差一个常数 (mountBoresightElevationDeg + 机身仰角), 所以 cam 域的差就是关节
    // 域的差: 两个候选 (差本身, 以及绕另一侧的那个) 里取既落在机械行程内、转向又短的
    // 那个; 都不在行程内时保留原差 (行程门照常处理)。
    double turnToward(double error, double pitch_joint_deg) const;
    std::chrono::steady_clock::time_point control_stamp{};
    std::chrono::steady_clock::time_point feedback_stamp{};
    rclcpp::Time orientation_stamp{0, 0, RCL_ROS_TIME};
    uint8_t ctrl_wk_mode = 1;

    // 发送相关
    uint8_t cmd_trig_counter;
    // 当前控制量 (仅工作线程读写), gbc 槽位顺序 [0-滚转, 1-俯仰, 2-偏航]。
    // op_type: 0-角度(0.01deg) 2-真实角速度(0.1deg/s), 已按单位编码进 op_value
    uint8_t ctrl_op_type[3];
    int16_t ctrl_op_value[3];
    bool roll_hold_active = false; // C-20S: 大滚转角速度保持模式标志

    // 命令槽 (外部线程写, 工作线程消费; 维持串口单写者纪律)
    std::mutex cmd_mtx;
    int8_t pending_cmd = -1;           // 待发一次性命令 (命令码, -1 无)
    float pending_target[2] = {0, 0};  // 命令5 的目标偏移 (deg) [水平, 垂直]
    bool tracking_on = false;          // 命令6 目标跟踪使能
    float track_target[2] = {0, 0};    // 命令6 的目标偏移 (deg) [水平, 垂直]
    uint8_t go_zero_bits = 0;          // 各轴 go_zero 位 (bit0-滚转 bit1-俯仰 bit2-偏航)，变化触发回中
    StatusCallback status_cb;          // 状态回调

    // 载机惯导数据缓存
    bool uav_valid = false;
    int16_t uav_angle[3] = {0, 0, 0};
    int16_t uav_accel[3] = {0, 0, 0};
    std::chrono::steady_clock::time_point uav_stamp;

    // 接收状态机
    enum RxState { SYNC1, SYNC2, PAYLOAD };
    RxState rx_state = SYNC1;
    uint8_t rx_buffer[sizeof(Gbc2GcuPkt_t)];
    size_t rx_index = 0;

    Gbc2GcuPkt_t last_response;

    std::mutex mtx;
    GimbalStatus last_status;

    std::thread work_thread;

    apm_bridge::EMAFilter<float, 3> ema_filter {5};

    /**
     * @brief 打开并配置串口
     * @return true 成功, false 失败
     */
    bool open();
    /**
     * @brief 关闭串口
     */
    void close();

    void start_stop(bool start);

    /**
     * @brief 工作线程的主发送路径: 按命令槽/跟踪状态/当前控制速度打包发送
     */
    void sendControlPacket();
    void updateMissionControl(double dt);
    void smoothAngleCommands(double dt, bool fresh_feedback);
    sensor_msgs::msg::Imu::UniquePtr makeOrientationFLU(bool world_frame);

    /**
     * @brief 尝试读取并解析一个云台返回包
     * @return true 如果成功解析一个包, false 如果超时或数据错误
     */
    bool readPacket();

    /**
     * @brief 由 last_response 更新状态快照，变化时触发回调 (工作线程)
     */
    void updateStatus();
};

} // namespace xfrobot
