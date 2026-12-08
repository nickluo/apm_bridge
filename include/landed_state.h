#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>

namespace apm_bridge
{

/// 落地状态, 取值与 mavros_msgs/msg/ExtendedState.landed_state 一致。
enum class LandedState : uint8_t
{
    Undefined = 0,
    OnGround = 1,
    InAir = 2
};

inline const char *landedStateName(LandedState state)
{
    switch (state)
    {
    case LandedState::OnGround:
        return "ON_GROUND";
    case LandedState::InAir:
        return "IN_AIR";
    default:
        return "UNDEFINED";
    }
}

/// 气压高度 → 落地状态 (ON_GROUND / IN_AIR)。
///
/// 状态机与原实现相同: 高度 <= landing_altitude 且 |垂直速度| <= 0.35 m/s 为地面候选; 高度 >=
/// airborne_altitude 且 (在爬升 >= 0.05 m/s, 或高出 airborne_altitude + 0.2 m) 为空中候选
/// (已是 IN_AIR 时不再重复判起飞); 候选须持续 takeoff_confirm_time / landing_confirm_time 才
/// 改变状态; 未解锁一律 ON_GROUND。地面参考沿用仿真路径原来的定义: 未解锁期间逐帧取当前滤波高度,
/// 解锁后冻结 (真机原先没有参考, 见下)。
/// 改的是两个输入量的噪声 (2026-12-08: 仿真里解锁后停在发射架上约 5% 的架次被判成 IN_AIR,
/// 拦截节点因此不助推):
///   - 高度低通: altitude_ema_window 个中频帧的 EMA (α = 2/(N+1), 与 ThrottleShaper 相同的窗口
///     参数化; < 2 = 不滤波)。仿真气压高度每个环境帧 (20 Hz) 独立噪声 σ ≈ 0.23 m, 原来的 20 帧
///     EMA 只把它减半, 门限 0.10 m 就落在噪声里; 地面参考取的是其中一帧, 误差同量级。
///     载具不处于已知已解锁状态时, 相邻两帧原始高度相差超过 kStepReseedM (仿真复位 / 重新摆放 /
///     启动时读数从 0 m 跳到地图海拔), 滤波器直接跟上: 否则阶跃后约一个时间常数内解锁, 滤波器
///     剩余的滞后会被冻结成"相对高度"。
///   - 垂直速度: vertical_speed_window 秒窗口上的差分 (0 = 相邻两帧差分, 即原实现)。相邻两帧
///     差分把单帧噪声除以约 10 ms: 仿真里 σ ≈ 2 m/s, 落地条件 |v| <= 0.35 m/s 持续 1 s 几乎
///     不可能满足, IN_AIR 一旦置上就保持到上锁。
/// reference_required (仿真): 没见过"未解锁"的帧之前不判定 (UNDEFINED) —— 仿真的气压高度是
/// 绝对海拔。reference_from_disarmed (真机): 高度取"相对解锁前最后一帧的高度", 不再依赖飞控自己
/// 的气压零点 (上电校准处); 还没有参考时 (桥在解锁之后才启动) 退回飞控零点, 即原行为。
/// 参考在每个未解锁帧重新取, 不分载具在哪里: “在地面”指“飞控上一次上锁时所在处”, 空中上锁再解锁后
/// 状态会停在 ON_GROUND —— 空中上锁不是落地。
///
/// 非线程安全: 只在链路读取线程调用 (handleMedium 与 handleSlow 在同一线程按帧序执行)。
class LandedStateDetector
{
public:
    struct Parameters
    {
        double airborne_altitude = 0.5;       // m, 相对地面参考
        double landing_altitude = 0.2;        // m, 相对地面参考
        double takeoff_confirm_time = 0.5;    // s
        double landing_confirm_time = 1.0;    // s
        int altitude_ema_window = 1;          // 中频帧数, α = 2/(N+1); < 2 = 不滤波
        double vertical_speed_window = 0.0;   // s; 0 = 相邻两帧差分
        bool reference_required = false;      // 仿真: 没有参考时不判定
        bool reference_from_disarmed = false; // 真机: 高度相对解锁前最后一帧
    };

    /// 相邻两帧间隔超过它就不再差分 (与原实现的 dt <= 1.0 s 守卫相同)。
    static constexpr double kMaxGapS = 1.0;
    /// 载具不处于已知已解锁状态时, 相邻两帧原始高度之差超过它按阶跃处理 (见 updateAltitude)。
    /// 一帧内 2 m 即 200 m/s; 仿真气压噪声 σ ≈ 0.23 m, 两帧之差 6σ 才到 2 m, 噪声不会触发。
    static constexpr double kStepReseedM = 2.0;

    /// 参数非法时返回原因, 合法返回空串。
    static std::string validate(const Parameters &p)
    {
        if (!std::isfinite(p.airborne_altitude) || !std::isfinite(p.landing_altitude) ||
            !std::isfinite(p.takeoff_confirm_time) || !std::isfinite(p.landing_confirm_time) ||
            p.airborne_altitude <= 0.0 || p.landing_altitude < 0.0 ||
            p.landing_altitude >= p.airborne_altitude || p.takeoff_confirm_time <= 0.0 ||
            p.landing_confirm_time <= 0.0)
            return "Invalid landed-state detection parameters";
        if (p.altitude_ema_window < 1 || p.altitude_ema_window > 1000000)
            return "landed.altitude_ema_window must be within 1..1000000 (medium-link frames; 1 = no filtering)";
        if (!std::isfinite(p.vertical_speed_window) || p.vertical_speed_window < 0.0 ||
            p.vertical_speed_window > kMaxGapS)
            return "landed.vertical_speed_window must be within 0..1.0 s (0 = difference between consecutive frames)";
        return std::string();
    }

    void configure(const Parameters &p)
    {
        p_ = p;
        // 先转 double 再 +1: int 相加在 window = INT_MAX 时有符号溢出 (同 ThrottleShaper)
        alpha_ = p_.altitude_ema_window >= 2
            ? 2.0 / (static_cast<double>(p_.altitude_ema_window) + 1.0) : 1.0;
        filtered_ = 0.0;
        filter_valid_ = false;
        previous_raw_ = 0.0;
        raw_valid_ = false;
        reference_ = 0.0;
        reference_valid_ = false;
        relative_altitude_ = 0.0;
        relative_valid_ = false;
        vertical_speed_ = 0.0;
        previous_relative_ = 0.0;
        previous_us_ = 0;
        history_.clear();
        state_ = LandedState::Undefined;
        candidate_ = LandedState::Undefined;
        candidate_since_us_ = 0;
    }

    /// 一个中频帧 (约 100 Hz)。altitude_m: 飞控气压高度 (m)。armed_feedback_valid / armed: 桥对
    /// 解锁状态最新的认知 (0x12, 10 Hz, 比飞控的真实解锁最多晚一个慢帧, 这几帧仍计入参考)。
    void updateAltitude(double altitude_m, int64_t host_us, bool armed, bool armed_feedback_valid)
    {
        if (!std::isfinite(altitude_m))
            return; // 非有限高度: 保持上一次的估计
        if (!(armed_feedback_valid && armed) && raw_valid_ &&
            std::abs(altitude_m - previous_raw_) > kStepReseedM)
        {
            // 只在载具不处于"已知已解锁"状态时生效 (含还没收到过解锁状态帧的时候), 且与上一帧原始
            // 样本比较: 没解锁的载具不会动, 一帧内的巨大变化只能是阶跃 (仿真启动时气压读数从 0 m
            // 跳到地图海拔就发生在第一个慢帧之前)。飞行中不适用 —— 仿真气压高度 20 Hz 才更新一次,
            // 40 m/s 时一次就跳 2 m, 爬升时滤波值的滞后更不是阶跃。
            filtered_ = altitude_m;
        }
        else
        {
            filtered_ = filter_valid_ ? alpha_ * altitude_m + (1.0 - alpha_) * filtered_ : altitude_m;
        }
        previous_raw_ = altitude_m;
        raw_valid_ = true;
        filter_valid_ = true;
        if (armed_feedback_valid && !armed)
        {
            // 未解锁: 载具所在处就是地面参考, 跟踪到解锁前的最后一帧为止
            reference_ = filtered_;
            reference_valid_ = true;
        }
        const bool referenced = reference_valid_ && (p_.reference_required || p_.reference_from_disarmed);
        relative_valid_ = referenced || !p_.reference_required;
        if (!relative_valid_)
            return;
        const double relative = referenced ? filtered_ - reference_ : filtered_;
        if (p_.vertical_speed_window > 0.0)
            updateWindowedSpeed(host_us, relative);
        else
        {
            updateFrameToFrameSpeed(relative, host_us);
        }
        relative_altitude_ = relative;
    }

    /// 一次状态判定 (慢帧, 10 Hz)。armed: 飞控解锁状态; now_us: 本机单调时钟。
    LandedState update(bool armed, int64_t now_us)
    {
        if (p_.reference_required && !relative_valid_)
        {
            state_ = LandedState::Undefined;
            candidate_ = LandedState::Undefined;
            candidate_since_us_ = 0;
        }
        else if (!armed)
        {
            state_ = LandedState::OnGround;
            candidate_ = LandedState::OnGround;
            candidate_since_us_ = 0;
        }
        else
        {
            LandedState candidate = LandedState::Undefined;
            if (relative_altitude_ <= p_.landing_altitude && std::abs(vertical_speed_) <= kLandingSpeed)
                candidate = LandedState::OnGround;
            else if (state_ != LandedState::InAir && relative_altitude_ >= p_.airborne_altitude &&
                     (vertical_speed_ >= kClimbSpeed ||
                      relative_altitude_ >= p_.airborne_altitude + kAirborneMargin))
                candidate = LandedState::InAir;

            if (candidate != candidate_)
            {
                candidate_ = candidate;
                candidate_since_us_ = candidate == LandedState::Undefined ? 0 : now_us;
            }
            if (candidate != LandedState::Undefined && candidate_since_us_ != 0)
            {
                const double confirmation_s = candidate == LandedState::InAir
                    ? p_.takeoff_confirm_time : p_.landing_confirm_time;
                if (now_us - candidate_since_us_ >= toUs(confirmation_s))
                    state_ = candidate;
            }
        }
        return state_;
    }

    LandedState state() const { return state_; }
    /// 判定用的高度 (m): 相对地面参考 (见 heightReferenced), 否则是飞控自己的气压高度。
    /// heightValid() 为假 (仿真里还没有参考) 时它还没有意义。
    double relativeAltitude() const { return relative_altitude_; }
    double verticalSpeed() const { return vertical_speed_; }
    bool heightValid() const { return relative_valid_; }
    /// 见过"未解锁"的帧, 因而有一个地面参考 (仿真里没解锁时状态就是 UNDEFINED)。
    bool referenceValid() const { return reference_valid_; }
    /// 高度是否取相对地面参考的值 (仿真总是; 真机由 ground_reference_from_disarmed 决定)。
    bool heightReferenced() const
    {
        return reference_valid_ && (p_.reference_required || p_.reference_from_disarmed);
    }
    /// 窗口差分保留的样本数 (仅供测试检查历史有界)。
    size_t speedHistorySamples() const { return history_.size(); }

    static constexpr double kLandingSpeed = 0.35;   // m/s
    static constexpr double kClimbSpeed = 0.05;     // m/s
    static constexpr double kAirborneMargin = 0.2;  // m

private:
    using Sample = std::pair<int64_t, double>;

    static int64_t toUs(double seconds)
    {
        return static_cast<int64_t>(seconds * 1.0e6);
    }

    /// 原实现: 相邻两帧差分。重复或倒退的时间戳、超过 kMaxGapS 的停顿不更新速度。
    void updateFrameToFrameSpeed(double relative, int64_t host_us)
    {
        if (previous_us_ != 0 && host_us > previous_us_)
        {
            const double dt = static_cast<double>(host_us - previous_us_) * 1.0e-6;
            const double velocity = (relative - previous_relative_) / dt;
            if (std::isfinite(velocity) && dt <= kMaxGapS)
                vertical_speed_ = std::clamp(velocity, -10.0, 10.0);
        }
        previous_relative_ = relative;
        previous_us_ = host_us;
    }

    /// 窗口差分: (现在 − 恰好一个窗口之前) / 窗口; 那一刻的值在相邻两个样本间线性插值。历史不足
    /// 一个窗口时用现有最旧的样本 (预热)。守卫与相邻两帧差分相同: 不跨超过 kMaxGapS 的空档。
    void updateWindowedSpeed(int64_t host_us, double relative)
    {
        // 时间戳不前进或倒退 (本地时钟被改、TelemetryStampGuard 重新基线之后的第一帧): 比它新的样本
        // 属于另一条时间线, 先丢掉, 这一帧起重新预热。
        while (!history_.empty() && history_.back().first >= host_us)
            history_.pop_back();
        history_.emplace_back(host_us, relative);
        const int64_t target = host_us - toUs(p_.vertical_speed_window);
        // front() = 不晚于 target 的最新样本 (历史不足时是现有最旧的样本); 至少留两个样本供插值
        while (history_.size() > 2 && history_[1].first <= target)
            history_.pop_front();
        const Sample &old = history_.front();
        const int64_t elapsed = host_us - old.first;
        if (elapsed <= 0)
            return; // 只有当前这一个样本
        double old_value = old.second;
        int64_t since_us = elapsed; // 历史不足一个窗口: 从现有最旧的样本算起
        if (history_.size() > 1 && old.first < target)
        {
            const Sample &next = history_[1];
            const int64_t span = next.first - old.first; // span > 0: 时间戳在 history_ 内严格递增
            if (span > toUs(kMaxGapS))
                return;           // target 落在一段超过 1 s 的空档里: 这一刻的值无从插值
            const double fraction = static_cast<double>(target - old.first) / static_cast<double>(span);
            old_value += fraction * (next.second - old.second);
            since_us = host_us - target; // 插值到了 target 时刻: 除以恰好一个窗口
        }
        vertical_speed_ = std::clamp(
            (history_.back().second - old_value) * 1.0e6 / static_cast<double>(since_us), -10.0, 10.0);
    }

    Parameters p_;
    double alpha_ = 1.0;      // 1 = 不滤波
    double filtered_ = 0.0;
    bool filter_valid_ = false;
    double previous_raw_ = 0.0; // 上一帧原始高度, 只用于阶跃判定
    bool raw_valid_ = false;
    double reference_ = 0.0;
    bool reference_valid_ = false;
    double relative_altitude_ = 0.0;
    bool relative_valid_ = false;
    double vertical_speed_ = 0.0;
    double previous_relative_ = 0.0; // 仅相邻两帧差分
    int64_t previous_us_ = 0;
    std::deque<Sample> history_;     // 仅窗口差分: (host_us, 相对高度)
    LandedState state_ = LandedState::Undefined;
    LandedState candidate_ = LandedState::Undefined;
    int64_t candidate_since_us_ = 0;
};

} // namespace apm_bridge
