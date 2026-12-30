#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>

namespace apm_bridge
{
    enum class GimbalMode { AIM, MISSION, HORIZON };

    inline const char *gimbalModeName(GimbalMode mode)
    {
        switch (mode)
        {
        case GimbalMode::AIM: return "AIM";
        case GimbalMode::MISSION: return "MISSION";
        case GimbalMode::HORIZON: return "HORIZON";
        }
        throw std::invalid_argument("Invalid gimbal mode");
    }

    struct TargetLos
    {
        bool valid = false;
        double pitch = 0, yaw = 0; // Camera FLU: pitch down, yaw left; rad.
        double pitch_rate = 0, yaw_rate = 0; // Ego-compensated, rad/s.
        double age = 0; // Sample age at reception, seconds.
    };

    // MISSION rates from the guidance node (drone_interceptor), executed in place of this
    // controller's own law while valid and fresh. The limits, the window gate and the protection
    // downstream of the law are the executor's and apply to it unchanged. On both executors the
    // rate is the camera's rotation about the camera's own axes IN THE WORLD, on top of the
    // executor's stabilisation against the body's rotation (the vendor gimbal's lock; the
    // simulator's world-held orientation): the same quantity this controller's own law hands them.
    // While the command is fresh it is the WHOLE law: on a model with a roll or a yaw axis the own
    // law's roll levelling and yaw line-of-sight tracking do not run, and an absent rate on a
    // present axis reads as a commanded 0. The guidance node fills the pitch rate alone, so the
    // command is for the pitch-only C20S.
    struct GimbalRateCommand
    {
        bool valid = false;           // false: the executor runs its own law, as with no command
        std::array<double, 3> rate{}; // rad/s, camera FLU: roll right, pitch down, yaw left.
        double age = 0; // Reception minus the command's own stamp, seconds.
    };

    struct GimbalTrackingConfig
    {
        double gain = 2.0;
        double rate_feedforward = 1.0;
        double max_rate_dps = 30.0;
        double max_accel_dps2 = 90.0;
        double filter_tau = 0.15;
        double los_timeout = 0.3;
        // MISSION executes the guidance node's rate command when one is fresh; off, every gimbal
        // runs this controller's own law (the C++ and the ROS default alike; the vehicle's and the
        // simulator's profiles turn it on).
        bool external_command = false;
        double command_timeout = 0.1;

        void validate() const
        {
            if (!std::isfinite(gain) || gain <= 0 ||
                !std::isfinite(rate_feedforward) || rate_feedforward < 0 ||
                !std::isfinite(max_rate_dps) || max_rate_dps <= 0 || max_rate_dps > 1500 ||
                !std::isfinite(max_accel_dps2) || max_accel_dps2 <= 0 ||
                !std::isfinite(filter_tau) || filter_tau <= 0 ||
                !std::isfinite(los_timeout) || los_timeout <= 0 ||
                !std::isfinite(command_timeout) || command_timeout <= 0)
                throw std::invalid_argument("Invalid gimbal tracking gain, rate, acceleration, filter or timeout");
        }
    };

    class GimbalAngleTrajectory
    {
    public:
        explicit GimbalAngleTrajectory(const GimbalTrackingConfig &config) : cfg_(config) { cfg_.validate(); }

        void reset(const std::array<double, 3> &degrees, const std::array<double, 3> &rates = {})
        {
            position_ = degrees;
            for (size_t i = 0; i < rate_.size(); ++i)
                rate_[i] = std::clamp(rates[i], -cfg_.max_rate_dps, cfg_.max_rate_dps);
        }

        std::array<double, 3> step(const std::array<double, 3> &target, double dt,
                                   const std::array<bool, 3> &axes)
        {
            if (!std::isfinite(dt) || dt <= 0)
                throw std::invalid_argument("Invalid gimbal angle trajectory step");
            for (size_t i = 0; i < position_.size(); ++i)
            {
                if (!axes[i])
                {
                    position_[i] = rate_[i] = 0;
                    continue;
                }
                const double error = target[i] - position_[i];
                const double brake_step = cfg_.max_accel_dps2 * dt;
                const double braking = std::sqrt(brake_step * brake_step +
                    2 * cfg_.max_accel_dps2 * std::abs(error)) - brake_step;
                const double desired = std::copysign(std::min({cfg_.max_rate_dps, braking, 8 * std::abs(error)}), error);
                const double previous = rate_[i];
                rate_[i] += std::clamp(desired - rate_[i], -cfg_.max_accel_dps2 * dt, cfg_.max_accel_dps2 * dt);
                position_[i] += (previous + rate_[i]) * .5 * dt;
            }
            return position_;
        }

        void constrain(size_t axis, double lower, double upper)
        {
            if (lower >= upper)
                return;
            position_[axis] = std::clamp(position_[axis], lower, upper);
            if ((position_[axis] <= lower && rate_[axis] < 0) ||
                (position_[axis] >= upper && rate_[axis] > 0))
                rate_[axis] = 0; // Mechanical stops override acceleration continuity.
        }

        const std::array<double, 3> &rates() const { return rate_; }
        const std::array<double, 3> &positions() const { return position_; }

    private:
        GimbalTrackingConfig cfg_;
        std::array<double, 3> position_{};
        std::array<double, 3> rate_{};
    };

    class GimbalTrackingController
    {
    public:
        using Clock = std::chrono::steady_clock;
        explicit GimbalTrackingController(const GimbalTrackingConfig &config) : cfg_(config)
        {
            cfg_.validate();
        }

        void update(const TargetLos &target, Clock::time_point now = Clock::now())
        {
            if (!std::isfinite(target.pitch) || !std::isfinite(target.yaw) ||
                !std::isfinite(target.pitch_rate) || !std::isfinite(target.yaw_rate) ||
                !std::isfinite(target.age) || target.age < 0)
                throw std::invalid_argument("Non-finite target LOS");
            if (target.valid && (std::abs(target.pitch) >= M_PI_2 - 1e-6 ||
                                 std::abs(target.yaw) >= M_PI_2 - 1e-6))
                throw std::invalid_argument("Target LOS must be inside the forward camera hemisphere");
            std::lock_guard<std::mutex> lock(mutex_);
            target_ = target;
            stamp_ = now - std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(target.age));
        }

        void reset()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            rate_ = {};
        }

        bool fresh(Clock::time_point now = Clock::now()) const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return freshLocked(now);
        }

        // This controller's own law: the target LOS as a camera angular rate (the caller maps it to
        // the gimbal's axes).
        std::array<double, 3> step(double roll_error, double dt, Clock::time_point now = Clock::now(),
                                  std::array<bool, 3> axes = {true, true, true})
        {
            if (!std::isfinite(dt) || dt <= 0 || !std::isfinite(roll_error))
                throw std::invalid_argument("Invalid gimbal controller step");
            std::lock_guard<std::mutex> lock(mutex_);
            return stepLocked(roll_error, dt, now, axes);
        }

        // The guidance node's command: stored with its own age, the way a target LOS is. Throws on
        // a non-finite rate or a negative age.
        void updateRateCommand(const GimbalRateCommand &command, Clock::time_point now = Clock::now())
        {
            for (double value : command.rate)
                if (!std::isfinite(value))
                    throw std::invalid_argument("Non-finite gimbal rate command");
            if (!std::isfinite(command.age) || command.age < 0)
                throw std::invalid_argument("Invalid gimbal rate command age");
            std::lock_guard<std::mutex> lock(mutex_);
            command_ = command;
            command_stamp_ = now - std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(command.age));
            command_arrival_ = now;
            command_received_ = true;
        }

        bool commandFresh(Clock::time_point now = Clock::now()) const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return commandFreshLocked(now);
        }

        // The external command as the executor's rates, on its own: absent axes zero, the same
        // per-axis bound max_rate as the own law (an over-speed command keeps its axis ratios),
        // the same slew limit, and no low-pass - the smoothing is the command author's. Shares
        // rate_ with the own law, so a change between the two is continuous. A command that is no
        // longer fresh decelerates to zero the same way the own law does without a target.
        // Throws unless cfg_.external_command is set: the MISSION path is stepMission, which
        // reads the switch; this is the switch-independent primitive, and it refuses to run with
        // the switch off rather than bypass it.
        std::array<double, 3> stepExternal(double dt, Clock::time_point now = Clock::now(),
                                           std::array<bool, 3> axes = {true, true, true})
        {
            if (!std::isfinite(dt) || dt <= 0)
                throw std::invalid_argument("Invalid gimbal controller step");
            if (!cfg_.external_command)
                throw std::invalid_argument("External gimbal command disabled by configuration");
            std::lock_guard<std::mutex> lock(mutex_);
            return externalLocked(dt, now, axes);
        }

        // Whether a command message - valid or not - reached this controller within
        // command_timeout of `now`. The executors read this from stepMissionLaw's reason, under
        // its lock; the public query is the tests'.
        bool commandArrived(Clock::time_point now = Clock::now()) const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return commandArrivedLocked(now);
        }

        // Which law one MISSION step ran.
        enum class MissionLaw
        {
            External,    // the guidance node's command: the configuration admits it, it is valid and fresh
            OwnInvalid,  // the own law: the switch admits the command, and a message that arrived within
                         // command_timeout says valid = false
            OwnStale,    // the own law: no message arrived within command_timeout, or the one that did was
                         // already older than it by its own stamp
        };

        // One MISSION step under one lock: the external command's rates while the configuration
        // admits it and the command is valid and fresh, otherwise this controller's own law.
        // Returns which of the two the rates are and, for the own law, why - decided under the same
        // lock, so the reason cannot be separated from the step by a message landing in between.
        MissionLaw stepMissionLaw(std::array<double, 3> &rates, double roll_error, double dt, Clock::time_point now,
                                  std::array<bool, 3> axes = {true, true, true})
        {
            if (!std::isfinite(dt) || dt <= 0 || !std::isfinite(roll_error))
                throw std::invalid_argument("Invalid gimbal controller step");
            std::lock_guard<std::mutex> lock(mutex_);
            if (cfg_.external_command && commandFreshLocked(now))
            {
                rates = externalLocked(dt, now, axes);
                return MissionLaw::External;
            }
            rates = stepLocked(roll_error, dt, now, axes);
            // "invalid" is a message the configuration admits: with the switch off none is a command
            return cfg_.external_command && commandArrivedLocked(now) && !command_.valid ? MissionLaw::OwnInvalid
                                                                                         : MissionLaw::OwnStale;
        }

        // The same step as a yes/no: did the external command's rates run?
        bool stepMission(std::array<double, 3> &rates, double roll_error, double dt, Clock::time_point now,
                         std::array<bool, 3> axes = {true, true, true})
        {
            return stepMissionLaw(rates, roll_error, dt, now, axes) == MissionLaw::External;
        }

    private:
        std::array<double, 3> stepLocked(double roll_error, double dt, Clock::time_point now,
                                         const std::array<bool, 3> &axes)
        {
            const bool valid = freshLocked(now);
            std::array<double, 3> desired = {
                axes[0] ? cfg_.gain * roll_error : 0.0,
                valid ? cfg_.rate_feedforward * target_.pitch_rate + cfg_.gain * target_.pitch : 0.0,
                valid ? cfg_.rate_feedforward * target_.yaw_rate + cfg_.gain * target_.yaw : 0.0};
            const double limit = cfg_.max_rate_dps * M_PI / 180.0;
            if (valid)
            {
                // Invert the spherical LOS Jacobian, with roll supplied by the leveling loop.
                const double cy = std::cos(target_.yaw), sy = std::sin(target_.yaw);
                desired[1] = (desired[1] + desired[0] * sy) / cy;
                desired[2] -= std::tan(target_.pitch) * (desired[0] * cy + desired[1] * sy);
            }
            for (size_t i = 0; i < desired.size(); ++i)
                if (!axes[i])
                    desired[i] = 0;
            const double peak = std::max({std::abs(desired[0]), std::abs(desired[1]), std::abs(desired[2])});
            if (peak > limit)
                for (auto &value : desired)
                    value *= limit / peak; // Preserve the projected LOS correction direction when saturated.
            const double slew = cfg_.max_accel_dps2 * M_PI / 180.0 * dt;
            const double alpha = -std::expm1(-dt / cfg_.filter_tau);
            for (size_t i = 0; i < rate_.size(); ++i)
            {
                const double filtered = rate_[i] + alpha * (desired[i] - rate_[i]);
                rate_[i] += std::clamp(filtered - rate_[i], -slew, slew);
            }
            return rate_;
        }
        std::array<double, 3> externalLocked(double dt, Clock::time_point now, const std::array<bool, 3> &axes)
        {
            std::array<double, 3> desired = commandFreshLocked(now) ? command_.rate : std::array<double, 3>{};
            for (size_t i = 0; i < desired.size(); ++i)
                if (!axes[i])
                    desired[i] = 0;
            const double limit = cfg_.max_rate_dps * M_PI / 180.0;
            const double peak = std::max({std::abs(desired[0]), std::abs(desired[1]), std::abs(desired[2])});
            if (peak > limit)
                for (auto &value : desired)
                    value *= limit / peak;
            const double slew = cfg_.max_accel_dps2 * M_PI / 180.0 * dt;
            for (size_t i = 0; i < rate_.size(); ++i)
                rate_[i] += std::clamp(desired[i] - rate_[i], -slew, slew);
            return rate_;
        }
        bool freshLocked(Clock::time_point now) const
        {
            const double age = std::chrono::duration<double>(now - stamp_).count();
            return target_.valid && age >= 0 && age <= cfg_.los_timeout;
        }
        bool commandFreshLocked(Clock::time_point now) const
        {
            const double age = std::chrono::duration<double>(now - command_stamp_).count();
            return command_.valid && age >= 0 && age <= cfg_.command_timeout;
        }
        bool commandArrivedLocked(Clock::time_point now) const
        {
            const double age = std::chrono::duration<double>(now - command_arrival_).count();
            return command_received_ && age >= 0 && age <= cfg_.command_timeout;
        }
        GimbalTrackingConfig cfg_;
        mutable std::mutex mutex_;
        TargetLos target_;
        Clock::time_point stamp_{};
        GimbalRateCommand command_;         // kept across reset(): the command is re-applied as soon as the executor runs a law again
        Clock::time_point command_stamp_{};
        Clock::time_point command_arrival_{};   // when the last command message (valid or not) was stored
        bool command_received_ = false;
        std::array<double, 3> rate_{};
    };

    class GimbalModeSelector
    {
    public:
        GimbalMode update(bool armed, bool airborne, bool mission, bool manual,
                          bool aim_requested = false, bool abort_requested = false)
        {
            if (!mission)
                mission_blocked_ = false;
            if (!armed)
            {
                mode_ = GimbalMode::AIM;
                mission_blocked_ = mission;
            }
            else if (abort_requested || (mission && manual && mode_ == GimbalMode::MISSION))
            {
                mission_blocked_ = mission;
                mode_ = airborne ? GimbalMode::HORIZON : GimbalMode::AIM;
            }
            else if (mission && !manual && !mission_blocked_)
                mode_ = GimbalMode::MISSION;
            else if (mode_ == GimbalMode::MISSION || (manual && !was_manual_ && airborne))
                mode_ = airborne ? GimbalMode::HORIZON : GimbalMode::AIM;
            else if (aim_requested)
                mode_ = GimbalMode::AIM;
            was_manual_ = manual;
            return mode_;
        }

    private:
        GimbalMode mode_ = GimbalMode::AIM;
        bool was_manual_ = true;
        bool mission_blocked_ = false;
    };
}
