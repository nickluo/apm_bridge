// LandedStateDetector tests for landed_state.h: the landed state the bridge derives from the barometric
// altitude. Four groups:
//   - fed with the parameters it replaced, the detector must reproduce the previous code evaluation for
//     evaluation (PreviousLogic below is that code), on the simulator path and on the real-vehicle path;
//   - the inputs it changed (altitude EMA with its step rule, windowed vertical speed), each against its
//     definition, including the guards the previous vertical speed kept;
//   - the behaviour on the simulator's barometer noise: parked on the launcher stays ON_GROUND (the
//     previous parameters do not), a launch is IN_AIR in time, a landing returns to ON_GROUND, a height
//     step before arming is not frozen into the reference;
//   - the real vehicle's reference is the arming spot, with the previous behaviour as the fallback.
#include "landed_state.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
    using apm_bridge::LandedState;
    using apm_bridge::LandedStateDetector;
    using Params = LandedStateDetector::Parameters;

    constexpr LandedState kUndefined = LandedState::Undefined;
    constexpr LandedState kOnGround = LandedState::OnGround;
    constexpr LandedState kInAir = LandedState::InAir;

    constexpr int64_t kT0 = 1700000000000000ll; // some steady-clock instant, us
    constexpr int64_t kFrameUs = 10100;         // medium frame (98.7 Hz measured)
    constexpr double kMapAltitude = 125.0;      // the simulator map's pressure altitude, m
    constexpr double kFrameS = kFrameUs * 1.0e-6;

    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    void requireNear(double actual, double expected, double tolerance, const char *message)
    {
        require(std::abs(actual - expected) <= tolerance, message);
    }

    int framesIn(double seconds)
    {
        return static_cast<int>(seconds * 1.0e6 / kFrameUs);
    }

    /// The parameters sitl_parameters.yaml carried until 2026-12-07.
    Params previousSim()
    {
        Params p;
        p.airborne_altitude = 0.10;
        p.landing_altitude = 0.05;
        p.altitude_ema_window = 20;
        p.reference_required = true;
        return p;
    }

    /// sitl_parameters.yaml since 2026-12-08.
    Params sim()
    {
        Params p;
        p.landing_altitude = 0.3;
        p.altitude_ema_window = 100;
        p.vertical_speed_window = 0.3;
        p.reference_required = true;
        return p;
    }

    /// custom_link_parameters.yaml since 2026-12-08: 0.5 / 0.2 as before, height above the arming spot.
    Params real()
    {
        Params p;
        p.altitude_ema_window = 20;
        p.vertical_speed_window = 0.3;
        p.reference_from_disarmed = true;
        return p;
    }

    double zero(double)
    {
        return 0.0;
    }

    double pressureAt(double altitude_m)
    {
        return 101325.0 * std::pow(1.0 - 2.25577e-5 * altitude_m, 5.25588);
    }

    double altitudeAt(double pressure_pa)
    {
        return 44330.0 * (1.0 - std::pow(pressure_pa / 101325.0, 1.0 / 5.25588));
    }

    /// The barometric altitude the flight controller reports on the link.
    class Baro
    {
    public:
        enum class Kind
        {
            Simulator,   // AirSim: white noise of `noise` Pa on the pressure once per environment frame
                         // (20 Hz, held five medium frames); absolute altitude (about 125 m in the map)
            RealVehicle  // altitude relative to the FC's own zero; `noise` metres of white noise per frame
        };

        Baro(Kind kind, double noise, uint64_t seed) : kind_(kind), noise_(0.0, noise) { rng_.seed(seed); }

        double measure(double altitude_true_m)
        {
            if (kind_ == Kind::Simulator)
            {
                if (hold_ == 0)
                {
                    hold_ = 5;
                    const double pressure = std::round(pressureAt(kMapAltitude + altitude_true_m) + noise_(rng_));
                    value_ = std::round(altitudeAt(pressure) * 100.0) * 0.01;
                }
                --hold_;
                return value_;
            }
            return std::round((altitude_true_m + noise_(rng_)) * 100.0) * 0.01;
        }

    private:
        Kind kind_;
        std::mt19937_64 rng_{1u};
        std::normal_distribution<double> noise_;
        int hold_ = 0;
        double value_ = 0.0;
    };

    /// Drives the detector the way the node does: a medium frame every kFrameUs, and the slow frame that
    /// follows every tenth medium frame (with a few hundred microseconds of delivery jitter).
    class Rig
    {
    public:
        explicit Rig(const Params &p, Baro::Kind kind = Baro::Kind::Simulator, uint64_t seed = 1u,
                     double noise = 2.7)
            : baro_(kind, noise, seed)
        {
            detector_.configure(p);
        }

        LandedState step(double altitude_true_m, bool armed, bool feedback_valid = true)
        {
            return feed(baro_.measure(altitude_true_m), armed, feedback_valid);
        }

        LandedState feed(double altitude_measured_m, bool armed, bool feedback_valid = true)
        {
            return feedAt(altitude_measured_m, frameUs(), armed, feedback_valid);
        }

        /// A medium frame with an explicit stamp. With arbitrary stamps pass evaluate = false: the slow
        /// frames are then not emulated (the state machine is not what is under test).
        LandedState feedAt(double altitude_measured_m, int64_t us, bool armed, bool feedback_valid = true,
                           bool evaluate = true)
        {
            detector_.updateAltitude(altitude_measured_m, us, armed, feedback_valid);
            const bool slow = evaluate && (frames_ + 1) % 10 == 0;
            if (slow)
            {
                // the slow frame arrives one medium period after the tenth medium frame
                state_ = detector_.update(
                    armed, us + kFrameUs + static_cast<int64_t>(((frames_ + 1) * 37) % 400) - 200);
                ++evaluations_;
            }
            ++frames_;
            return state_;
        }

        void run(double seconds, bool armed, const std::function<double(double)> &altitude = zero,
                 bool feedback_valid = true)
        {
            const int frames = framesIn(seconds);
            for (int i = 0; i < frames; ++i)
                step(altitude(static_cast<double>(i) * kFrameS), armed, feedback_valid);
        }

        LandedState state() const { return state_; }
        double measure(double altitude_true_m) { return baro_.measure(altitude_true_m); }
        int evaluations() const { return evaluations_; }
        const LandedStateDetector &detector() const { return detector_; }

    private:
        int64_t frameUs() const { return kT0 + static_cast<int64_t>(frames_) * kFrameUs; }

        LandedStateDetector detector_;
        Baro baro_;
        int frames_ = 0;
        int evaluations_ = 0;
        LandedState state_ = kUndefined;
    };

    /// The code this class replaced: handleMedium's altitude block and publishState's state machine as of
    /// 2026-12-07. The detector fed with the parameters of that day must track it evaluation for evaluation.
    class PreviousLogic
    {
    public:
        PreviousLogic(bool airsim, const Params &p)
            : airsim_(airsim), air_(p.airborne_altitude), land_(p.landing_altitude),
              t_air_(p.takeoff_confirm_time), t_land_(p.landing_confirm_time),
              alpha_(p.altitude_ema_window >= 2 ? 2.0 / (static_cast<double>(p.altitude_ema_window) + 1.0) : 1.0)
        {
        }

        void medium(double alt, int64_t host_us, bool armed, bool feedback_valid)
        {
            if (airsim_)
            {
                filtered_ = set_ ? alpha_ * alt + (1.0 - alpha_) * filtered_ : alt;
                set_ = true;
                if (feedback_valid && !armed)
                {
                    ground_ = filtered_;
                    ground_valid_ = true;
                }
                altitude_m_ = filtered_ - ground_;
            }
            else
            {
                altitude_m_ = alt;
            }
            if (prev_us_ != 0 && host_us > prev_us_)
            {
                const double dt = static_cast<double>(host_us - prev_us_) * 1.0e-6;
                const double velocity = (altitude_m_ - prev_) / dt;
                if (std::isfinite(velocity) && dt <= 1.0)
                    vv_ = std::clamp(velocity, -10.0, 10.0);
            }
            prev_ = altitude_m_;
            prev_us_ = host_us;
        }

        LandedState slow(bool is_armed, int64_t now_us)
        {
            if (airsim_ && !ground_valid_)
            {
                state_ = kUndefined;
                cand_ = kUndefined;
                since_ = 0;
            }
            else if (!is_armed)
            {
                state_ = kOnGround;
                cand_ = kOnGround;
                since_ = 0;
            }
            else
            {
                LandedState candidate = kUndefined;
                const bool landed = altitude_m_ <= land_ && std::abs(vv_) <= 0.35;
                if (state_ == kInAir)
                {
                    if (landed)
                        candidate = kOnGround;
                }
                else if (landed)
                {
                    candidate = kOnGround;
                }
                else if (altitude_m_ >= air_ && (vv_ >= 0.05 || altitude_m_ >= air_ + 0.2))
                {
                    candidate = kInAir;
                }
                if (candidate != cand_)
                {
                    cand_ = candidate;
                    since_ = candidate == kUndefined ? 0 : now_us;
                }
                if (candidate != kUndefined && since_ != 0)
                {
                    const double confirmation_s = candidate == kInAir ? t_air_ : t_land_;
                    if (now_us - since_ >= static_cast<int64_t>(confirmation_s * 1.0e6))
                        state_ = candidate;
                }
            }
            return state_;
        }

        double altitudeM() const { return altitude_m_; }
        double verticalSpeed() const { return vv_; }

    private:
        bool airsim_;
        double air_, land_, t_air_, t_land_, alpha_;
        double filtered_ = 0.0;
        bool set_ = false;
        double ground_ = 0.0;
        bool ground_valid_ = false;
        double altitude_m_ = 0.0, vv_ = 0.0, prev_ = 0.0;
        int64_t prev_us_ = 0;
        LandedState state_ = kUndefined, cand_ = kUndefined;
        int64_t since_ = 0;
    };

    /// A sortie as the mission script flies it: disarmed; armed and parked while the launcher tracks
    /// (the craft rises 6 cm); launch; cruise at 55 m; descent at 2 m/s; rest 0.19 m above the arming
    /// level (the ground next to the launcher); disarm; armed again.
    double sortieAltitude(double t)
    {
        if (t < 18.0)
            return std::min(1.0, std::max(0.0, (t - 12.0) / 6.0)) * 0.06;
        const double cruise = std::min(0.5 * 20.0 * (t - 18.0) * (t - 18.0), 55.0);
        const double down = t > 40.0 ? 2.0 * (t - 40.0) : 0.0;
        return std::max(0.19, cruise - down);
    }

    bool sortieArmed(double t)
    {
        return (t >= 12.0 && t < 75.0) || t >= 80.0;
    }

    void compare_sortie_with_previous_code(bool airsim, const Params &p, Baro::Kind kind, double noise,
                                           const std::string &label)
    {
        Rig rig(p, kind, 7u, noise);
        PreviousLogic old(airsim, p);
        const int frames = 12500; // 126 s
        int in_air = 0, armed_on_ground = 0;
        for (int i = 0; i < frames; ++i)
        {
            const double t = static_cast<double>(i) * kFrameS;
            const bool armed = sortieArmed(t);
            const double measured = rig.measure(sortieAltitude(t));
            const int64_t us = kT0 + static_cast<int64_t>(i) * kFrameUs;
            const int before = rig.evaluations();
            rig.feedAt(measured, us, armed);
            old.medium(measured, us, armed, true);
            if (rig.evaluations() != before)
            {
                const int64_t now = us + kFrameUs + static_cast<int64_t>(((i + 1) * 37) % 400) - 200;
                const LandedState expected = old.slow(armed, now);
                require(rig.state() == expected, (label + ": the state is the previous code's").c_str());
                require(rig.detector().relativeAltitude() == old.altitudeM(),
                        (label + ": the height is the previous code's").c_str());
                require(rig.detector().verticalSpeed() == old.verticalSpeed(),
                        (label + ": the vertical speed is the previous code's").c_str());
                in_air += expected == kInAir;
                armed_on_ground += expected == kOnGround && armed;
            }
        }
        require(rig.evaluations() == frames / 10, (label + ": every tenth frame was evaluated").c_str());
        require(in_air > 300 && armed_on_ground > 100,
                (label + ": the sortie exercised both armed states").c_str());
    }

    // ---- the detector with the previous parameters is the previous code ----

    void previous_parameters_match_previous_code_in_simulator()
    {
        compare_sortie_with_previous_code(true, previousSim(), Baro::Kind::Simulator, 2.7,
                                          "previous parameters, simulator path");
    }

    void defaults_match_previous_code_on_real_vehicle()
    {
        compare_sortie_with_previous_code(false, Params(), Baro::Kind::RealVehicle, 0.08,
                                          "default parameters, real-vehicle path");
    }

    // ---- definitions ----

    void altitude_ema_definition()
    {
        Params p;
        p.altitude_ema_window = 20;
        Rig rig(p);
        double expected = 0.0;
        const double alpha = 2.0 / 21.0;
        for (int i = 0; i < 200; ++i)
        {
            const double x = 123.0 + 0.7 * std::sin(0.3 * i) + 0.01 * i;
            rig.feed(x, true);
            expected = i == 0 ? x : alpha * x + (1.0 - alpha) * expected;
            require(rig.detector().relativeAltitude() == expected,
                    "EMA(20): alpha = 2/(N+1), the first sample passes through");
        }
        Rig off(Params{});
        off.feed(123.45, true);
        off.feed(120.0, true);
        require(off.detector().relativeAltitude() == 120.0, "window 1: no filtering");
    }

    void height_step_is_followed_at_once()
    {
        // The step rule acts while the craft is not known to be armed (disarmed, or no armed-state frame
        // yet) and compares consecutive raw samples: 2 m in 10 ms is 200 m/s, not something a parked
        // craft does.
        Params f; // no reference in use: the height is the filtered sample itself
        f.altitude_ema_window = 100;
        const double alpha = 2.0 / 101.0;
        Rig rig(f);
        rig.feed(100.0, false);
        rig.feed(130.0, false); // 30 m between two frames while disarmed: a teleport
        require(rig.detector().relativeAltitude() == 130.0 && rig.detector().referenceValid(),
                "disarmed, a 30 m jump: the filter follows at once");
        rig.feed(129.0, false); // 1 m: left to the filter
        requireNear(rig.detector().relativeAltitude(), alpha * 129.0 + (1.0 - alpha) * 130.0, 1e-9,
                    "a 1 m change is filtered");
        rig.feedAt(-50.0, kT0 + 3 * kFrameUs, false, true, false);
        require(rig.detector().relativeAltitude() == -50.0, "a downward jump too");
        Rig flying(f);
        flying.feed(100.0, true);
        flying.feed(130.0, true);
        requireNear(flying.detector().relativeAltitude(), alpha * 130.0 + (1.0 - alpha) * 100.0, 1e-9,
                    "armed: no step rule, a jump is left to the filter");
        // before the bridge has an armed-state frame the craft is not known to be armed: the step rule
        // applies (the simulator's 0 -> 125 m start-up step can precede the first slow frame)
        Rig blind(f);
        blind.feed(100.0, false, false);
        blind.feed(130.0, false, false);
        require(blind.detector().relativeAltitude() == 130.0,
                "no armed-state frame yet: a jump is a step (the craft is not known to be armed)");

        // the ground reference follows the reseeded filter, and is frozen there when the FC arms
        Params r = f;
        r.reference_from_disarmed = true;
        Rig ref(r);
        ref.feed(100.0, false);
        ref.feed(130.0, false);
        require(ref.detector().relativeAltitude() == 0.0, "the reference follows the reseeded filter");
        ref.feed(129.0, true);
        requireNear(ref.detector().relativeAltitude(), alpha * 129.0 + (1.0 - alpha) * 130.0 - 130.0, 1e-9,
                    "armed after the step: the height is measured from the new level");
    }

    void fast_climb_is_filtered()
    {
        // the launcher's climb: 20 m/s^2 past 30 m/s, on the simulator's 20 Hz barometer (a reading moves
        // 1.5 m at a time, and the filter lags by tau x speed). None of that is a step.
        Params p = sim();
        Rig rig(p);
        rig.feed(125.0, false); // noiseless: the filter and the reference sit at exactly 125 m
        rig.feed(125.0, false);
        double expected = 0.0;
        const double alpha = 2.0 / 101.0;
        double sample = 0.0;
        for (int i = 0; i < 300; ++i)
        {
            const double t = static_cast<double>(i) * kFrameS;
            sample = 10.0 * t * t;
            rig.feed(125.0 + sample, true);
            expected = alpha * sample + (1.0 - alpha) * expected;
            requireNear(rig.detector().relativeAltitude(), expected, 1e-9, "a fast climb is filtered, never reseeded");
        }
        require(sample - expected > 2.0, "precondition: the lag exceeded 2 m");
    }

    void frame_to_frame_speed_keeps_its_guards()
    {
        Rig rig(Params{});
        rig.feedAt(10.00, kT0, true, true, false);
        require(rig.detector().verticalSpeed() == 0.0, "no speed before a second frame");
        rig.feedAt(10.02, kT0 + kFrameUs, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 0.02 / kFrameS, 1e-12, "frame-to-frame speed");
        rig.feedAt(10.04, kT0 + kFrameUs, true, true, false); // repeated stamp
        requireNear(rig.detector().verticalSpeed(), 0.02 / kFrameS, 1e-12, "a repeated stamp keeps the speed");
        rig.feedAt(11.04, kT0 + kFrameUs + 2000000, true, true, false); // 2 s stall
        requireNear(rig.detector().verticalSpeed(), 0.02 / kFrameS, 1e-12, "a stall over 1 s keeps the speed");
        rig.feedAt(11.05, kT0 + 2 * kFrameUs + 2000000, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 0.01 / kFrameS, 1e-12, "and the next frame resumes");
        rig.feedAt(11.25, kT0 + 3 * kFrameUs + 2000000, true, true, false);
        require(rig.detector().verticalSpeed() == 10.0, "clamped to +-10 m/s");
    }

    void windowed_speed_definition()
    {
        Params p;
        p.vertical_speed_window = 0.3;
        Rig rig(p);
        // 1 m/s from t = 1 s
        for (int i = 0; i < 400; ++i)
        {
            const double t = static_cast<double>(i) * kFrameS;
            rig.feedAt(std::max(0.0, t - 1.0), kT0 + static_cast<int64_t>(i) * kFrameUs, true, true, false);
            if (t < 1.0)
                require(rig.detector().verticalSpeed() == 0.0, "windowed speed: level is zero");
            if (i == 120) // 0.212 s into the ramp, a full window of history behind
                requireNear(rig.detector().verticalSpeed(), 0.212 / 0.3, 1e-9,
                            "windowed speed: the sample exactly one window back (interpolated)");
            if (i >= 150)
                requireNear(rig.detector().verticalSpeed(), 1.0, 1e-9, "a ramp has its slope");
        }
        // warm-up and a stall
        Rig gap(p);
        int i = 0;
        for (; i < 100; ++i) // 1 m/s for 1 s
        {
            gap.feedAt(static_cast<double>(i) * kFrameS, kT0 + static_cast<int64_t>(i) * kFrameUs, true, true, false);
            if (i == 1)
                requireNear(gap.detector().verticalSpeed(), 1.0, 1e-9, "warm-up: the oldest sample, a ramp is exact");
        }
        requireNear(gap.detector().verticalSpeed(), 1.0, 1e-9, "1 m/s before the stall");
        const int64_t stall = 1600000;
        const double level = static_cast<double>(i - 1) * kFrameS;
        int after = 0;
        for (; i < 100 + 60; ++i, ++after) // level again after a 1.6 s stall
        {
            gap.feedAt(level, kT0 + static_cast<int64_t>(i) * kFrameUs + stall, true, true, false);
            if (after < 28)
                requireNear(gap.detector().verticalSpeed(), 1.0, 1e-9,
                            "stall: the speed is kept until a window of new frames exists");
        }
        requireNear(gap.detector().verticalSpeed(), 0.0, 1e-9, "a window after the stall the speed is live again");
    }

    void reference_is_taken_while_disarmed_and_frozen_when_armed()
    {
        const Params p = sim();
        Rig rig(p);
        const double alpha = 2.0 / 101.0;
        double filtered = 0.0;
        for (int i = 0; i < 3; ++i)
        {
            filtered = i == 0 ? 125.0 : alpha * 125.0 + (1.0 - alpha) * filtered;
            rig.feed(125.0, false);
            requireNear(rig.detector().relativeAltitude(), 0.0, 1e-12, "disarmed: the height above the reference is zero");
        }
        const double reference = filtered;
        require(rig.detector().referenceValid(), "a disarmed frame gives the reference");
        for (int i = 0; i < 700; ++i) // 7 s: the 0.4 m level has settled in the filter
        {
            filtered = alpha * 125.4 + (1.0 - alpha) * filtered;
            rig.feed(125.4, true);
            // a tolerance, not equality: this recomputation folds alpha * 125.4 at compile time and may be
            // contracted differently from the filter's expression (FMA targets)
            requireNear(rig.detector().relativeAltitude(), filtered - reference, 1e-9, "armed: the reference is frozen");
        }
        requireNear(rig.detector().relativeAltitude(), 0.4, 1e-4, "armed: the height above the frozen reference");
        // no armed-state frame seen yet: no reference, hence no verdict in the simulator
        Rig blind(p);
        blind.run(1.0, true, zero, false);
        require(!blind.detector().referenceValid() && blind.state() == kUndefined,
                "simulator: no reference and no verdict before an armed-state frame");
    }

    void validation()
    {
        require(LandedStateDetector::validate(Params()).empty(), "defaults are valid");
        require(LandedStateDetector::validate(previousSim()).empty(), "previous parameters are valid");
        require(LandedStateDetector::validate(sim()).empty(), "simulator parameters are valid");
        require(LandedStateDetector::validate(real()).empty(), "real-vehicle parameters are valid");
        const std::string old = "Invalid landed-state detection parameters";
        const std::string window = "landed.altitude_ema_window must be within 1..1000000 (medium-link frames; 1 = no filtering)";
        const std::string speed = "landed.vertical_speed_window must be within 0..1.0 s (0 = difference between consecutive frames)";
        std::vector<std::pair<Params, std::string>> cases;
        {
            Params p = Params(); p.airborne_altitude = 0.0; cases.emplace_back(p, old);
            p = Params(); p.landing_altitude = -0.1; cases.emplace_back(p, old);
            p = Params(); p.landing_altitude = 0.5; cases.emplace_back(p, old);
            p = Params(); p.takeoff_confirm_time = 0.0; cases.emplace_back(p, old);
            p = Params(); p.landing_confirm_time = -1.0; cases.emplace_back(p, old);
            p = Params(); p.airborne_altitude = std::numeric_limits<double>::quiet_NaN(); cases.emplace_back(p, old);
            p = Params(); p.altitude_ema_window = 0; cases.emplace_back(p, window);
            p = Params(); p.altitude_ema_window = -5; cases.emplace_back(p, window);
            p = Params(); p.vertical_speed_window = -0.1; cases.emplace_back(p, speed);
            p = Params(); p.vertical_speed_window = 1.5; cases.emplace_back(p, speed);
            p = Params(); p.vertical_speed_window = std::numeric_limits<double>::infinity(); cases.emplace_back(p, speed);
        }
        for (const auto &c : cases)
            require(LandedStateDetector::validate(c.first) == c.second, "validation message");
    }

    // ---- on the simulator's barometer ----

    /// Disarmed 3 s, then armed and parked for `seconds`; the craft rises `rise_m` over the first 6 s
    /// (launcher tracking). True if the state ever was IN_AIR while armed.
    bool parked_flight_goes_in_air(const Params &p, uint64_t seed, double seconds, double rise_m,
                                   double *highest = nullptr)
    {
        Rig rig(p, Baro::Kind::Simulator, seed);
        rig.run(3.0, false);
        bool in_air = false;
        const int frames = framesIn(seconds);
        for (int i = 0; i < frames; ++i)
        {
            const double t = static_cast<double>(i) * kFrameS;
            rig.step(std::min(1.0, t / 6.0) * rise_m, true);
            in_air = in_air || rig.state() == kInAir;
            if (highest != nullptr)
                *highest = std::max(*highest, rig.detector().relativeAltitude());
        }
        return in_air;
    }

    void parked_on_launcher_stays_on_ground()
    {
        const Params now = sim();
        for (const double seconds : {6.2, 156.0})
        {
            const int seeds = seconds > 10.0 ? 300 : 4000;
            int in_air = 0;
            double highest = -1e9;
            for (int s = 0; s < seeds; ++s)
                in_air += parked_flight_goes_in_air(now, 1000u + static_cast<uint64_t>(s), seconds, 0.06, &highest);
            require(in_air == 0, "armed and parked on the launcher: never IN_AIR");
            require(highest < 0.5, "armed and parked: the height never reaches the airborne threshold");
        }
        // the parameters this change replaces did go IN_AIR while parked (about one flight in fifteen)
        int before = 0;
        for (int s = 0; s < 2000; ++s)
            before += parked_flight_goes_in_air(previousSim(), 1000u + static_cast<uint64_t>(s), 6.2, 0.06);
        require(before >= 20, "previous parameters: parked flights went IN_AIR (the failure this change fixes)");
    }

    /// Launch at t = 0: 0.3 s of thrust lag, then 20 m/s^2. Evaluations (0.1 s) until IN_AIR, or -1.
    /// With parked_must_stay_on_ground: -2 if the parked armed 5 s before the launch were not ON_GROUND.
    int launch_delay(const Params &p, uint64_t seed, bool parked_must_stay_on_ground = false)
    {
        Rig rig(p, Baro::Kind::Simulator, seed);
        rig.run(3.0, false);
        rig.run(5.0, true);
        if (parked_must_stay_on_ground && rig.state() != kOnGround)
            return -2;
        for (int i = 0; i < 600; ++i)
        {
            const double t = static_cast<double>(i) * kFrameS;
            rig.step(t < 0.3 ? 0.0 : 10.0 * (t - 0.3) * (t - 0.3), true);
            if (rig.state() == kInAir)
                return i / 10;
        }
        return -1;
    }

    void launch_is_in_air_in_time()
    {
        int latest = 0;
        for (int s = 0; s < 200; ++s)
        {
            const int delay = launch_delay(sim(), 5000u + static_cast<uint64_t>(s), true);
            require(delay >= 0, "launch: IN_AIR within 6 s, parked ON_GROUND before it");
            latest = std::max(latest, delay);
        }
        require(latest <= 25, "launch: IN_AIR within 2.5 s of the launch command");
    }

    /// Climbs to 55 m, descends at 1 m/s to `rest_m`, rests. Returns the first ON_GROUND evaluation
    /// (0.1 s each, counted from touchdown) within `after_s`, or -1; and whether ON_GROUND was seen
    /// before touchdown.
    std::pair<int, bool> landing(const Params &p, uint64_t seed, double rest_m, double after_s)
    {
        Rig rig(p, Baro::Kind::Simulator, seed);
        rig.run(3.0, false);
        rig.run(4.0, true, [](double t) { return 55.0 * std::min(1.0, t / 2.0); });
        require(rig.state() == kInAir, "landing: IN_AIR before the descent");
        bool before = false;
        const int descent = framesIn(55.0 - rest_m);
        for (int i = 0; i < descent; ++i)
        {
            rig.step(55.0 - static_cast<double>(i) * kFrameS, true);
            before = before || rig.state() == kOnGround;
        }
        int first = -1;
        int evaluations = 0;
        const int frames = framesIn(after_s);
        for (int i = 0; i < frames && first < 0; ++i)
        {
            const int seen = rig.evaluations();
            rig.step(rest_m, true);
            if (rig.evaluations() != seen)
            {
                ++evaluations;
                if (rig.state() == kOnGround)
                    first = evaluations;
            }
        }
        return {first, before};
    }

    void landing_returns_to_ground_after_touchdown()
    {
        // The craft rests 0.19 m above the arming level (the ground beside the launcher) and the landing
        // threshold leaves 0.11 m for the filter noise and the reference sample's error: most flights are
        // ON_GROUND 2-3 s after touchdown, a few need longer. None is ON_GROUND before touchdown.
        int within_5_s = 0, within_10_s = 0, early = 0;
        for (int s = 0; s < 300; ++s)
        {
            const std::pair<int, bool> result = landing(sim(), 9000u + static_cast<uint64_t>(s), 0.19, 20.0);
            early += result.second;
            within_5_s += result.first >= 0 && result.first <= 50;
            within_10_s += result.first >= 0 && result.first <= 100;
            require(result.first >= 0, "landing: ON_GROUND within 20 s of touchdown");
        }
        require(early == 0, "landing: never ON_GROUND before touchdown (1 m/s descent)");
        require(within_5_s >= 280, "landing: ON_GROUND within 5 s of touchdown in 93 of 100 flights");
        require(within_10_s >= 292, "landing: ON_GROUND within 10 s of touchdown in 97 of 100 flights");
        // the previous parameters never came back while armed
        int before = 0;
        for (int s = 0; s < 100; ++s)
            before += landing(previousSim(), 9000u + static_cast<uint64_t>(s), 0.19, 20.0).first >= 0;
        require(before == 0, "previous parameters: IN_AIR stays until disarm (frame-to-frame speed)");
    }

    void height_step_before_arming()
    {
        const Params p = sim();
        // (height step while disarmed, delay from the step to arming, IN_AIR expected). The filter lags
        // a step by exp(-delay/tau) of it and, when the FC arms, that lag is frozen as the reference.
        // Steps over 2 m reseed the filter; a lag under about 0.3 m cannot reach the airborne threshold.
        struct Case
        {
            double step, delay;
            bool in_air;
        };
        const std::vector<Case> cases = {
            {0.3, 0.3, false}, {0.3, 3.0, false}, {1.0, 0.9, false}, {1.9, 1.3, false},
            {2.5, 0.1, false}, {20.0, 0.1, false}, {125.0, 0.1, false}, {125.0, 1.3, false}, {125.0, 3.0, false},
            {-1.0, 0.1, false}, {-125.0, 0.3, false},
            {1.5, 0.2, true}, // the remaining exposure: 0.3-2 m at most about 0.7 s before arming
        };
        for (const Case &c : cases)
        {
            for (int s = 0; s < 5; ++s)
            {
                Rig rig(p, Baro::Kind::Simulator, 400u + static_cast<uint64_t>(s));
                rig.run(10.0, false);
                for (int i = 0; i < framesIn(c.delay); ++i)
                    rig.step(c.step, false);
                bool in_air = false;
                for (int i = 0; i < framesIn(10.0); ++i)
                {
                    rig.step(c.step, true);
                    in_air = in_air || rig.state() == kInAir;
                }
                if (c.in_air)
                    require(in_air, "height step: the documented exposure (0.3-2 m within 0.7 s before arming)");
                else
                    require(!in_air, "height step before arming: not IN_AIR");
            }
        }
    }

    void startup_step_then_launch()
    {
        // The simulator's barometer reads 0 m until its environment frames begin, then 125 m; a hover
        // flight arms 1.3 s after they do.
        const Params p = sim();
        for (int s = 0; s < 20; ++s)
        {
            Rig rig(p, Baro::Kind::Simulator, 600u + static_cast<uint64_t>(s));
            bool in_air_before_launch = false;
            const int frames = framesIn(13.0);
            for (int i = 0; i < frames; ++i)
            {
                const double t = static_cast<double>(i) * kFrameS;
                const double launch = t >= 5.0 ? std::min(10.0 * (t - 5.0) * (t - 5.0), 3.0) : 0.0;
                if (t < 1.0)
                    rig.feed(0.0, false);
                else
                    rig.step(launch, t >= 1.3);
                in_air_before_launch = in_air_before_launch || (t < 5.0 && rig.state() == kInAir);
            }
            require(!in_air_before_launch, "startup: parked after the 125 m step and arming: ON_GROUND");
            require(rig.state() == kInAir, "startup: the take-off that follows is IN_AIR");
        }
    }

    void launcher_motion_right_before_arming()
    {
        const Params p = sim();
        // A launcher that moves while the FC arms: the filter lags the motion by about tau x speed and
        // that lag is frozen as the reference. 0.5 m at 0.25 m/s leaves 0.12 m; 0.3 m in 0.3 s (closer
        // to a step than to motion) leaves 0.23 m. Both stay far from the 0.5 m threshold.
        struct Case
        {
            double rise, speed, remaining;
        };
        const std::vector<Case> cases = {{0.5, 0.25, 0.3}, {0.3, 1.0, 0.4}};
        for (const Case &c : cases)
        {
            for (int s = 0; s < 50; ++s)
            {
                Rig rig(p, Baro::Kind::Simulator, 700u + static_cast<uint64_t>(s));
                rig.run(5.0, false);
                bool in_air = false;
                const double duration = c.rise / c.speed;
                const int frames = framesIn(duration + 12.0);
                for (int i = 0; i < frames; ++i)
                {
                    const double t = static_cast<double>(i) * kFrameS;
                    rig.step(std::min(c.rise, c.speed * t), t >= duration); // armed as the launcher stops
                    in_air = in_air || rig.state() == kInAir;
                }
                require(!in_air, "launcher motion right before arming: not IN_AIR");
                requireNear(rig.detector().relativeAltitude(), 0.0, c.remaining,
                            "launcher motion right before arming: the frozen lag stays small");
            }
        }
    }

    void disarm_and_rearm()
    {
        const Params p = sim();
        Rig rig(p);
        rig.run(3.0, false);
        rig.run(2.0, true);
        rig.run(3.0, true, [](double t) { return 55.0 * std::min(1.0, t / 2.0); });
        require(rig.state() == kInAir, "disarm/rearm: IN_AIR first");
        rig.run(0.5, false, [](double) { return 40.0; });
        require(rig.state() == kOnGround, "disarm: ON_GROUND at once");
        rig.run(2.0, false, [](double) { return 40.3; }); // moved while disarmed
        rig.run(5.0, true, [](double) { return 40.3; });
        require(rig.state() == kOnGround, "rearmed at a new place: ON_GROUND");
        requireNear(rig.detector().relativeAltitude(), 0.0, 0.05, "rearm: the reference is the new place");
    }

    void confirmation_times()
    {
        const Params none; // the real vehicle's defaults: the FC's own altitude, frame-to-frame speed
        // noise 0: the real vehicle's altitude without noise, so that the counts below are exact
        // armed on the ground: ON_GROUND only after the landing confirmation (1.0 s)
        Rig ground(none, Baro::Kind::RealVehicle, 1u, 0.0);
        ground.run(0.6, true, zero);
        require(ground.state() == kUndefined, "armed on the ground for 0.6 s: not confirmed yet");
        ground.run(0.6, true, zero);
        require(ground.state() == kOnGround, "armed on the ground for 1.2 s: ON_GROUND");

        // 0.8 m up (the threshold and its 0.2 m margin, so the climb term does not matter): a 0.4 s
        // excursion does not take off, the take-off candidate needs 0.5 s
        Rig brief(none, Baro::Kind::RealVehicle, 1u, 0.0);
        brief.run(2.0, true, zero);
        brief.run(0.4, true, [](double) { return 0.8; });
        brief.run(2.0, true, zero);
        require(brief.state() == kOnGround, "a 0.4 s excursion does not take off");
        Rig counted(none, Baro::Kind::RealVehicle, 1u, 0.0);
        counted.run(2.0, true, zero);
        int since_candidate = 0;
        while (counted.state() == kOnGround)
        {
            const int seen = counted.evaluations();
            counted.feed(0.8, true);
            require(counted.evaluations() - seen <= 1, "one frame, at most one evaluation");
            since_candidate += counted.evaluations() != seen;
            require(since_candidate < 20, "0.8 m up: IN_AIR");
        }
        require(since_candidate == 6, "the take-off candidate is confirmed at the sixth evaluation (0.5 s)");

        // back down: the landing candidate needs 1.0 s
        Rig back(none, Baro::Kind::RealVehicle, 1u, 0.0);
        back.run(2.0, true, zero);
        back.run(1.0, true, [](double) { return 0.8; });
        require(back.state() == kInAir, "1 s at 0.8 m: IN_AIR");
        int landing_evaluations = 0;
        while (back.state() == kInAir)
        {
            const int seen = back.evaluations();
            back.feed(0.0, true);
            require(back.evaluations() - seen <= 1, "one frame, at most one evaluation");
            if (back.evaluations() != seen)
            {
                ++landing_evaluations;
                require(landing_evaluations < 20, "level at zero: ON_GROUND");
            }
        }
        require(landing_evaluations >= 11 && landing_evaluations <= 13,
                "the landing candidate is confirmed 1.0 s after the first level evaluation (11 to 13)");
    }

    void simulator_is_undefined_until_a_disarmed_frame()
    {
        const Params p = sim();
        Rig rig(p, Baro::Kind::Simulator, 11u);
        rig.run(10.0, true); // the bridge started with the FC already armed
        require(rig.state() == kUndefined && !rig.detector().referenceValid(),
                "simulator: no verdict before a disarmed frame was seen");
        rig.run(0.5, false);
        require(rig.state() == kOnGround && rig.detector().referenceValid(), "simulator: disarmed is ON_GROUND");
        rig.run(5.0, true);
        require(rig.state() == kOnGround, "simulator: armed again after a disarmed frame: ON_GROUND");
    }

    void non_finite_altitude_is_ignored()
    {
        Rig rig(sim());
        rig.run(3.0, false);
        rig.run(2.0, true);
        const double height = rig.detector().relativeAltitude();
        const double speed = rig.detector().verticalSpeed();
        rig.feed(std::numeric_limits<double>::quiet_NaN(), true);
        require(rig.detector().relativeAltitude() == height && rig.detector().verticalSpeed() == speed,
                "a non-finite altitude changes nothing");
    }

    // ---- the real vehicle ----

    /// Armed and parked 30 s on a tray `offset_m` above the place where the FC's barometer was zeroed.
    bool real_parked_flight_goes_in_air(const Params &p, uint64_t seed, double offset_m)
    {
        Rig rig(p, Baro::Kind::RealVehicle, seed, 0.08);
        rig.run(3.0, false, [offset_m](double) { return offset_m; });
        bool in_air = false;
        const int frames = framesIn(30.0);
        for (int i = 0; i < frames; ++i)
        {
            rig.step(offset_m, true);
            in_air = in_air || rig.state() == kInAir;
        }
        return in_air;
    }

    void real_vehicle_reference_is_the_arming_spot()
    {
        int in_air = 0;
        for (int s = 0; s < 400; ++s)
            in_air += real_parked_flight_goes_in_air(real(), 300u + static_cast<uint64_t>(s), 0.9);
        require(in_air == 0, "real vehicle: parked 0.9 m above the FC's baro zero: never IN_AIR");
        in_air = 0;
        for (int s = 0; s < 400; ++s)
            in_air += real_parked_flight_goes_in_air(real(), 300u + static_cast<uint64_t>(s), 0.0);
        require(in_air == 0, "real vehicle: parked at the FC's baro zero: never IN_AIR");
        int before = 0;
        for (int s = 0; s < 20; ++s)
            before += real_parked_flight_goes_in_air(Params(), 300u + static_cast<uint64_t>(s), 0.9);
        require(before == 20, "previous real-vehicle behaviour: 0.9 m above the FC's zero is IN_AIR every time");
        // a take-off from that tray is IN_AIR, a landing back on it ON_GROUND
        Rig rig(real(), Baro::Kind::RealVehicle, 301u, 0.08);
        rig.run(3.0, false, [](double) { return 0.9; });
        rig.run(2.0, true, [](double) { return 0.9; });
        require(rig.state() == kOnGround, "real vehicle: armed on the tray: ON_GROUND");
        rig.run(3.0, true, [](double t) { return 0.9 + 55.0 * std::min(1.0, t / 2.0); });
        require(rig.state() == kInAir, "real vehicle: a take-off from the tray is IN_AIR");
        rig.run(60.0, true, [](double t) { return std::max(0.9, 55.9 - t); });
        require(rig.state() == kOnGround, "real vehicle: landed back on the tray: ON_GROUND");
    }

    void real_vehicle_falls_back_to_the_fc_zero_without_a_disarmed_frame()
    {
        // the bridge (re)started with the FC already armed: no arming-spot reference exists
        Rig high(real(), Baro::Kind::RealVehicle, 302u, 0.08);
        high.run(3.0, true, [](double) { return 0.9; });
        require(!high.detector().referenceValid(), "real vehicle: no reference while armed from the start");
        require(high.state() == kInAir, "real vehicle: 0.9 m above the FC's zero is IN_AIR, as before");
        Rig low(real(), Baro::Kind::RealVehicle, 302u, 0.08);
        low.run(3.0, true, zero);
        require(low.state() == kOnGround, "real vehicle: at the FC's zero is ON_GROUND, as before");
        low.feed(0.0, false);
        require(low.detector().referenceValid(), "real vehicle: a disarmed frame gives the reference");
        low.run(3.0, true, [](double) { return 0.9; });
        require(low.state() == kInAir, "real vehicle: armed again 0.9 m above the arming spot: IN_AIR");
    }

    // ---- pinned after the review of the first version (2026-12-08) ----

    /// The real vehicle's altitude without noise (the Rig's default is the simulator's noisy absolute baro).
    Rig noiseless(const Params &p)
    {
        return Rig(p, Baro::Kind::RealVehicle, 1u, 0.0);
    }

    void step_rule_boundary()
    {
        Params p; // no reference in use: the height is the filtered sample itself
        p.altitude_ema_window = 100;
        const double alpha = 2.0 / 101.0;
        for (const double jump : {2.0, -2.0})
        {
            Rig rig(p);
            rig.feed(100.0, false);
            rig.feed(100.0 + jump, false);
            requireNear(rig.detector().relativeAltitude(), alpha * (100.0 + jump) + (1.0 - alpha) * 100.0, 1e-9,
                        "a jump of exactly 2 m while disarmed is left to the filter (the rule is more than 2 m)");
        }
        for (const double jump : {1.9, -1.9})
        {
            Rig rig(p);
            rig.feed(100.0, false);
            rig.feed(100.0 + jump, false);
            requireNear(rig.detector().relativeAltitude(), alpha * (100.0 + jump) + (1.0 - alpha) * 100.0, 1e-9,
                        "a jump of 1.9 m while disarmed is left to the filter (the rule is more than 2 m)");
        }
        for (const double jump : {2.01, -2.01})
        {
            Rig rig(p);
            rig.feed(100.0, false);
            rig.feed(100.0 + jump, false);
            require(rig.detector().relativeAltitude() == 100.0 + jump,
                    "a jump of 2.01 m between two raw samples while disarmed reseeds the filter");
        }
    }

    /// The step rule compares consecutive raw samples, not the raw sample with the filter: a craft that
    /// moves while disarmed is filtered, its motion is not a step.
    void disarmed_motion_is_not_a_step()
    {
        Params p;
        p.altitude_ema_window = 100;
        Rig rig(p);
        rig.feed(100.0, false);
        double expected = 100.0;
        const double alpha = 2.0 / 101.0;
        double sample = 100.0;
        for (int i = 1; i <= 12; ++i)
        {
            sample = 100.0 + 0.5 * i; // 0.5 m per frame while disarmed
            rig.feed(sample, false);
            expected = alpha * sample + (1.0 - alpha) * expected;
            requireNear(rig.detector().relativeAltitude(), expected, 1e-9,
                        "disarmed motion is filtered: only a jump between raw samples reseeds");
        }
        require(sample - expected > 2.0, "precondition: the filter lagged the motion by more than 2 m");
    }

    /// Samples from before the ground reference existed are not in the speed's history.
    void speed_history_holds_only_referenced_samples()
    {
        Rig rig(sim());
        for (int i = 0; i < 20; ++i)
            rig.feed(125.0, true, false); // no armed-state frame yet: no reference, no verdict
        for (int i = 0; i < 10; ++i)
            rig.feed(125.0, false); // the reference appears
        require(rig.detector().verticalSpeed() == 0.0,
                "the vertical speed is not differenced against samples from before the reference");
    }

    void landing_altitude_and_speed_boundaries()
    {
        const Params p; // the real vehicle's defaults
        {
            Rig at(p);
            for (int i = 0; i < framesIn(1.3); ++i)
                at.feed(p.landing_altitude, true);
            require(at.state() == kOnGround, "at exactly the landing altitude: ON_GROUND (at or below)");
        }
        for (const double speed : {0.349, 0.351}) // sinking is a magnitude: 0.35 m/s is included
        {
            Rig rig(p);
            double altitude = 0.0;
            for (int i = 0; i < framesIn(1.3); ++i)
            {
                rig.feed(altitude, true);
                altitude -= speed * kFrameS;
            }
            if (speed < 0.35)
                require(rig.state() == kOnGround, "sinking at 0.349 m/s: landed (at or under 0.35 m/s)");
            else
                require(rig.state() != kOnGround, "sinking at 0.351 m/s: not landed");
        }
        // sinking faster than 0.35 m/s below the landing altitude is not a landing
        Rig fast = noiseless(p);
        fast.run(2.0, true, zero);
        fast.run(1.0, true, [](double) { return 5.0; });
        fast.run(4.7, true, [](double t) { return 5.0 - t; }); // 1 m/s down to 0.3 m
        require(fast.state() == kInAir, "precondition: IN_AIR down to the landing altitude");
        fast.run(1.6, true, [](double t) { return 0.3 - t; }); // on down at 1 m/s, 1.3 m below the reference
        require(fast.state() == kInAir, "sinking at 1 m/s below the landing altitude for 1.6 s: not ON_GROUND");
    }

    /// Between the airborne threshold and its 0.2 m margin the take-off candidate needs 0.05 m/s of
    /// climb; above the margin it does not; the threshold altitude itself counts.
    void takeoff_candidate_terms()
    {
        const Params p;
        Rig level = noiseless(p);
        level.run(2.0, true, zero);
        level.run(1.0, true, [](double) { return 0.6; }); // level, 0.1 m above the threshold
        require(level.state() == kOnGround, "level at 0.6 m: no take-off candidate without climbing");
        Rig climb = noiseless(p);
        climb.run(2.0, true, zero);
        double altitude = 0.0;
        for (int i = 0; i < framesIn(6.0); ++i)
        {
            climb.feed(altitude, true);
            altitude += 0.1 * kFrameS; // 0.1 m/s
        }
        requireNear(altitude, 0.6, 0.01, "precondition: 6 s at 0.1 m/s");
        require(climb.state() == kInAir, "climbing at 0.1 m/s: IN_AIR half a second after passing 0.5 m");
        Rig high = noiseless(p);
        high.run(2.0, true, zero);
        high.run(1.0, true, [](double) { return 0.75; }); // level, 0.25 m above the threshold
        require(high.state() == kInAir, "level at 0.75 m: 0.2 m above the threshold is IN_AIR without climbing");
        Rig edge = noiseless(p);
        for (int i = 0; i < 9; ++i)
            edge.feed(0.499, true);
        edge.feed(0.5, true); // evaluated at exactly the threshold, then climbing 0.2 m/s
        for (int i = 1; i <= 50; ++i)
            edge.feed(0.5 + 0.002 * i, true);
        require(edge.state() == kInAir,
                "at exactly the airborne altitude while climbing: a take-off candidate, IN_AIR half a second later");
    }

    /// The candidates are confirmed at exactly their confirmation time, and a disarm forgets a pending
    /// one: its time starts over at the re-arm.
    void candidate_timers()
    {
        LandedStateDetector landed;
        landed.configure(Params{});
        landed.updateAltitude(0.0, kT0, true, true);
        require(landed.update(true, kT0 + kFrameUs) == kUndefined, "no verdict at the first evaluation");
        require(landed.update(true, kT0 + kFrameUs + 999999) == kUndefined, "one microsecond early: not yet");
        require(landed.update(true, kT0 + kFrameUs + 1000000) == kOnGround,
                "the landing candidate is confirmed at exactly landing_confirm_time");
        LandedStateDetector takeoff;
        takeoff.configure(Params{});
        takeoff.updateAltitude(0.0, kT0, true, true);
        takeoff.update(true, kT0 + kFrameUs);
        takeoff.updateAltitude(0.8, kT0 + 2 * kFrameUs, true, true);
        takeoff.update(true, kT0 + 2 * kFrameUs);
        require(takeoff.update(true, kT0 + 2 * kFrameUs + 499999) == kUndefined, "half a second minus 1 us: not yet");
        require(takeoff.update(true, kT0 + 2 * kFrameUs + 500000) == kInAir,
                "the take-off candidate is confirmed at exactly takeoff_confirm_time");

        const Params p;
        Rig rig = noiseless(p);
        rig.run(2.0, true, zero);
        rig.run(0.3, true, [](double) { return 0.8; }); // a pending take-off candidate
        require(rig.state() == kOnGround, "precondition: 0.3 s up is not a take-off yet");
        rig.run(0.3, false, [](double) { return 0.8; }); // disarmed in the air
        rig.run(0.4, true, [](double) { return 0.8; }); // armed again
        require(rig.state() == kOnGround, "re-armed in the air for 0.4 s: the take-off candidate starts over");
        rig.run(0.3, true, [](double) { return 0.8; });
        require(rig.state() == kInAir, "and is IN_AIR half a second after the re-arm");
    }

    /// The numeric values are mavros_msgs' landed_state constants (the node static_asserts the same), and
    /// the names are the ones the bridge log and the batch tools read.
    void state_codes_and_names()
    {
        require(static_cast<uint8_t>(kUndefined) == 0 && static_cast<uint8_t>(kOnGround) == 1 &&
                    static_cast<uint8_t>(kInAir) == 2,
                "LandedState keeps the ExtendedState.landed_state values");
        require(std::string(apm_bridge::landedStateName(kOnGround)) == "ON_GROUND" &&
                    std::string(apm_bridge::landedStateName(kInAir)) == "IN_AIR" &&
                    std::string(apm_bridge::landedStateName(kUndefined)) == "UNDEFINED",
                "the names of the states in the log");
    }

    /// The parameter bounds the messages promise, and NaN for every parameter.
    void validation_bounds_and_nan()
    {
        const std::string window = "landed.altitude_ema_window must be within 1..1000000 (medium-link frames; 1 = no filtering)";
        const std::string speed = "landed.vertical_speed_window must be within 0..1.0 s (0 = difference between consecutive frames)";
        const double nan = std::numeric_limits<double>::quiet_NaN();
        Params p = Params();
        p.altitude_ema_window = 1000001;
        require(LandedStateDetector::validate(p) == window, "altitude_ema_window 1000001");
        p.altitude_ema_window = 1000000;
        require(LandedStateDetector::validate(p).empty(), "altitude_ema_window 1000000 is valid");
        p.vertical_speed_window = nan;
        require(LandedStateDetector::validate(p) == speed, "vertical_speed_window NaN");
        p = Params();
        p.vertical_speed_window = 1.0;
        require(LandedStateDetector::validate(p).empty(), "vertical_speed_window 1.0 is valid (and live, see below)");
        const std::string old = "Invalid landed-state detection parameters";
        for (int which = 0; which < 4; ++which)
        {
            p = Params();
            if (which == 0)
                p.landing_altitude = nan;
            if (which == 1)
                p.airborne_altitude = nan;
            if (which == 2)
                p.takeoff_confirm_time = nan;
            if (which == 3)
                p.landing_confirm_time = nan;
            require(LandedStateDetector::validate(p) == old, "NaN in a threshold or a confirmation time");
        }
    }

    /// The windowed speed is clamped to +-10 m/s like the frame-to-frame speed.
    void windowed_speed_is_clamped()
    {
        const Params p = sim();
        for (const double direction : {1.0, -1.0})
        {
            Rig rig(p);
            rig.feed(125.0, false);
            rig.feed(125.0, false);
            double altitude = 125.0;
            for (int i = 0; i < 100; ++i)
            {
                altitude += 0.5 * direction; // 50 m/s
                rig.feed(altitude, true);
            }
            require(rig.detector().verticalSpeed() == 10.0 * direction, "a 50 m/s climb or descent reads as +-10 m/s");
        }
    }

    /// With less than a window of history the speed is taken from the oldest sample itself: no
    /// extrapolation.
    void windowed_speed_warm_up_uses_the_oldest_sample()
    {
        Params p;
        p.vertical_speed_window = 0.3;
        Rig rig(p);
        rig.feedAt(0.0, kT0, true, true, false);
        for (int i = 1; i <= 20; ++i)
        {
            const double t = static_cast<double>(i) * kFrameS;
            rig.feedAt(10.0 * t * t, kT0 + static_cast<int64_t>(i) * kFrameUs, true, true, false);
            requireNear(rig.detector().verticalSpeed(), 10.0 * t, 1e-9,
                        "warm-up: (now - the oldest sample) / its age, no extrapolation");
        }
    }

    /// A difference that overflows is not a speed (it documents the guard of the previous code).
    void frame_to_frame_speed_ignores_non_finite()
    {
        Rig rig(Params{});
        rig.feedAt(1.0e308, kT0, true, true, false);
        rig.feedAt(-1.0e308, kT0 + kFrameUs, true, true, false);
        require(rig.detector().verticalSpeed() == 0.0, "a non-finite difference is not a speed");
    }

    /// The frame-to-frame speed has no second frame before its first one, even when the first stamp is
    /// close to zero (zero is the "no previous frame" sentinel).
    void first_frame_near_clock_zero_has_no_speed()
    {
        Rig rig(Params{});
        rig.feedAt(100.0, 500, true, true, false);
        require(rig.detector().verticalSpeed() == 0.0, "no speed from the first frame");
        rig.feedAt(100.02, 500 + kFrameUs, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 0.02 / kFrameS, 1e-9, "the second frame differences against the first");
    }

    /// Every window the validation accepts stays live, also with delivery jitter: the guard against
    /// differencing across a gap must not reject a window of one second.
    void window_up_to_one_second_is_live()
    {
        Params p = sim();
        for (const double window : {0.3, 0.99, 1.0})
        {
            p.vertical_speed_window = window;
            require(LandedStateDetector::validate(p).empty(), "windows up to 1.0 s are valid");
            Rig rig(p);
            rig.feed(125.0, false);
            rig.feed(125.0, false);
            int off = 0;
            for (int i = 0; i < framesIn(9.0); ++i)
            {
                const double t = static_cast<double>(i) * kFrameS;
                // stamps jittered by up to +-2 ms; the craft climbs at 1 m/s from t = 1.5 s
                const int64_t jitter = ((i * 7919) % 4001) - 2000;
                rig.feedAt(t < 1.5 ? 125.0 : 125.0 + (t - 1.5), kT0 + static_cast<int64_t>(i) * kFrameUs + jitter,
                           true, true, false);
                // the 100-frame altitude EMA needs about 3 s to settle on the ramp's slope
                if (t > 1.5 + window + 3.0 && std::abs(rig.detector().verticalSpeed() - 1.0) > 0.02)
                    ++off;
            }
            require(off == 0, "the windowed speed tracks a 1 m/s climb for every accepted window size");
        }
    }

    /// A stamp that goes backwards (local clock stepped; the stamp guard re-bases) or does not advance
    /// drops the newer samples: the window restarts, nothing of the other timeline is mixed in, and the
    /// history cannot grow.
    void backwards_and_repeated_stamps_in_window_mode()
    {
        Params p;
        p.vertical_speed_window = 0.3;
        Rig rig(p);
        int i = 0;
        for (; i < 300; ++i) // 1 m/s for 3 s
            rig.feedAt(static_cast<double>(i) * kFrameS, kT0 + static_cast<int64_t>(i) * kFrameUs, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 1.0, 1e-9, "1 m/s before the stamp goes backwards");
        const int64_t end_us = kT0 + static_cast<int64_t>(i) * kFrameUs;
        for (int k = 1; k <= 400; ++k) // stamps 2 s behind the old timeline, the climb continues
        {
            rig.feedAt(static_cast<double>(i + k) * kFrameS, end_us - 2000000 + static_cast<int64_t>(k) * kFrameUs,
                       true, true, false);
            requireNear(rig.detector().verticalSpeed(), 1.0, 1e-9,
                        "a backwards stamp: the window restarts without mixing the two timelines");
        }
        const double level = static_cast<double>(i + 400) * kFrameS;
        const int64_t fixed_us = end_us - 2000000 + 400 * kFrameUs;
        for (int k = 0; k < 2000; ++k) // the stamp stops advancing; the last sample is replaced each time
            rig.feedAt(level, fixed_us, true, true, false);
        require(rig.detector().speedHistorySamples() <= 40, "a stamp that does not advance does not grow the history");
        // no time passes at one stamp: the last valid speed is kept (as across a stall)
        requireNear(rig.detector().verticalSpeed(), 1.0, 1e-9, "a stamp that does not advance keeps the speed");
    }

    /// Stamps that land exactly on the window (a regular 10 ms link and a 0.3 s window make that happen
    /// on every frame): the sample at the target is the one used, and the history is trimmed. With an
    /// off-by-one in the trimming nothing is ever trimmed once the stamps coincide, the oldest sample
    /// stays the anchor and the "interpolation" extrapolates (found by a differential fuzz run).
    void stamps_exactly_on_the_window_are_trimmed()
    {
        Params p;
        p.vertical_speed_window = 0.3;
        Rig rig(p);
        constexpr int64_t kPeriodUs = 10000; // 0.3 s = 30 frames exactly
        for (int i = 0; i < 600; ++i) // 1 m/s all along
        {
            const double t = static_cast<double>(i) * kPeriodUs * 1.0e-6;
            rig.feedAt(t, kT0 + static_cast<int64_t>(i) * kPeriodUs, true, true, false);
            if (i >= 30)
                requireNear(rig.detector().verticalSpeed(), 1.0, 1e-9, "stamps exactly on the window: 1 m/s");
        }
        require(rig.detector().speedHistorySamples() <= 33, "stamps exactly on the window: the history is trimmed");
        for (const int period : {5000, 20000}) // 0.3 s = 60 and 15 frames: coincidences as well
        {
            Rig other(p);
            for (int i = 0; i < 900; ++i)
            {
                const double t = static_cast<double>(i) * period * 1.0e-6;
                other.feedAt(t, kT0 + static_cast<int64_t>(i) * period, true, true, false);
                if (i * period >= 300000)
                    requireNear(other.detector().verticalSpeed(), 1.0, 1e-9, "stamps exactly on the window: 1 m/s");
            }
            require(other.detector().speedHistorySamples() <= static_cast<size_t>(300000 / period + 4),
                    "stamps exactly on the window: the history is trimmed");
        }
    }

    /// Frames farther apart than the window (a slow link): the speed is still the difference over the
    /// window, taken between the two samples that bracket it.
    void sparse_frames_are_still_differenced()
    {
        Params p;
        p.vertical_speed_window = 0.15;
        Rig rig(p);
        for (int i = 0; i < 20; ++i) // 0.2 m per 0.2 s: 1 m/s at 5 Hz
            rig.feedAt(100.0 + 0.2 * i, kT0 + static_cast<int64_t>(i) * 200000, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 1.0, 1e-9, "1 m/s from 5 Hz samples");
        for (int i = 20; i < 40; ++i)
            rig.feedAt(100.0 + 0.2 * 19, kT0 + static_cast<int64_t>(i) * 200000, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 0.0, 1e-9, "level again: zero");
    }

    /// A gap of more than one second is not differenced across: the speed is kept until the target is
    /// live again.
    void gap_at_the_target_is_not_differenced()
    {
        Params p;
        p.vertical_speed_window = 0.15;
        Rig rig(p);
        rig.feedAt(0.0, kT0, true, true, false);
        rig.feedAt(0.0, kT0 + 200000, true, true, false);
        rig.feedAt(1.0, kT0 + 200000 + 1600000, true, true, false); // 1.6 s stall, then a metre higher
        requireNear(rig.detector().verticalSpeed(), 0.0, 1e-9, "stall: the speed is kept");
        rig.feedAt(1.0, kT0 + 200000 + 1600000 + kFrameUs, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 0.0, 1e-9, "the target still lies in the gap: kept");
        for (int k = 2; k <= 40; ++k) // level frames; 0.15 s after the stall the target is live again
            rig.feedAt(1.0, kT0 + 200000 + 1600000 + static_cast<int64_t>(k) * kFrameUs, true, true, false);
        requireNear(rig.detector().verticalSpeed(), 0.0, 1e-9, "live again: level");
        // a span of exactly one second between the two bracketing samples is still differenced
        Rig edge(p);
        edge.feedAt(0.0, kT0, true, true, false);
        edge.feedAt(1.0, kT0 + 1000000, true, true, false);
        requireNear(edge.detector().verticalSpeed(), 1.0, 1e-9, "bracketing samples one second apart: differenced");
        // a sample lying exactly at the target is that sample, also right after a gap: it must not be
        // mistaken for "the target lies in the gap" because the stale sample before the gap was kept
        // (found by a differential fuzz run against an off-by-one in the trimming)
        {
            Params q;
            q.vertical_speed_window = 0.05;
            Rig exact(q);
            exact.feedAt(0.00, kT0, true, true, false);
            exact.feedAt(0.10, kT0 + 10000, true, true, false);
            exact.feedAt(0.20, kT0 + 10000 + 3000000, true, true, false); // 3 s gap
            const int64_t again = kT0 + 10000 + 3000000;
            int64_t stamps[5] = {10062, 10100, 10100, 10100, 9638}; // sum 50000
            int64_t at = again;
            double value = 0.20;
            for (int k = 0; k < 5; ++k)
            {
                at += stamps[k];
                value += 0.25 * static_cast<double>(stamps[k]) * 1.0e-6; // 0.25 m/s
                exact.feedAt(value, at, true, true, false);
            }
            require(at - again == 50000, "precondition: the last stamp is exactly one window after the gap");
            requireNear(exact.detector().verticalSpeed(), 0.25, 1e-9,
                        "a sample exactly at the target is used, also right after a gap");
        }
        // the windowed speed is the difference over the window, so 3 m in 0.15 s reads as 20 m/s -> clamp
        Rig fast(p);
        fast.feedAt(0.0, kT0, true, true, false);
        fast.feedAt(3.0, kT0 + 150000, true, true, false);
        require(fast.detector().verticalSpeed() == 10.0, "warm-up over exactly one window: clamped");
    }

    /// The simulator's barometer reads 0 m until its environment frames begin and then jumps to the map's
    /// 125 m; that can happen before the bridge has its first armed-state frame.
    void startup_step_before_the_first_armed_state_frame()
    {
        const Params p = sim();
        for (const double step_at : {0.05, 0.5})
        {
            Rig rig(p, Baro::Kind::Simulator, 600u);
            bool in_air = false;
            const int frames = framesIn(10.0);
            for (int i = 0; i < frames; ++i)
            {
                const double t = static_cast<double>(i) * kFrameS;
                if (t < step_at)
                    rig.feed(0.0, false, false); // no armed-state frame yet
                else
                    rig.step(0.0, t >= 1.35, t >= 0.10); // armed-state frames from 0.10 s, armed at 1.35 s
                in_air = in_air || rig.state() == kInAir;
            }
            require(!in_air && rig.state() == kOnGround,
                    "start-up step before the first armed-state frame: parked and ON_GROUND");
            requireNear(rig.detector().relativeAltitude(), 0.0, 0.15, "the 125 m step is not frozen as height");
        }
    }

    /// What the log prints: no usable height until the simulator has a reference; "referenced" only when
    /// the profile uses the reference.
    void log_inputs_without_a_reference()
    {
        Rig blind(sim());
        blind.feed(125.0, true, false);
        require(!blind.detector().heightValid() && !blind.detector().heightReferenced() &&
                    !blind.detector().referenceValid(),
                "simulator before a disarmed frame: no usable height");
        blind.feed(125.0, false);
        require(blind.detector().heightValid() && blind.detector().heightReferenced(),
                "simulator: the height is above the disarmed reference");
        Rig plain(Params{}); // the real vehicle's defaults: the FC's own altitude
        plain.feed(0.3, true);
        require(plain.detector().heightValid() && !plain.detector().heightReferenced() &&
                    !plain.detector().referenceValid(),
                "real vehicle defaults: the FC's altitude, not referenced");
        plain.feed(0.3, false);
        require(plain.detector().referenceValid() && !plain.detector().heightReferenced(),
                "real vehicle defaults: a reference exists but is not used");
        Rig spot(real());
        spot.feed(0.3, true);
        require(spot.detector().heightValid() && !spot.detector().heightReferenced(),
                "real vehicle, bridge started armed: falls back to the FC's altitude");
        spot.feed(0.3, false);
        require(spot.detector().heightReferenced(), "real vehicle after a disarmed frame: referenced");
    }

    // ---- the numbers behind the thresholds above (printed by --stats) ----

    void print_statistics()
    {
        Params threshold_only = previousSim();
        threshold_only.airborne_altitude = 0.5;
        int n = 0;
        std::printf("armed and parked 6.2 s (launcher +6 cm), 20000 seeds, flights that went IN_AIR\n");
        n = 0;
        for (int s = 0; s < 20000; ++s)
            n += parked_flight_goes_in_air(previousSim(), 1000u + static_cast<uint64_t>(s), 6.2, 0.06);
        std::printf("  previous parameters (0.10 m, EMA 20, frame-to-frame speed): %d\n", n);
        n = 0;
        for (int s = 0; s < 20000; ++s)
            n += parked_flight_goes_in_air(threshold_only, 1000u + static_cast<uint64_t>(s), 6.2, 0.06);
        std::printf("  airborne threshold 0.5 m alone                             : %d\n", n);
        n = 0;
        for (int s = 0; s < 20000; ++s)
            n += parked_flight_goes_in_air(sim(), 1000u + static_cast<uint64_t>(s), 6.2, 0.06);
        std::printf("  new parameters (0.5/0.3, EMA 100, 0.3 s speed)             : %d\n", n);
        n = 0;
        for (int s = 0; s < 3000; ++s)
            n += parked_flight_goes_in_air(sim(), 1000u + static_cast<uint64_t>(s), 156.0, 0.06);
        std::printf("armed and parked 156 s, new parameters, 3000 seeds: %d\n", n);
        std::printf("launch: seconds until IN_AIR\n");
        const std::pair<const char *, Params> variants[3] = {
            {"previous", previousSim()}, {"threshold only", threshold_only}, {"new", sim()}};
        for (const auto &variant : variants)
        {
            int latest = 0, sum = 0;
            for (int s = 0; s < 200; ++s)
            {
                int delay = launch_delay(variant.second, 5000u + static_cast<uint64_t>(s));
                if (delay == -2)
                    delay = launch_delay(variant.second, 90000u + static_cast<uint64_t>(s), true); // parked seed
                latest = std::max(latest, delay);
                sum += delay;
            }
            std::printf("  %-14s mean %.2f s, latest %.1f s\n", variant.first, sum / 2000.0, latest / 10.0);
        }
        std::printf("landing at 0.19 m above the arming level, new parameters, 300 seeds: ON_GROUND after touchdown\n");
        {
            int c2 = 0, c3 = 0, c5 = 0, c10 = 0, early = 0;
            for (int s = 0; s < 300; ++s)
            {
                const std::pair<int, bool> r = landing(sim(), 9000u + static_cast<uint64_t>(s), 0.19, 10.0);
                early += r.second;
                c2 += r.first >= 0 && r.first <= 20;
                c3 += r.first >= 0 && r.first <= 30;
                c5 += r.first >= 0 && r.first <= 50;
                c10 += r.first >= 0;
            }
            std::printf("  within 2 s %d, 3 s %d, 5 s %d, 10 s %d; before touchdown %d\n", c2, c3, c5, c10, early);
        }
        n = 0;
        for (int s = 0; s < 1000; ++s)
            n += real_parked_flight_goes_in_air(real(), 300u + static_cast<uint64_t>(s), 0.9);
        const int new_09 = n;
        n = 0;
        for (int s = 0; s < 1000; ++s)
            n += real_parked_flight_goes_in_air(Params(), 300u + static_cast<uint64_t>(s), 0.9);
        const int old_09 = n;
        n = 0;
        for (int s = 0; s < 1000; ++s)
            n += real_parked_flight_goes_in_air(real(), 300u + static_cast<uint64_t>(s), 0.0);
        std::printf("real vehicle, parked 0.9 m above the FC's baro zero, 1000 seeds: new %d, previous %d; "
                    "at the arming spot, new: %d\n", new_09, old_09, n);
    }
}

int main(int argc, char **argv)
{
    try
    {
        if (argc > 1 && std::string(argv[1]) == "--stats")
        {
            print_statistics();
            return 0;
        }
        previous_parameters_match_previous_code_in_simulator();
        defaults_match_previous_code_on_real_vehicle();
        altitude_ema_definition();
        height_step_is_followed_at_once();
        fast_climb_is_filtered();
        frame_to_frame_speed_keeps_its_guards();
        windowed_speed_definition();
        reference_is_taken_while_disarmed_and_frozen_when_armed();
        validation();
        parked_on_launcher_stays_on_ground();
        launch_is_in_air_in_time();
        landing_returns_to_ground_after_touchdown();
        height_step_before_arming();
        startup_step_then_launch();
        launcher_motion_right_before_arming();
        disarm_and_rearm();
        confirmation_times();
        simulator_is_undefined_until_a_disarmed_frame();
        non_finite_altitude_is_ignored();
        real_vehicle_reference_is_the_arming_spot();
        real_vehicle_falls_back_to_the_fc_zero_without_a_disarmed_frame();
        step_rule_boundary();
        disarmed_motion_is_not_a_step();
        speed_history_holds_only_referenced_samples();
        landing_altitude_and_speed_boundaries();
        takeoff_candidate_terms();
        candidate_timers();
        state_codes_and_names();
        validation_bounds_and_nan();
        windowed_speed_is_clamped();
        windowed_speed_warm_up_uses_the_oldest_sample();
        frame_to_frame_speed_ignores_non_finite();
        first_frame_near_clock_zero_has_no_speed();
        window_up_to_one_second_is_live();
        backwards_and_repeated_stamps_in_window_mode();
        stamps_exactly_on_the_window_are_trimmed();
        sparse_frames_are_still_differenced();
        gap_at_the_target_is_not_differenced();
        startup_step_before_the_first_armed_state_frame();
        log_inputs_without_a_reference();
        return 0;
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "landed_state_test: %s\n", e.what());
        return 1;
    }
}
