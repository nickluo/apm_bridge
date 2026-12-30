#include "gimbal_tracking.h"

#include <iostream>
#include <limits>

namespace
{
    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    void modes()
    {
        using apm_bridge::GimbalMode;
        apm_bridge::GimbalModeSelector selector;
        require(selector.update(false, false, false, true) == GimbalMode::AIM, "disarmed AIM");
        require(selector.update(true, true, false, true) == GimbalMode::AIM, "manual aiming in flight");
        require(selector.update(true, true, true, false) == GimbalMode::MISSION, "authorized mission");
        require(selector.update(true, true, false, false) == GimbalMode::HORIZON, "mission exit horizon");
        require(selector.update(true, true, false, true) == GimbalMode::HORIZON, "manual hold horizon");
        require(selector.update(true, true, false, true, true) == GimbalMode::AIM, "new ON re-enters AIM");
        require(selector.update(true, true, true, false) == GimbalMode::MISSION, "new mission");
        require(selector.update(true, true, true, true) == GimbalMode::HORIZON, "takeover preempts stale mission");
        require(selector.update(true, true, true, false) == GimbalMode::HORIZON, "stale mission cannot resume");
        selector.update(true, true, false, false);
        require(selector.update(true, true, true, false) == GimbalMode::MISSION, "new mission edge resumes");
        require(selector.update(true, true, true, false, false, true) == GimbalMode::HORIZON, "OFF preempts mission");
        require(selector.update(true, true, true, false) == GimbalMode::HORIZON, "OFF latch persists");
        require(selector.update(false, false, true, false) == GimbalMode::AIM, "disarm resets");
        // DISARM 从每个状态回 AIM (任务未复位时锁存, 复位后可重入)
        selector.update(true, true, false, false); // 清除 disarm 时置位的任务锁存
        require(selector.update(true, true, true, false) == GimbalMode::MISSION, "mission again");
        require(selector.update(false, true, true, false) == GimbalMode::AIM, "disarm during MISSION -> AIM");
        require(selector.update(true, true, true, false) == GimbalMode::AIM,
                "re-arm with stale mission stays AIM (disarm reset persists)");
        require(selector.update(true, true, false, false) == GimbalMode::AIM, "mission reset clears latch (AIM holds)");
        require(selector.update(true, true, true, false) == GimbalMode::MISSION, "fresh mission resumes");
        require(selector.update(true, true, false, false) == GimbalMode::HORIZON, "mission ends airborne -> HORIZON");
        require(selector.update(false, true, false, true) == GimbalMode::AIM, "disarm from HORIZON -> AIM");
        require(selector.update(true, true, false, true) == GimbalMode::AIM,
                "re-armed manual stays AIM (no HORIZON regression)");
        selector.update(false, false, true, false); // 恢复 disarm+mission 锁存, 供下条既有断言
        require(selector.update(true, false, true, false) == GimbalMode::AIM, "stale mission after rearm");
    }

    void rates()
    {
        apm_bridge::GimbalTrackingConfig config;
        apm_bridge::GimbalTrackingController controller(config);
        const auto start = apm_bridge::GimbalTrackingController::Clock::now();
        constexpr double dt = 0.02;
        constexpr double radians = M_PI / 180.0;
        const apm_bridge::TargetLos centered{true, 0, 0, 0, 0};
        controller.update(centered, start);
        auto output = controller.step(0, dt, start);
        require(output[1] == 0 && output[2] == 0, "MISSION must center LOS at zero");
        std::array<double, 3> previous{};
        for (int i = 0; i < 150; ++i)
        {
            const auto now = start + std::chrono::milliseconds(20 * i);
            controller.update({true, 1.0, -1.0, 1.0, -1.0}, now);
            output = controller.step(1.0, dt, now);
            for (size_t axis = 0; axis < 3; ++axis)
            {
                require(std::abs(output[axis]) <= config.max_rate_dps * radians + 1e-10, "rate limit");
                require(std::abs(output[axis] - previous[axis]) <= config.max_accel_dps2 * radians * dt + 1e-10,
                        "acceleration limit");
            }
            previous = output;
        }
        require(output[1] > 0 && output[2] < 0, "FLU target control signs");
        auto stale = start + std::chrono::seconds(4);
        require(!controller.fresh(stale), "stale LOS accepted");
        for (int i = 0; i < 100; ++i)
            output = controller.step(0, dt, stale);
        require(std::abs(output[1]) < 1e-5 && std::abs(output[2]) < 1e-5, "stale LOS did not stop");
        controller.reset();
        controller.update({true, 0, 0, .1, -.2}, stale);
        for (int i = 0; i < 100; ++i)
            output = controller.step(0, dt, stale);
        require(std::abs(output[1] - .1) < 1e-5 && std::abs(output[2] + .2) < 1e-5, "LOS rate feedforward");
        controller.update({}, stale);
        require(!controller.fresh(stale), "lost target accepted");
        controller.update({true, 0, 0, 0, 0, .25}, stale);
        require(controller.fresh(stale), "fresh delayed sample rejected");
        require(!controller.fresh(stale + std::chrono::milliseconds(60)), "transport delay extended LOS timeout");
        bool rejected = false;
        config.filter_tau = 0;
        try { apm_bridge::GimbalTrackingController invalid(config); }
        catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "invalid filter configuration accepted");
    }

    void sphericalRateMapping()
    {
        apm_bridge::GimbalTrackingConfig config;
        apm_bridge::GimbalTrackingController controller(config);
        const auto now = apm_bridge::GimbalTrackingController::Clock::now();
        const double pitch = .35, yaw = .4;
        controller.update({true, pitch, yaw, .1 - config.gain * pitch, .2 - config.gain * yaw}, now);
        std::array<double, 3> rate{};
        for (int i = 0; i < 200; ++i)
            rate = controller.step(.025, .02, now);
        const double pitch_derivative = rate[1] * std::cos(yaw) - rate[0] * std::sin(yaw);
        const double yaw_derivative = rate[2] + std::tan(pitch) *
            (rate[0] * std::cos(yaw) + rate[1] * std::sin(yaw));
        require(std::abs(pitch_derivative - .1) < 1e-8 &&
                std::abs(yaw_derivative - .2) < 1e-8,
                "spherical LOS derivatives were treated as camera body angular velocity");
        controller.reset();
        controller.update({true, .2, .55, 0, 0}, now);
        for (int i = 0; i < 200; ++i)
            rate = controller.step(0, .02, now, {false, true, false});
        require(rate[0] == 0 && rate[2] == 0 && std::abs(rate[1] * std::cos(.55) - .4) < 1e-8,
                "absent yaw motor incorrectly limited single-axis pitch tracking");
    }

    void angleTrajectories()
    {
        apm_bridge::GimbalTrackingConfig config;
        config.max_rate_dps = 140;
        config.max_accel_dps2 = 600;
        apm_bridge::GimbalAngleTrajectory trajectory(config);
        const std::array<bool, 3> axes{false, true, false};
        trajectory.reset({0, 0, 0});
        for (double target : {80.0, 0.0, -110.0, 110.0, 0.0})
        {
            for (int i = 0; i < 400; ++i)
            {
                const double dt = i % 2 ? .017 : .027;
                const auto before = trajectory.positions();
                const auto rate_before = trajectory.rates();
                const auto after = trajectory.step({40, target, 60}, dt, axes);
                require(after[0] == 0 && after[2] == 0, "angle trajectory moved an absent axis");
                require(std::abs(after[1] - before[1]) <= config.max_rate_dps * dt + 1e-10,
                        "angle setpoint teleported");
                require(std::abs(trajectory.rates()[1] - rate_before[1]) <= config.max_accel_dps2 * dt + 1e-10,
                        "angle trajectory acceleration discontinuity");
            }
            require(std::abs(trajectory.positions()[1] - target) < .001, "angle trajectory did not settle");
        }
        trajectory.reset({0, 10, 0}, {0, 140, 0});
        const auto moving = trajectory.rates()[1];
        trajectory.step({0, -80, 0}, .02, axes);
        require(std::abs(trajectory.rates()[1] - moving) <= 12.000001, "moving rate-to-angle transition reset velocity");
        trajectory.reset({0, 119.99, 0}, {0, 140, 0});
        trajectory.step({0, 120, 0}, .02, axes);
        trajectory.constrain(1, -120, 120);
        require(trajectory.positions()[1] <= 120 && trajectory.rates()[1] == 0, "angle trajectory ignored mechanical stop");
    }

    void noisyRateFeedforward()
    {
        apm_bridge::GimbalTrackingConfig config;
        config.rate_feedforward = 0;
        apm_bridge::GimbalTrackingController controller(config);
        const auto now = apm_bridge::GimbalTrackingController::Clock::now();
        controller.update({true, 0, 0, 10, -10}, now);
        auto output = controller.step(0, .02, now);
        require(output[1] == 0 && output[2] == 0, "disabled noisy rate feedforward moved a centered camera");
        controller.update({true, .1, -.1, -10, 10}, now);
        for (int i = 0; i < 200; ++i)
            output = controller.step(0, .02, now);
        require(output[1] > 0 && output[2] < 0, "disabling feedforward removed angle tracking");
        config.rate_feedforward = -1;
        bool rejected = false;
        try { apm_bridge::GimbalTrackingController invalid(config); }
        catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "negative rate feedforward accepted");
    }

    // ---- The guidance node's MISSION rate command (GimbalRateCommand, 2026-12-29) ----
    // Every step passes an explicit Clock::time_point: freshness is pinned at the boundaries of
    // command_timeout with no sleeping and no dependence on the wall clock. The profile is the
    // vehicle's and the simulator's (600 deg/s, 900 deg/s^2): slew 0.314 rad/s per 20 ms step.
    using Controller = apm_bridge::GimbalTrackingController;
    using Clock = Controller::Clock;

    apm_bridge::GimbalTrackingConfig externalConfig()
    {
        apm_bridge::GimbalTrackingConfig config;
        config.max_rate_dps = 600;
        config.max_accel_dps2 = 900;
        config.external_command = true;
        return config;
    }

    Clock::time_point at(std::chrono::milliseconds offset)
    {
        return Clock::time_point{} + offset;
    }
    Clock::time_point after(Clock::time_point from, double seconds)
    {
        return from + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
    }

    void externalCommandSwitchOff()
    {
        auto config = externalConfig();
        config.external_command = false;
        Controller controller(config);
        const auto t0 = at(std::chrono::seconds(1000));
        bool external_ever = false;
        std::array<double, 3> rates{};
        for (int i = 0; i < 200; ++i)
        {
            const auto now = after(t0, .02 * i);
            controller.update({true, .1, 0, 0, 0}, now);
            controller.updateRateCommand({true, {0, 1, 0}, 0}, now); // fresh at every step
            external_ever |= controller.stepMission(rates, 0, .02, now);
        }
        require(controller.commandFresh(after(t0, .02 * 199)), "the command is stored whatever the switch says");
        require(!external_ever, "external_command off: stepMission must never report the external path");
        // the own law: a centred-yaw LOS of 0.1 rad asks 0.2 rad/s, where its filter has settled
        require(std::abs(rates[1] - config.gain * .1) < 1e-6 && rates[0] == 0 && rates[2] == 0,
                "external_command off: stepMission gives the own law's rates even with a fresh command");
        // its first step is the filtered one, not the external path's slew toward the command
        Controller first(config);
        first.update({true, .1, 0, 0, 0}, t0);
        first.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        const double alpha = -std::expm1(-.02 / config.filter_tau);
        require(!first.stepMission(rates, 0, .02, t0) && std::abs(rates[1] - alpha * config.gain * .1) < 1e-12,
                "external_command off: the first step is the own law's filtered step (the external path would slew 0.314 rad/s)");
        // the primitive the tests use refuses to run with the switch off: a MISSION caller that
        // went to stepExternal directly would otherwise bypass the profile's switch
        bool refused = false;
        try { first.stepExternal(.02, t0); }
        catch (const std::invalid_argument &error) { refused = std::string(error.what()) == "External gimbal command disabled by configuration"; }
        require(refused, "external_command off: stepExternal throws instead of executing the stored fresh command");
    }

    void rateCommandFreshness()
    {
        Controller controller(externalConfig());
        const auto t0 = at(std::chrono::seconds(1000));
        require(!controller.commandFresh(t0), "before any command: never fresh");
        controller.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        require(controller.commandFresh(t0), "stored with age 0: fresh at once");
        require(controller.commandFresh(t0 + std::chrono::milliseconds(99)), "fresh at 0.099 s");
        require(!controller.commandFresh(t0 + std::chrono::milliseconds(101)), "not fresh at 0.101 s");
        require(!controller.commandFresh(t0 - std::chrono::milliseconds(50)),
                "a stamp ahead of the clock (age < 0) is not fresh");
        controller.updateRateCommand({true, {0, 1, 0}, .05}, t0);
        require(controller.commandFresh(t0 + std::chrono::milliseconds(49)), "received at age 0.05: fresh 0.049 s later");
        require(!controller.commandFresh(t0 + std::chrono::milliseconds(51)), "received at age 0.05: not fresh 0.051 s later");
        controller.updateRateCommand({false, {0, 1, 0}, 0}, t0);
        require(!controller.commandFresh(t0), "valid=false is never fresh");
        // arrival is another matter: a message - valid or not - reached the controller within
        // command_timeout (what the executor's log reads to tell an invalid command from a silent
        // stream); none before the first, none at or past the timeout
        Controller arrived(externalConfig());
        require(!arrived.commandArrived(t0) && !arrived.commandArrived(after(t0, 10)), "before any command message: not arrived");
        arrived.updateRateCommand({false, {0, 1, 0}, 0}, t0);
        require(arrived.commandArrived(t0), "a valid=false message counts as arrived");
        require(!arrived.commandArrived(t0 - std::chrono::milliseconds(1)), "asked of a time before the reception: not arrived");
        require(!arrived.commandFresh(t0), "... and is still not fresh");
        require(arrived.commandArrived(after(t0, .099)) && !arrived.commandArrived(after(t0, .101)),
                "arrived inside command_timeout of the reception, not at 0.101 s");
        arrived.updateRateCommand({true, {0, 1, 0}, .05}, after(t0, .5));   // received later, whatever its own stamp says
        require(arrived.commandArrived(after(t0, .55)) && !arrived.commandArrived(after(t0, .601)),
                "the arrival time follows the reception, not the command's stamp (0.05 s old)");
        bool refused_nan = false;
        try { arrived.updateRateCommand({true, {0, std::numeric_limits<double>::quiet_NaN(), 0}, 0}, after(t0, .7)); }
        catch (const std::invalid_argument &) { refused_nan = true; }
        require(refused_nan && !arrived.commandArrived(after(t0, .7)), "a rejected update is neither stored nor an arrival");
        // the bound is command_timeout, not los_timeout
        auto config = externalConfig();
        config.command_timeout = .3;
        Controller slower(config);
        slower.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        require(slower.commandFresh(t0 + std::chrono::milliseconds(299)) &&
                !slower.commandFresh(t0 + std::chrono::milliseconds(301)),
                "the freshness bound follows command_timeout");
    }

    void missionLawReasons()
    {
        // the reason comes out of the same locked step as the rates (the final check of 2026-12-29:
        // read under a second lock, a message landing in between could name the wrong one)
        using Law = Controller::MissionLaw;
        std::array<double, 3> rates{};
        const auto t0 = at(std::chrono::seconds(1000));
        Controller controller(externalConfig());
        require(controller.stepMissionLaw(rates, 0, .02, t0) == Law::OwnStale, "no message: stale");
        controller.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        require(controller.stepMissionLaw(rates, 0, .02, t0) == Law::External, "a fresh valid command: external");
        controller.updateRateCommand({false, {0, 1, 0}, 0}, t0);
        require(controller.stepMissionLaw(rates, 0, .02, t0) == Law::OwnInvalid,
                "a message that arrived and says valid = false: invalid");
        require(controller.stepMissionLaw(rates, 0, .02, after(t0, .101)) == Law::OwnStale,
                "... and stale once no message arrived within the timeout");
        controller.updateRateCommand({true, {0, 1, 0}, .095}, after(t0, .2));   // valid, 95 ms old by its own stamp at reception
        require(controller.stepMissionLaw(rates, 0, .02, after(t0, .2)) == Law::External, "fresh by a whisker: external");
        require(controller.stepMissionLaw(rates, 0, .02, after(t0, .21)) == Law::OwnStale,
                "a valid message that is old by its own stamp is stale, not 'invalid'");
        auto config = externalConfig();
        config.external_command = false;
        Controller off(config);
        off.updateRateCommand({false, {0, 1, 0}, 0}, after(t0, .3));
        require(off.stepMissionLaw(rates, 0, .02, after(t0, .3)) == Law::OwnStale,
                "with the switch off a message is not 'invalid': the command is not admitted at all");
        // stepMission is the yes/no of it
        Controller yesno(externalConfig());
        require(!yesno.stepMission(rates, 0, .02, t0), "stepMission: no");
        yesno.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        require(yesno.stepMission(rates, 0, .02, t0), "stepMission: yes");
        // the flag behind "arrived": no message ever, asked inside the timeout of the clock's epoch,
        // where the age alone could not tell
        require(!Controller(externalConfig()).commandArrived(at(std::chrono::milliseconds(50))),
                "before any command message, inside the timeout of the clock epoch: not arrived");
    }

    void missionStepTakesTheCommandWhileFresh()
    {
        const auto config = externalConfig();
        Controller controller(config), twin(config); // the twin: the own law from the very same rate state
        const auto t0 = at(std::chrono::seconds(1000));
        const apm_bridge::TargetLos target{true, .1, 0, 0, 0};
        const double slew = config.max_accel_dps2 * M_PI / 180.0 * .02;
        std::array<double, 3> rates{}, twin_rates{};
        for (int i = 0; i < 10; ++i)
        {
            const auto now = after(t0, .02 * i);
            controller.update(target, now);
            twin.update(target, now);
            controller.updateRateCommand({true, {0, -1, .5}, 0}, now);
            twin.updateRateCommand({true, {0, -1, .5}, 0}, now);
            require(controller.stepMission(rates, 0, .02, now), "fresh command: stepMission reports the external path");
            require(twin.stepMission(twin_rates, 0, .02, now) && rates == twin_rates, "twin state");
            const double expected = -std::min(1.0, slew * (i + 1));
            require(std::abs(rates[1] - expected) < 1e-12 && std::abs(rates[2] - std::min(.5, slew * (i + 1))) < 1e-12 &&
                    rates[0] == 0,
                    "the external rates: the command, each axis reached through its own slew");
        }
        require(rates[1] == -1.0 && rates[2] == .5, "no low-pass: exactly the command once the slew is past");
        // 0.101 s after the last update the command has expired: the own law, from the shared rate
        const auto later = after(t0, .02 * 9 + .101);
        controller.update(target, later);
        twin.update(target, later);
        require(!controller.stepMission(rates, 0, .02, later), "expired command: stepMission falls back to the own law");
        twin_rates = twin.step(0, .02, later);
        require(rates == twin_rates, "the fallback is this controller's own law from the shared rate state");
        const double alpha = -std::expm1(-.02 / config.filter_tau);
        require(std::abs(rates[1] - (-1 + alpha * (config.gain * .1 + 1))) < 1e-12 &&
                std::abs(rates[2] - (.5 * (1 - alpha))) < 1e-12,
                "the fallback step is the filtered own law (not the external path's zero deceleration)");
        // valid=false routes to the own law the same way
        controller.updateRateCommand({false, {0, 1, 0}, 0}, later);
        twin_rates = twin.step(0, .02, later);
        require(!controller.stepMission(rates, 0, .02, later) && rates == twin_rates,
                "valid=false: the own law, not a zero deceleration");
    }

    void externalStepLimits()
    {
        const auto config = externalConfig();
        const auto t0 = at(std::chrono::seconds(1000));
        const double radians = M_PI / 180.0;
        const double limit = config.max_rate_dps * radians;
        const double slew24 = config.max_accel_dps2 * radians * .024;
        const double slew20 = config.max_accel_dps2 * radians * .02;
        Controller controller(config);
        controller.updateRateCommand({true, {1, 1, 1}, 0}, t0);
        auto rates = controller.stepExternal(.024, t0, {false, true, false});
        require(rates[0] == 0 && rates[2] == 0, "stepExternal: absent axes read 0");
        require(std::abs(rates[1] - slew24) < 1e-12 && std::abs(slew24 - .377) < 1e-3,
                "stepExternal: from rest the first 24 ms step is the slew limit (0.377 rad/s at 900 deg/s^2)");
        Controller over(config);
        over.updateRateCommand({true, {30, 40, 0}, 0}, t0);
        for (int i = 0; i < 40; ++i)
            rates = over.stepExternal(.024, t0);
        require(std::abs(rates[0] - limit * 30 / 40) < 1e-9 && std::abs(rates[1] - limit) < 1e-9 && rates[2] == 0 &&
                std::abs(rates[0] / rates[1] - 30.0 / 40) < 1e-12,
                "stepExternal: an over-speed command keeps its axis ratios under max_rate ({30,40,0} -> {7.854,10.472,0})");
        Controller exact(config);
        exact.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        for (int i = 0; i < 3; ++i)
            rates = exact.stepExternal(.02, t0);
        require(std::abs(rates[1] - 3 * slew20) < 1e-12, "still on the slew before it completes");
        rates = exact.stepExternal(.02, t0);
        require(rates[1] == 1.0, "no low-pass: the rate is exactly the command from the step that completes the slew");
        rates = exact.stepExternal(.02, t0);
        require(rates[1] == 1.0, "no low-pass: and it stays exactly the command");
        // for contrast, the own law with the same desired value lags through filter_tau
        Controller lagging(config);
        lagging.update({true, .5, 0, 0, 0}, t0); // gain 2 x 0.5 rad = 1 rad/s, the same desired value
        std::array<double, 3> own{};
        for (int i = 0; i < 4; ++i)
            own = lagging.step(0, .02, t0, {false, true, false});
        require(own[1] > 0 && own[1] < .5, "for contrast: the own law's step with the same desired value is still below half after four steps");
        Controller half(config);
        half.updateRateCommand({true, {0, .5, 0}, 0}, t0);
        half.stepExternal(.02, t0);
        rates = half.stepExternal(.02, t0);
        require(rates[1] == .5, "no low-pass: a 0.5 rad/s command is exactly 0.5 from the step that completes the slew");
        // no longer fresh: decelerates to zero at the slew limit
        rates = exact.stepExternal(.02, t0 + std::chrono::milliseconds(101));
        require(std::abs(rates[1] - (1.0 - slew20)) < 1e-12, "stepExternal without a fresh command decelerates at the slew limit");
    }

    void rateCommandValidation()
    {
        Controller controller(externalConfig());
        const auto t0 = at(std::chrono::seconds(1000));
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        const double slew24 = externalConfig().max_accel_dps2 * M_PI / 180.0 * .024;
        controller.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        const auto rejects = [&](const apm_bridge::GimbalRateCommand &command, const char *what) {
            bool rejected = false;
            try { controller.updateRateCommand(command, t0 + std::chrono::milliseconds(20)); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, what);
        };
        rejects({true, {nan, 0, 0}, 0}, "a NaN roll rate was accepted");
        rejects({true, {0, inf, 0}, 0}, "an infinite pitch rate was accepted");
        rejects({true, {0, 0, -inf}, 0}, "an infinite yaw rate was accepted");
        rejects({true, {0, 1, 0}, -.001}, "a negative age was accepted");
        rejects({true, {0, 1, 0}, nan}, "a NaN age was accepted");
        rejects({true, {0, 1, 0}, inf}, "an infinite age was accepted");
        // a rejected update leaves the previous command in force: still fresh, still executed
        const auto now = t0 + std::chrono::milliseconds(30);
        require(controller.commandFresh(now), "a rejected update must leave the previous command fresh");
        const auto rates = controller.stepExternal(.024, now, {false, true, false});
        require(std::abs(rates[1] - slew24) < 1e-12 && rates[0] == 0 && rates[2] == 0,
                "a rejected update must leave the previous command executed (stepExternal)");
        std::array<double, 3> mission{};
        require(controller.stepMission(mission, 0, .024, now) && std::abs(mission[1] - 2 * slew24) < 1e-12,
                "a rejected update must leave the previous command executed (stepMission)");
    }

    void resetKeepsTheRateCommand()
    {
        const auto config = externalConfig();
        Controller controller(config);
        const auto t0 = at(std::chrono::seconds(1000));
        std::array<double, 3> rates{};
        for (int i = 0; i < 7; ++i)
        {
            const auto now = after(t0, .02 * i);
            controller.updateRateCommand({true, {0, 2, 0}, 0}, now); // refreshed as the node does
            rates = controller.stepExternal(.02, now);
        }
        require(rates[1] == 2.0, "run to the 2 rad/s command");
        controller.reset();
        const auto later = after(t0, .02 * 7); // 0.02 s after the last command
        require(controller.commandFresh(later), "reset() keeps the command");
        rates = controller.stepExternal(.01, later);
        require(std::abs(rates[1] - config.max_accel_dps2 * M_PI / 180.0 * .01) < 1e-12 && rates[0] == 0 && rates[2] == 0,
                "after reset the external step slews from 0: 0.157 rad/s over 10 ms");
        std::array<double, 3> mission{};
        require(controller.stepMission(mission, 0, .01, later) &&
                std::abs(mission[1] - 2 * config.max_accel_dps2 * M_PI / 180.0 * .01) < 1e-12,
                "and stepMission resumes the kept command the same way");
    }

    void externalAndOwnLawsShareTheRateState()
    {
        const auto config = externalConfig();
        const auto t0 = at(std::chrono::seconds(1000));
        const double slew = config.max_accel_dps2 * M_PI / 180.0 * .02;
        const double alpha = -std::expm1(-.02 / config.filter_tau);
        for (const double command : {2.0, 3.0})
        {
            Controller controller(config), twin(config);
            std::array<double, 3> rates{}, twin_rates{};
            for (int i = 0; i < 20; ++i)
            {
                const auto now = after(t0, .02 * i);
                controller.updateRateCommand({true, {0, command, 0}, 0}, now);
                twin.updateRateCommand({true, {0, command, 0}, 0}, now);
                controller.stepMission(rates, 0, .02, now);
                twin.stepMission(twin_rates, 0, .02, now);
            }
            require(rates[1] == command && rates == twin_rates, "external: at the command");
            const auto later = after(t0, .02 * 19 + .101); // expired
            require(!controller.stepMission(rates, 0, .02, later), "expired: the own law");
            twin_rates = twin.step(0, .02, later);
            require(rates == twin_rates, "the own law continues from the external rate (shared rate_)");
            require(std::abs(rates[1] - command) <= slew + 1e-12,
                    "the first own-law step changes the rate by no more than the slew limit");
            const double expected = command - std::min(command * alpha, slew);
            require(std::abs(rates[1] - expected) < 1e-12,
                    "the first own-law step is the filtered step, or the slew limit where the filter asks for more");
            for (int i = 0; i < 400; ++i)
                controller.stepMission(rates, 0, .02, later);
            require(std::abs(rates[1]) < 1e-5, "the target-less own law decays to zero");
        }
    }

    void externalStepValidation()
    {
        Controller controller(externalConfig());
        const auto t0 = at(std::chrono::seconds(1000));
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double inf = std::numeric_limits<double>::infinity();
        controller.updateRateCommand({true, {0, 1, 0}, 0}, t0);
        std::array<double, 3> rates{};
        for (const double dt : {0.0, -.01, nan, inf})
        {
            bool rejected = false;
            try { controller.stepExternal(dt, t0); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "stepExternal accepted an invalid dt");
            rejected = false;
            try { controller.stepMission(rates, 0, dt, t0); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "stepMission accepted an invalid dt");
        }
        for (const double roll_error : {nan, inf, -inf})
        {
            bool rejected = false;
            try { controller.stepMission(rates, roll_error, .02, t0); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "stepMission accepted a non-finite roll error");
        }
        require(controller.stepExternal(.02, t0)[1] == externalConfig().max_accel_dps2 * M_PI / 180.0 * .02,
                "a rejected step must not touch the rate state");
    }

    void commandTimeoutValidation()
    {
        for (const double timeout : {0.0, -.1, std::numeric_limits<double>::quiet_NaN(),
                                     std::numeric_limits<double>::infinity()})
        {
            auto config = externalConfig();
            config.command_timeout = timeout;
            bool rejected = false;
            try { config.validate(); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "validate() accepted an invalid command_timeout");
            rejected = false;
            try { Controller controller(config); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "a controller was built with an invalid command_timeout");
        }
        apm_bridge::GimbalTrackingConfig defaults;
        defaults.validate();
        require(!defaults.external_command && defaults.command_timeout == .1,
                "the C++ default: the external command off, its timeout 0.1 s");
    }
}

int main()
{
    try
    {
        modes();
        rates();
        sphericalRateMapping();
        noisyRateFeedforward();
        angleTrajectories();
        std::cout << "PASS: gimbal states, zero-centered MISSION, feedforward, timeout, filtering and rate limits\n";
        // The guidance node's rate command: its own process of pins (kept after the existing
        // tests so that nothing above changes order or timing).
        externalCommandSwitchOff();
        rateCommandFreshness();
        missionStepTakesTheCommandWhileFresh();
        externalStepLimits();
        rateCommandValidation();
        resetKeepsTheRateCommand();
        externalAndOwnLawsShareTheRateState();
        externalStepValidation();
        commandTimeoutValidation();
        missionLawReasons();
        std::cout << "PASS: guidance rate command: switch, freshness bounds, stepMission/stepExternal selection, "
                     "axis ratios, slew, no low-pass, validation, reset and the shared rate state\n";
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
