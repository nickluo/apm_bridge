// Client::stopCli(): the CLI of the custom link stops while the link's own threads keep running.
// The node's destructor calls it before it joins the thread that may be blocked in cliCommand(),
// so that an unanswered request (the FC silent) does not hold the exit for cli.timeout_s.
//
//   custom_link_cli_stop_test
//
// A FakeTransport replaces the serial/TCP link: isOpen() is true from the start, so the reader
// thread marks the link up at once; everything the client writes is kept, and frames pushed onto
// its downlink are read back by the client like FC frames.
//   control   an unanswered request really waits for its timeout ("timeout" after the whole of it)
//   1         a request in flight returns the moment stopCli() is called, with "client stopping"
//             (a time-sync frame sits in front of it on the uplink: the scanner must skip it)
//   2         after stopCli() a new request returns at once with the same error and nothing is
//             written to the link; the link itself is still up
//   3         start() after stop() lets the CLI run again: a request is written and the FC's
//             answer comes back through the client
#include "custom_link/client.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace
{
    using namespace custom_link;
    using namespace custom_link::protocol;
    using Clock = std::chrono::steady_clock;

    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    long long msSince(Clock::time_point t0)
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count();
    }

    void waitUp(const Client &client)
    {
        const auto t0 = Clock::now();
        while (!client.isUp())
        {
            require(msSince(t0) < 2000, "the link did not come up");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    class FakeTransport final : public Transport
    {
    public:
        bool open() override { return true; }
        void close() override {}
        bool isOpen() const override { return true; }
        std::string description() const override { return "fake"; }

        int read(uint8_t *buf, int n, std::chrono::milliseconds timeout) override
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (downlink_.empty() && !changed_.wait_for(lock, timeout, [this] { return !downlink_.empty(); }))
                return 0;                                   // timeout: nothing arrived
            const int got = std::min<int>(n, static_cast<int>(downlink_.size()));
            std::memcpy(buf, downlink_.data(), static_cast<size_t>(got));
            downlink_.erase(0, static_cast<size_t>(got));
            return got;
        }

        bool write(const uint8_t *bytes, int size) override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            uplink_.append(reinterpret_cast<const char *>(bytes), static_cast<size_t>(size));
            changed_.notify_all();
            return true;
        }

        // A frame as if the client had written it (a time-sync request of the sender thread): the
        // uplink scanner has to walk past it to find the CLI requests.
        void injectUplinkFrame(uint8_t msgId, uint8_t seq)
        {
            uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 7, 8};
            uint8_t frame[kFrameMax];
            const uint8_t len = encode(msgId, seq, payload, sizeof(payload), frame, sizeof(frame));
            require(len > 0, "encode of an injected uplink frame");
            std::lock_guard<std::mutex> lock(mutex_);
            uplink_.append(reinterpret_cast<const char *>(frame), len);
            changed_.notify_all();
        }

        void pushDownlink(const uint8_t *bytes, int size)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            downlink_.append(reinterpret_cast<const char *>(bytes), static_cast<size_t>(size));
            changed_.notify_all();
        }

        // The first CLI request frame (0x24) that begins at or after byte `from` of the uplink,
        // waited for up to timeoutMs; false when none came.
        bool waitForCliRequest(size_t from, PayloadCliReq *request, int timeoutMs)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            return changed_.wait_for(lock, std::chrono::milliseconds(timeoutMs),
                                     [&] { return findCliRequest(from, request); });
        }

        size_t uplinkSize()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return uplink_.size();
        }

        std::mutex mutex_;
        std::condition_variable changed_;
        std::string uplink_;
        std::string downlink_;
        uint8_t sync0_ = 0, sync1_ = 0;

        // Called with the mutex held
        bool findCliRequest(size_t from, PayloadCliReq *request)
        {
            const auto *data = reinterpret_cast<const uint8_t *>(uplink_.data());
            for (size_t i = 0; i + kFrameOverhead <= uplink_.size();)
            {
                if (data[i] != sync0_ || data[i + 1] != sync1_)
                {
                    ++i;
                    continue;
                }
                const uint8_t len = data[i + 3];
                if (i + kFrameOverhead + len > uplink_.size())
                    break;                                  // frame not complete yet
                if (i >= from && data[i + 2] == MSG_HOST_CLI && len >= 4)
                {
                    std::memset(request, 0, sizeof(*request));
                    std::memcpy(request, data + i + 5, std::min<size_t>(len, sizeof(*request)));
                    return true;
                }
                i += kFrameOverhead + len;
            }
            return false;
        }

        size_t cliRequestsFrom(size_t from)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            size_t n = 0;
            PayloadCliReq request;
            size_t i = from;
            while (findCliRequest(i, &request))
            {
                ++n;
                ++i;                                       // past this frame's first byte
            }
            return n;
        }
    };
} // namespace

int main()
{
    try
    {
        auto transport = std::make_unique<FakeTransport>();
        FakeTransport *fake = transport.get();
        // the frame sync bytes, from the protocol's own encoder
        {
            uint8_t frame[kFrameMax];
            uint8_t payload[4] = {1, 2, 3, 4};
            require(encode(MSG_HOST_TIMESYNC, 0, payload, sizeof(payload), frame, sizeof(frame)) > 0,
                    "encode of a reference frame");
            fake->sync0_ = frame[0];
            fake->sync1_ = frame[1];
        }
        Client client(std::move(transport));
        client.start();
        waitUp(client);

        // control: with the FC silent a request waits for the whole of its timeout
        {
            const auto t0 = Clock::now();
            const Client::CliResult r = client.cliCommand(CLI_CMD_GET, "no_answer", 0.2);
            require(!r.ok && r.error == "timeout", "control: an unanswered request times out");
            require(msSince(t0) >= 190, "control: the wait lasted the timeout");
        }

        // 1. a request in flight returns the moment the CLI stops
        {
            const size_t mark = fake->uplinkSize();
            Client::CliResult result;
            std::atomic<bool> returned{false};
            fake->injectUplinkFrame(MSG_HOST_TIMESYNC, 7);
            std::thread caller([&] { result = client.cliCommand(CLI_CMD_GET, "motor_idle", 5.0); returned.store(true); });
            PayloadCliReq request{};
            require(fake->waitForCliRequest(mark, &request, 2000), "1: the request reached the link");
            require(request.cmd == CLI_CMD_GET && std::string(request.args) == "motor_idle", "1: the request on the wire");
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            require(!returned.load(), "1: the caller is still waiting (the FC is silent)");
            const auto t0 = Clock::now();
            client.stopCli();
            caller.join();
            require(!result.ok && result.error == "client stopping", "1: the pending request fails with 'client stopping'");
            const long long waited = msSince(t0);
            require(waited < 1000, "1: it returned at once, not after the 5 s timeout");
            std::cout << "in flight: returned " << waited << " ms after stopCli (timeout 5 s)\n";
        }

        // 2. after the stop: no request reaches the link; the link itself is untouched
        {
            const size_t mark = fake->uplinkSize();
            const auto t0 = Clock::now();
            const Client::CliResult r = client.cliCommand(CLI_CMD_GET, "failsafe_delay", 5.0);
            require(!r.ok && r.error == "client stopping", "2: a request after the stop is refused");
            require(msSince(t0) < 100, "2: refused at once");
            require(fake->cliRequestsFrom(mark) == 0, "2: nothing was written to the link");
            require(client.isUp(), "2: the link is still up");
        }

        // 3. start() after stop(): the CLI runs again, a request is answered through the client
        {
            client.stop();
            client.start();
            waitUp(client);
            const size_t mark = fake->uplinkSize();
            Client::CliResult result;
            fake->injectUplinkFrame(MSG_HOST_TIMESYNC, 9);
            std::thread caller([&] { result = client.cliCommand(CLI_CMD_GET, "failsafe_delay", 5.0); });
            PayloadCliReq request{};
            const bool seen = fake->waitForCliRequest(mark, &request, 2000);
            if (seen)
            {
                const std::string text = "failsafe_delay = 15";
                uint8_t payload[kMaxPayload];
                std::memset(payload, 0, sizeof(payload));
                std::memcpy(payload + 0, &request.req_id, 2);                    // echoed request id
                const auto total = static_cast<uint16_t>(text.size());
                const uint16_t offset = 0;
                std::memcpy(payload + 2, &total, 2);
                std::memcpy(payload + 4, &offset, 2);
                payload[6] = CLI_STATUS_OK;
                payload[7] = 0;                                                    // no MORE
                std::memcpy(payload + 8, text.data(), text.size());
                uint8_t frame[kFrameMax];
                const uint8_t len = encode(MSG_FC_CLI, 1, payload, static_cast<uint8_t>(8 + text.size()),
                                           frame, sizeof(frame));
                require(len > 0, "3: encode of the answer");
                fake->pushDownlink(frame, len);
            }
            caller.join();
            require(seen, "3: the request reached the link after start()");
            require(result.ok && result.status == CLI_STATUS_OK && result.text == "failsafe_delay = 15",
                    "3: the answer came back through the client");
        }
        client.stop();
        std::cout << "custom_link_cli_stop_test: ALL PASS\n";
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
