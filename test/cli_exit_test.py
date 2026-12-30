"""The bridge's exit must not wait for a CLI request that is in flight.

The CLI worker thread blocks in Client::cliCommand until the FC answers or cli.timeout_s passes.
On SIGINT the node's destructor used to join that thread first, so while a request was unanswered
the process stayed alive until that request timed out (cli.timeout_s, 3 s by default). The
destructor now stops the client's CLI first ("client stopping"): the pending request fails at
once, the worker returns, the node exits.

Each case drives the real bridge binary against a fake FC that never answers one request, waits
until the FC has received that request (so it is in flight), sends SIGINT and measures how long
the process lives afterwards. With cli.timeout_s at 5 s the exit must come well within 2.5 s
(about 0.16 s on the development machine); against the destructor before the fix every case takes
the rest of the request's timeout. The three requests the worker can be blocked on:
  motor_idle query   the read the node sends when the link comes up
  /fpv/cli request   a service call the worker is waiting on
  connect-time bind  cli.bind_rx_on_connect's bind_rx
A request the stop aborts is not a failure: the node must not log the motor_idle or bind failure
warning for it either.

Usage (ctest registers it and sets APM_BRIDGE_TEST_BINARY):
    APM_BRIDGE_TEST_BINARY=<built custom_link_bridge_node> python3 -m pytest test/cli_exit_test.py
"""

import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import time

import pytest

from cli_service_test import CL_CLI_CMD_BIND_RX, CL_CLI_CMD_GET, FakeFc
from sitl_odometry_test import encode

CLI_TIMEOUT_S = 5.0          # far above the exit bound below; the default is 3
EXIT_BOUND_S = 2.5          # the node must be gone well before the request could time out
CASES = ["motor_idle query", "/fpv/cli request", "connect-time bind"]


class OneBlackHole(FakeFc):
    """FakeFc with switches that leave the motor_idle query (sent when the link comes up) and/or
    the bind request unanswered; every other request is answered as FakeFc answers it."""

    def __init__(self, connection, blackhole_idle=False, blackhole_bind=False):
        super().__init__(connection)
        self.blackhole_idle = blackhole_idle
        self.blackhole_bind = blackhole_bind

    def handle_cli(self, payload):
        req_id = struct.unpack_from("<H", payload, 0)[0]
        cmd = payload[2]
        args = payload[4:].split(b"\x00", 1)[0].decode(errors="replace")
        if (self.blackhole_idle and "motor_idle" in args) or (self.blackhole_bind and cmd == CL_CLI_CMD_BIND_RX):
            # never answered: the worker waits for the full timeout. Recorded where the tests look.
            self.rx_cli.append((req_id, cmd, args))
            if cmd == CL_CLI_CMD_BIND_RX:
                self.bind_requests.append((req_id, args))
            return
        super().handle_cli(payload)


@pytest.mark.parametrize("in_flight", CASES)
def test_exit_does_not_wait_for_a_cli_request_in_flight(tmp_path, monkeypatch, in_flight):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(60 + os.getpid() % 15))
    binary = Path(os.environ.get("APM_BRIDGE_TEST_BINARY",
                  Path(__file__).resolve().parents[3] / "build/apm_bridge/custom_link_bridge_node"))
    assert binary.is_file(), f"Build the bridge first: {binary}"

    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen()
    server.settimeout(5)
    process = connection = fc = None
    log_path = tmp_path / "bridge.log"
    try:
        extra_args = ["-p", "cli.bind_rx_on_connect:=true"] if in_flight == "connect-time bind" else []
        with log_path.open("w") as log:
            process = subprocess.Popen([
                str(binary), "--ros-args", "-p", "link.transport:=tcp",
                "-p", f"link.tcp_port:={server.getsockname()[1]}",
                "-p", f"cli.timeout_s:={CLI_TIMEOUT_S}", *extra_args,
            ], stdout=log, stderr=subprocess.STDOUT)
            connection = server.accept()[0]
            connection.setblocking(False)
            fc = OneBlackHole(connection, blackhole_idle=in_flight == "motor_idle query",
                              blackhole_bind=in_flight == "connect-time bind")

            def pump(duration):
                """FC frames keep the link up; the black-holed request is never answered."""
                deadline = time.monotonic() + duration
                while time.monotonic() < deadline:
                    assert process.poll() is None, log_path.read_text()
                    fc.pump()
                    connection.sendall(encode(0x11, struct.pack(
                        "<IIih16HB", round(time.monotonic() * 1e6) & 0xFFFFFFFF, 101325, 200, 2000,
                                            *([1500] * 16), 87)))
                    time.sleep(0.005)

            def wait_for(predicate, what, timeout=10.0):
                deadline = time.monotonic() + timeout
                while not predicate():
                    assert time.monotonic() < deadline, f"{what} did not happen\n{log_path.read_text()}"
                    pump(0.02)

            if in_flight == "motor_idle query":
                # the link-up query is the request in flight
                wait_for(lambda: any(args == "motor_idle" for _, _, args in fc.rx_cli),
                         "the motor_idle query on link-up")
            elif in_flight == "connect-time bind":
                # cli.bind_rx_on_connect: the bind goes out when the link comes up, before the
                # motor_idle read (queued behind it, never sent)
                wait_for(lambda: len(fc.bind_requests) >= 1, "the bind request on link-up")
            else:
                # the link-up query is answered; the request in flight is a /fpv/cli GET the FC
                # black-holes (its args contain "timeout"), nothing queued in front of it
                wait_for(lambda: "u_idle" in log_path.read_text(), "the motor_idle read-back")
                import rclpy
                from rclpy.context import Context
                from rclpy.executors import SingleThreadedExecutor
                from rclpy.node import Node
                from quadrotor_msgs.srv import CliCommand
                context = Context()
                rclpy.init(context=context)
                node = Node("cli_exit_test", context=context)
                executor = SingleThreadedExecutor(context=context)
                executor.add_node(node)
                cli = node.create_client(CliCommand, "/fpv/cli")
                try:
                    wait_for(cli.service_is_ready, "the /fpv/cli service")
                    request = CliCommand.Request()
                    request.cmd, request.args = CL_CLI_CMD_GET, "failsafe_delay_timeout"
                    cli.call_async(request)
                    executor.spin_once(timeout_sec=0.05)
                    wait_for(lambda: any(args == request.args for _, _, args in fc.rx_cli),
                             "the /fpv/cli request on the wire")
                finally:
                    executor.shutdown()
                    node.destroy_node()
                    rclpy.shutdown(context=context)

            # in flight: the FC has the request and will never answer it
            t_sig = time.monotonic()
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=EXIT_BOUND_S)
            except subprocess.TimeoutExpired:
                pytest.fail(f"still alive {EXIT_BOUND_S:.1f} s after SIGINT with a CLI request in flight "
                            f"({in_flight}; cli.timeout_s {CLI_TIMEOUT_S})\n{log_path.read_text()}")
            elapsed = time.monotonic() - t_sig
        log_text = log_path.read_text()
        assert process.returncode == 0, (process.returncode, log_text[-2000:])
        assert "FATAL" not in log_text and "process has died" not in log_text, log_text[-2000:]
        # a request the stop aborted is not a failed read or pairing: no failure warning for it
        assert "Reading FC motor_idle via CLI failed" not in log_text, log_text[-2000:]
        assert "RX bind on connect failed" not in log_text, log_text[-2000:]
        assert elapsed < EXIT_BOUND_S
        print(f"exit {elapsed:.2f} s after SIGINT with a CLI request in flight ({in_flight})")
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if connection is not None:
            connection.close()
        server.close()
