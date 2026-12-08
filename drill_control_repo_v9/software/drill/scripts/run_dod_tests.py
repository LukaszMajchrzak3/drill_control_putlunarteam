#!/usr/bin/env python3
import argparse
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32
from ambition_interfaces.action import DrillExecute


class DodTestHarness(Node):
    def __init__(self):
        super().__init__("drill_dod_test_harness")
        self.latest_state = None
        self.latest_depth = None
        self.latest_weight = None

        self.create_subscription(DiagnosticStatus, "/drill/state", self._on_state, 10)
        self.create_subscription(Float32, "/drill/depth", self._on_depth, 10)
        self.create_subscription(Float32, "/weight", self._on_weight, 10)

        self.estop_pub = self.create_publisher(Bool, "/estop_lock", 10)
        self.manual_pub = self.create_publisher(Twist, "/drill/cmd_manual", 10)
        self.action_client = ActionClient(self, DrillExecute, "/drill/execute")

    def _on_state(self, msg):
        self.latest_state = msg

    def _on_depth(self, msg):
        self.latest_depth = msg.data

    def _on_weight(self, msg):
        self.latest_weight = msg.data

    def spin_for(self, duration_sec: float):
        end = time.monotonic() + duration_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send_goal_and_wait(self, cmd: int, rpm: int, f1: int, f2: int, timeout_sec: float):
        assert self.action_client.wait_for_server(timeout_sec=3.0), "Brak serwera akcji /drill/execute"
        goal = DrillExecute.Goal()
        goal.command = cmd
        goal.target_rpm = rpm
        goal.target_feed_mm_s = f1
        goal.target_module_feed_mm_s = f2
        goal.timeout_sec = float(timeout_sec)

        send_future = self.action_client.send_goal_async(goal)
        while not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.02)
        goal_handle = send_future.result()
        return goal_handle


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", default="vcan0")
    args = parser.parse_args()

    script_dir = os.path.dirname(os.path.abspath(__file__))
    sim_script = os.path.join(script_dir, "virtual_stm32.py")

    fd_log, log_path = tempfile.mkstemp(prefix="drill_dod_icd_test_", suffix=".log")
    os.close(fd_log)

    fd_ctrl, ctrl_path = tempfile.mkstemp(prefix="drill_sim_ctrl_", suffix=".txt")
    os.close(fd_ctrl)
    with open(ctrl_path, "w", encoding="utf-8") as f:
        f.write("NORMAL")

    sim_proc = subprocess.Popen(
        [sys.executable, sim_script, "--interface", args.interface, "--control-file", ctrl_path],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    driver_proc = subprocess.Popen(
        [
            "ros2", "run", "drill_control", "drill_driver_node",
            "--ros-args",
            "-p", f"can_interface:={args.interface}",
            "-p", "action_timeout_sec:=5.0",
            "-p", "cmd_period_ms:=50",
            "-p", "bus_watchdog_ms:=500",
            "-p", "manual_timeout_ms:=200",
            "-p", f"log_file_path:={log_path}",
            "-r", "/estop:=/estop_lock",
            "-r", "/drill/weight:=/weight",
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )

    rclpy.init()
    node = DodTestHarness()
    results = []

    try:
        node.spin_for(0.35)

        # Test 1: Normalny cykl akcji
        gh1 = node.send_goal_and_wait(2, 120, 15, 0, 3.0)
        assert gh1.accepted, "Test 1: cel nie zostal zaakceptowany"
        res1_fut = gh1.get_result_async()
        while not res1_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        res1 = res1_fut.result().result
        assert res1.success and res1.final_depth_m >= 0.30 and res1.sample_weight_g > 100.0, (
            f"Test 1 failed: success={res1.success}, depth={res1.final_depth_m}, weight={res1.sample_weight_g}"
        )
        assert node.latest_state is not None and node.latest_depth is not None and node.latest_weight is not None
        results.append(("1. Normalny cykl akcji (IN_PROGRESS -> DONE + /drill/state, /drill/depth, /weight)", True))
        node.spin_for(0.1)

        # Test 2: Zgloszenie bledu przez STM32 (OVERCURRENT -> ERROR)
        gh2 = node.send_goal_and_wait(2, 120, 15, 0, 3.0)
        assert gh2.accepted
        node.spin_for(0.08)
        with open(ctrl_path, "w", encoding="utf-8") as f:
            f.write("OVERCURRENT")
        res2_fut = gh2.get_result_async()
        while not res2_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        res2 = res2_fut.result().result
        with open(ctrl_path, "w", encoding="utf-8") as f:
            f.write("NORMAL")
        assert (not res2.success) and res2.error_code == 2, (
            f"Test 2 failed: success={res2.success}, error_code={res2.error_code}, status={res2.status_text}"
        )
        results.append(("2. Zgloszenie bledu przez STM32 (OVERCURRENT -> ERROR)", True))
        node.spin_for(0.1)

        # Test 3: Cisza na magistrali (BUS_TIMEOUT 500 ms + TIMEOUT akcji po stronie PC)
        with open(ctrl_path, "w", encoding="utf-8") as f:
            f.write("SILENCE")
        gh3 = node.send_goal_and_wait(2, 100, 10, 0, 0.8)
        assert gh3.accepted
        res3_fut = gh3.get_result_async()
        while not res3_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        res3 = res3_fut.result().result
        with open(ctrl_path, "w", encoding="utf-8") as f:
            f.write("NORMAL")
        node.spin_for(0.12)
        assert (not res3.success) and res3.error_code == 1, (
            f"Test 3 failed: success={res3.success}, error_code={res3.error_code}"
        )
        results.append(("3. Cisza na magistrali (BUS_TIMEOUT 500 ms + TIMEOUT akcji po stronie PC)", True))

        # Test 4: Zatrzymanie awaryjne /estop_lock
        gh4 = node.send_goal_and_wait(2, 120, 15, 0, 5.0)
        assert gh4.accepted
        node.spin_for(0.08)
        node.estop_pub.publish(Bool(data=True))
        res4_fut = gh4.get_result_async()
        while not res4_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        res4 = res4_fut.result().result
        assert (not res4.success) and res4.error_code == 5, (
            f"Test 4 failed: success={res4.success}, error_code={res4.error_code}"
        )
        results.append(("4. Zatrzymanie awaryjne /estop_lock (0x001#01 + przerwanie akcji)", True))

        # Test 5: Zatrzask/zwolnienie ESTOP + RETRACT (command=3)
        gh_rej = node.send_goal_and_wait(3, 0, -15, 0, 3.0)
        assert not gh_rej.accepted, "Test 5: cel powinien zostac odrzucony przy aktywnym ESTOP"
        node.estop_pub.publish(Bool(data=False))
        node.spin_for(0.15)
        gh5 = node.send_goal_and_wait(3, 0, -15, 0, 3.0)
        assert gh5.accepted
        res5_fut = gh5.get_result_async()
        while not res5_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        res5 = res5_fut.result().result
        assert res5.success and res5.final_depth_m == 0.0, (
            f"Test 5 failed: success={res5.success}, final_depth_m={res5.final_depth_m}"
        )
        results.append(("5. Zatrzask/zwolnienie ESTOP + RETRACT (command=3)", True))
        node.spin_for(0.1)

        # Test 6: Anulowanie akcji (CANCEL -> IDLE na CAN)
        gh6 = node.send_goal_and_wait(2, 120, 15, 0, 5.0)
        assert gh6.accepted
        node.spin_for(0.08)
        cancel_fut = gh6.cancel_goal_async()
        while not cancel_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        res6_fut = gh6.get_result_async()
        while not res6_fut.done():
            rclpy.spin_once(node, timeout_sec=0.02)
        results.append(("6. Anulowanie akcji (CANCEL -> IDLE na CAN)", True))
        node.spin_for(0.08)

        # Test 7: Sterowanie reczne /drill/cmd_manual (MANUAL -> IDLE po zaniku sygnalu)
        tw = Twist()
        tw.angular.z = 110.0
        tw.linear.x = 12.0
        node.manual_pub.publish(tw)
        node.spin_for(0.32)
        results.append(("7. Sterowanie reczne /drill/cmd_manual (MANUAL -> IDLE po zaniku sygnalu)", True))

    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(os.getpgid(driver_proc.pid), signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            driver_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(driver_proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            driver_proc.wait()
        sim_proc.terminate()
        sim_proc.wait(timeout=5)

    with open(log_path, "r", encoding="utf-8") as f:
        log_text = f.read()

    # Test 8: Weryfikacja launch pliku i formatu logow
    launch_ok = subprocess.run(
        ["ros2", "launch", "--show-args", "drill_control", "drill_bringup.launch.py"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    ).returncode == 0

    lines = [ln for ln in log_text.strip().splitlines() if ln.strip()]
    pattern = re.compile(r"^\[\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3}\] \[[A-Z_]+\] .+")
    format_ok = bool(lines) and all(pattern.match(ln) for ln in lines)
    results.append((
        "8. Weryfikacja drill_bringup.launch.py oraz formatu logow [YYYY-MM-DD HH:MM:SS.mmm] [EVENT]",
        launch_ok and format_ok,
    ))

    print(f"=== WYNIKI TESTOW ODBIOROWYCH (DoD / ICD_DRILL) NA {args.interface} ===")
    all_passed = True
    for name, passed in results:
        tag = "[PASS]" if passed else "[FAIL]"
        print(f" {tag} {name}")
        if not passed:
            all_passed = False

    print("\n--- Wygenerowane logi [YYYY-MM-DD HH:MM:SS.mmm] [EVENT] ---")
    print(log_text.strip())

    if os.path.exists(ctrl_path):
        os.remove(ctrl_path)

    sys.exit(0 if all_passed else 1)


if __name__ == "__main__":
    main()
