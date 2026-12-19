#!/usr/bin/env python3
"""Zestaw testów odbiorowych DoD zgodny z ICD_DRILL v1.0 (FROZEN) na interfejsie vcan0."""
import argparse
import os
import re
import signal
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32
from drill_control.action import DrillExecute

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x000007FF

CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)

EXPECTED_DLCS = {
    0x001: 1,
    0x201: 6,
    0x210: 8,
    0x211: 6,
}

REQUIRED_DIAG_KEYS = {
    "state",
    "seq_id",
    "error_code",
    "limit_top",
    "limit_bottom",
    "current_ma",
    "depth_m",
    "sample_weight_g",
    "motor_temp_c",
}


def write_mode_atomic(path: str, mode: str) -> None:
    tmp_path = f"{path}.tmp"
    with open(tmp_path, "w", encoding="utf-8") as f:
        f.write(mode)
    os.replace(tmp_path, path)


class CanSniffer:
    def __init__(self, iface: str):
        self.iface = iface
        self.running = True
        self.frames = []  # (monotonic_ts, can_id, dlc, data_bytes)
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.settimeout(0.05)
        self.sock.bind((iface,))
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.sock.close()

    def _loop(self):
        while self.running:
            try:
                raw = self.sock.recv(CAN_FRAME_SIZE)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(raw) < CAN_FRAME_SIZE:
                continue
            raw_id, dlc, data = struct.unpack(CAN_FRAME_FMT, raw)
            if raw_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG):
                continue
            can_id = raw_id & CAN_SFF_MASK
            dlc = min(dlc, 8)
            with self.lock:
                self.frames.append((time.monotonic(), can_id, dlc, data[:dlc]))

    def snapshot(self):
        with self.lock:
            return list(self.frames)


class DodTestHarness(Node):
    def __init__(self):
        super().__init__("drill_dod_test_harness")
        self.latest_state = None
        self.latest_depth = None
        self.latest_weight = None
        self.seen_in_progress_feedback = False
        self.feedback_seq_ids = set()
        self.seen_bus_timeout_state = False

        self.create_subscription(DiagnosticStatus, "/drill/state", self._on_state, 10)
        self.create_subscription(Float32, "/drill/depth", self._on_depth, 10)
        self.create_subscription(Float32, "/drill/weight", self._on_weight, 10)

        self.estop_pub = self.create_publisher(Bool, "/estop", 10)
        self.manual_pub = self.create_publisher(Twist, "/drill/cmd_manual", 10)
        self.action_client = ActionClient(self, DrillExecute, "/drill/execute")

    def _on_state(self, msg):
        self.latest_state = msg
        if msg.message == "BUS_TIMEOUT" and msg.level == DiagnosticStatus.ERROR:
            self.seen_bus_timeout_state = True

    def _on_depth(self, msg):
        self.latest_depth = msg.data

    def _on_weight(self, msg):
        self.latest_weight = msg.data

    def _on_feedback(self, feedback_msg):
        if feedback_msg.feedback.status == 1:  # IN_PROGRESS
            self.seen_in_progress_feedback = True
            self.feedback_seq_ids.add(feedback_msg.feedback.seq_id)

    def spin_for(self, duration_sec: float):
        end = time.monotonic() + duration_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for_future(self, fut, timeout_sec: float, label: str):
        deadline = time.monotonic() + timeout_sec
        while not fut.done():
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Timeout ({timeout_sec:.1f} s) w oczekiwaniu na: {label}")
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result()

    def send_goal(self, cmd: int, rpm: int, feed_mm_s: int, timeout_sec: float, track_fb: bool = False):
        assert self.action_client.wait_for_server(timeout_sec=3.0), "Brak serwera akcji /drill/execute"
        goal = DrillExecute.Goal()
        goal.command = cmd
        goal.target_rpm = rpm
        goal.target_feed_mm_s = feed_mm_s
        goal.timeout_sec = float(timeout_sec)

        cb = self._on_feedback if track_fb else None
        send_future = self.action_client.send_goal_async(goal, feedback_callback=cb)
        return self.wait_for_future(send_future, 3.0, f"akceptacja celu cmd={cmd}")


def _new_stderr_log(prefix: str):
    """Plik na stderr procesu potomnego.

    Stderr zapisujemy na dysk, a nie do subprocess.PIPE: pipe był czytany dopiero po
    zakończeniu testów, więc po zapełnieniu bufora (64 KiB) proces mógł się zablokować
    w trakcie testu i objawiałby się fałszywymi timeoutami.
    """
    fd, path = tempfile.mkstemp(prefix=prefix, suffix=".log")
    return os.fdopen(fd, "wb"), path


def _read_tail(path: str, max_bytes: int = 4000) -> str:
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - max_bytes))
            return f.read().decode("utf-8", errors="replace").strip()
    except OSError:
        return ""


def _print_stderr_tail(name: str, path: str) -> None:
    text = _read_tail(path)
    if text:
        print(f"[{name} stderr: {path}]\n{text}", file=sys.stderr)


def _terminate_proc_group(proc) -> None:
    """Kończy proces wraz z jego grupą: SIGINT, po 5 s SIGKILL."""
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait(timeout=5)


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
    write_mode_atomic(ctrl_path, "NORMAL")

    sim_err_fh, sim_err_path = _new_stderr_log("drill_sim_stderr_")
    driver_err_fh, driver_err_path = _new_stderr_log("drill_driver_stderr_")

    sniffer = None
    sim_proc = None
    driver_proc = None
    node = None
    rclpy_started = False
    results = []

    try:
        sniffer = CanSniffer(args.interface)
        sniffer.start()

        sim_proc = subprocess.Popen(
            [sys.executable, sim_script, "--interface", args.interface, "--control-file", ctrl_path],
            stdout=subprocess.DEVNULL,
            stderr=sim_err_fh,
            start_new_session=True,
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
            ],
            stdout=subprocess.DEVNULL,
            stderr=driver_err_fh,
            start_new_session=True,
        )

        rclpy.init()
        rclpy_started = True
        node = DodTestHarness()

        node.spin_for(0.65)
        if sim_proc.poll() is not None:
            raise AssertionError(
                f"virtual_stm32.py zakonczyl sie przedwczesnie (rc={sim_proc.returncode}): "
                f"{_read_tail(sim_err_path)}"
            )
        if driver_proc.poll() is not None:
            raise AssertionError(
                f"drill_driver_node zakonczyl sie przedwczesnie (rc={driver_proc.returncode}): "
                f"{_read_tail(driver_err_path)}"
            )

        # Test 1: Normalny cykl AUTO_DRILL (IN_PROGRESS -> DONE) + komplet telemetrii ICD + seq_id
        t1_start = time.monotonic()
        gh1 = node.send_goal(2, 120, 15, 5.0, track_fb=True)
        assert gh1.accepted, "Test 1: cel AUTO_DRILL nie zostal zaakceptowany"
        res1_wrap = node.wait_for_future(gh1.get_result_async(), 6.0, "Test 1 AUTO_DRILL")
        res1 = res1_wrap.result
        node.spin_for(0.10)
        snap1 = sniffer.snapshot()
        seq_201_t1 = {data[1] for ts, cid, dlc, data in snap1 if ts >= t1_start and cid == 0x201 and dlc == 6 and data[0] == 2}
        assert res1_wrap.status == GoalStatus.STATUS_SUCCEEDED
        assert res1.success and res1.final_status == 2 and res1.status_text == "DONE" and res1.error_code == 0
        assert res1.final_depth_m >= 0.30 and res1.sample_weight_g > 100.0
        assert node.seen_in_progress_feedback and bool(node.feedback_seq_ids & seq_201_t1), "Test 1: brak Feedback IN_PROGRESS lub niezgodny seq_id"
        assert node.latest_state is not None and node.latest_depth is not None and node.latest_weight is not None
        assert node.latest_depth >= 0.30 and node.latest_weight > 100.0
        diag_keys = {kv.key for kv in node.latest_state.values}
        assert REQUIRED_DIAG_KEYS.issubset(diag_keys), f"Test 1: brakujace klucze /drill/state: {REQUIRED_DIAG_KEYS - diag_keys}"
        results.append(("1. Normalny cykl AUTO_DRILL (Feedback IN_PROGRESS + seq_id -> DONE + telemetria)", True))

        # Test 2: Blad MCU (OVERCURRENT -> ERROR, error_code=2)
        gh2 = node.send_goal(2, 120, 15, 5.0)
        assert gh2.accepted
        node.spin_for(0.10)
        write_mode_atomic(ctrl_path, "OVERCURRENT")
        res2_wrap = node.wait_for_future(gh2.get_result_async(), 3.0, "Test 2 OVERCURRENT")
        res2 = res2_wrap.result
        write_mode_atomic(ctrl_path, "NORMAL")
        assert res2_wrap.status == GoalStatus.STATUS_ABORTED
        assert (not res2.success) and res2.final_status == 3 and res2.error_code == 2
        results.append(("2. Zgloszenie bledu przez STM32 (OVERCURRENT -> ERROR, error_code=2)", True))
        node.spin_for(0.15)

        # Test 3: Cisza na magistrali (BUS_TIMEOUT 500 ms + TIMEOUT akcji error_code=1)
        node.seen_bus_timeout_state = False
        write_mode_atomic(ctrl_path, "SILENCE")
        gh3 = node.send_goal(2, 100, 10, 0.85)
        assert gh3.accepted
        res3_wrap = node.wait_for_future(gh3.get_result_async(), 3.0, "Test 3 TIMEOUT")
        res3 = res3_wrap.result
        write_mode_atomic(ctrl_path, "NORMAL")
        node.spin_for(0.15)
        assert res3_wrap.status == GoalStatus.STATUS_ABORTED
        assert (not res3.success) and res3.final_status == 3 and res3.error_code == 1
        assert node.seen_bus_timeout_state, "Test 3: /drill/state nie zaraportowal BUS_TIMEOUT"
        results.append(("3. Cisza na magistrali (BUS_TIMEOUT na /drill/state + TIMEOUT akcji, error_code=1)", True))

        # Test 4: Zatrzymanie awaryjne /estop (0x001#01 + abort error_code=4)
        t_before_estop = time.monotonic()
        gh4 = node.send_goal(2, 120, 15, 5.0)
        assert gh4.accepted
        node.spin_for(0.10)
        node.estop_pub.publish(Bool(data=True))
        res4_wrap = node.wait_for_future(gh4.get_result_async(), 2.0, "Test 4 ESTOP")
        res4 = res4_wrap.result
        node.spin_for(0.08)
        estop_frames = [
            f for f in sniffer.snapshot()
            if f[0] >= t_before_estop and f[1] == 0x001
        ]
        assert estop_frames and estop_frames[0][2] == 1 and estop_frames[0][3] == b"\x01"
        assert res4_wrap.status == GoalStatus.STATUS_ABORTED
        assert (not res4.success) and res4.final_status == 3 and res4.error_code == 4
        results.append(("4. Zatrzymanie awaryjne /estop (0x001#01 + abort akcji, error_code=4)", True))

        # Test 5: Zatrzask/zwolnienie /estop (brak 0x001#00), MANUAL po zwolnieniu + RETRACT
        gh_rej = node.send_goal(3, 0, -15, 5.0)
        assert not gh_rej.accepted, "Test 5: cel powinien zostac odrzucony przy ESTOP"
        t_release = time.monotonic()
        node.estop_pub.publish(Bool(data=False))
        node.spin_for(0.18)
        zero_estop_frames = [
            f for f in sniffer.snapshot()
            if f[0] >= t_release and f[1] == 0x001 and f[3] == b"\x00"
        ]
        assert not zero_estop_frames, f"Test 5: wykryto niedokumentowana ramke 0x001#00: {zero_estop_frames}"

        tw_post = Twist()
        tw_post.angular.z = 80.0
        tw_post.linear.x = 10.0
        node.manual_pub.publish(tw_post)
        node.spin_for(0.12)
        assert node.latest_state is not None and node.latest_state.message == "IN_PROGRESS", (
            f"Test 5: MANUAL po zwolnieniu ESTOP nie odblokowal STM32 (state={node.latest_state.message if node.latest_state else None})"
        )
        node.manual_pub.publish(Twist())
        node.spin_for(0.10)

        gh5 = node.send_goal(3, 0, -15, 5.0)
        assert gh5.accepted
        res5_wrap = node.wait_for_future(gh5.get_result_async(), 5.0, "Test 5 RETRACT")
        res5 = res5_wrap.result
        assert res5_wrap.status == GoalStatus.STATUS_SUCCEEDED and res5.success and res5.final_depth_m == 0.0
        results.append(("5. Zatrzask/zwolnienie /estop (brak 0x001#00), MANUAL po ESTOP i RETRACT", True))
        node.spin_for(0.10)

        # Test 6: Tarowanie wagi TARE_SCALE (command=4) -> Result.sample_weight_g == 0.0 oraz /drill/weight == 0.0
        gh6 = node.send_goal(4, 0, 0, 3.0)
        assert gh6.accepted
        res6_wrap = node.wait_for_future(gh6.get_result_async(), 3.0, "Test 6 TARE_SCALE")
        res6 = res6_wrap.result
        node.spin_for(0.10)
        assert res6_wrap.status == GoalStatus.STATUS_SUCCEEDED and res6.success
        assert abs(res6.sample_weight_g) < 0.01, f"Test 6: nieaktualna masa w Result: {res6.sample_weight_g}"
        assert node.latest_weight is not None and abs(node.latest_weight) < 0.01
        results.append(("6. Tarowanie wagi TARE_SCALE (Result + /drill/weight = 0.0 g)", True))

        # Test 7: Anulowanie akcji (CANCEL -> STATUS_CANCELED + potwierdzona ramka 0x201 IDLE na CAN)
        gh7 = node.send_goal(2, 120, 15, 5.0)
        assert gh7.accepted
        node.spin_for(0.10)
        t_cancel = time.monotonic()
        cancel_fut = gh7.cancel_goal_async()
        node.wait_for_future(cancel_fut, 2.0, "Test 7 cancel response")
        res7_wrap = node.wait_for_future(gh7.get_result_async(), 2.0, "Test 7 cancel result")
        node.spin_for(0.08)
        idle_after_cancel = [
            data[0] for ts, cid, dlc, data in sniffer.snapshot()
            if ts >= t_cancel and cid == 0x201 and dlc == 6 and data[0] == 0
        ]
        assert res7_wrap.status == GoalStatus.STATUS_CANCELED and not res7_wrap.result.success
        assert idle_after_cancel, "Test 7: brak ramki 0x201 IDLE na CAN po CANCEL"
        results.append(("7. Anulowanie akcji (CANCEL -> STATUS_CANCELED + 0x201 IDLE na CAN)", True))

        # Test 8: Sterowanie reczne /drill/cmd_manual (MANUAL=1 -> IDLE po >200 ms)
        t_manual_start = time.monotonic()
        tw = Twist()
        tw.angular.z = 110.0
        tw.linear.x = 12.0
        node.manual_pub.publish(tw)
        node.spin_for(0.12)
        t_manual_after_pub = time.monotonic()
        node.spin_for(0.32)
        snapped = sniffer.snapshot()
        manual_seen = any(
            t_manual_start <= ts <= t_manual_after_pub and cid == 0x201 and dlc == 6 and data[0] == 1
            for ts, cid, dlc, data in snapped
        )
        tail_cmds = [data[0] for ts, cid, dlc, data in snapped if ts >= t_manual_start + 0.25 and cid == 0x201]
        assert manual_seen and tail_cmds and tail_cmds[-1] == 0
        results.append(("8. Sterowanie reczne /drill/cmd_manual (MANUAL -> IDLE po zaniku sygnalu)", True))

        # Test 9: LIMIT_HIT (error_code=3) + odrzucanie blednych celow (cmd=0, cmd=99, timeout<0, NaN)
        gh_lim = node.send_goal(2, 120, 15, 5.0)
        assert gh_lim.accepted
        node.spin_for(0.10)
        write_mode_atomic(ctrl_path, "LIMIT_HIT")
        res_lim_wrap = node.wait_for_future(gh_lim.get_result_async(), 3.0, "Test 9 LIMIT_HIT")
        res_lim = res_lim_wrap.result
        write_mode_atomic(ctrl_path, "NORMAL")
        assert res_lim_wrap.status == GoalStatus.STATUS_ABORTED
        assert (not res_lim.success) and res_lim.final_status == 3 and res_lim.error_code == 3

        assert not node.send_goal(0, 0, 0, 1.0).accepted
        assert not node.send_goal(99, 0, 0, 1.0).accepted
        assert not node.send_goal(2, 100, 10, -1.0).accepted
        assert not node.send_goal(2, 100, 10, float("nan")).accepted
        results.append(("9. Blad LIMIT_HIT (error_code=3) + odrzucanie blednych celow (cmd/timeout)", True))

    finally:
        if sniffer is not None:
            sniffer.stop()
        if node is not None:
            node.destroy_node()
        if rclpy_started:
            rclpy.shutdown()
        _terminate_proc_group(driver_proc)
        _terminate_proc_group(sim_proc)
        sim_err_fh.close()
        driver_err_fh.close()
        _print_stderr_tail("sim_proc", sim_err_path)
        _print_stderr_tail("driver_proc", driver_err_path)
        if os.path.exists(ctrl_path):
            os.remove(ctrl_path)

    with open(log_path, "r", encoding="utf-8") as f:
        log_text = f.read()

    # Test 10: Launch, DLC ramek, czestotliwosci 0x201/0x210 (~20 Hz) i 0x211 (~5 Hz) oraz logi
    launch_ok = subprocess.run(
        ["ros2", "launch", "--show-args", "drill_control", "drill_bringup.launch.py"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    ).returncode == 0

    lines = [ln for ln in log_text.strip().splitlines() if ln.strip()]
    pattern = re.compile(r"^\[\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3}\] \[[A-Z_]+\] .+")
    format_ok = bool(lines) and all(pattern.match(ln) for ln in lines)
    events_found = set(re.findall(r"\] \[([A-Z_]+)\] ", log_text))
    required_events = {
        "START", "CMD", "STATE", "DONE", "ERROR", "ESTOP", "ESTOP_RELEASE",
        "CANCEL", "TIMEOUT", "BUS_TIMEOUT", "RECOVERED", "REJECT",
        "MANUAL_START", "MANUAL_TIMEOUT", "STOP",
    }
    events_ok = required_events.issubset(events_found)

    all_frames = sniffer.snapshot()
    dlc_ok = bool(all_frames) and all(
        dlc == EXPECTED_DLCS[cid]
        for _, cid, dlc, _ in all_frames
        if cid in EXPECTED_DLCS
    )

    def median_period(target_id: int, max_gap: float) -> float:
        ts_list = [ts for ts, cid, _, _ in all_frames if cid == target_id]
        gaps = [b - a for a, b in zip(ts_list, ts_list[1:]) if (b - a) < max_gap]
        return statistics.median(gaps) if gaps else 0.0

    med_201 = median_period(0x201, 0.15)
    med_210 = median_period(0x210, 0.15)
    med_211 = median_period(0x211, 0.40)

    rates_ok = (0.035 <= med_201 <= 0.065) and (0.035 <= med_210 <= 0.065) and (0.16 <= med_211 <= 0.25)

    test10_ok = launch_ok and format_ok and events_ok and dlc_ok and rates_ok
    if not test10_ok:
        print(
            f"DEBUG Test 10: launch_ok={launch_ok}, format_ok={format_ok}, "
            f"missing_events={required_events - events_found}, dlc_ok={dlc_ok}, "
            f"med_201={med_201:.3f}s, med_210={med_210:.3f}s, med_211={med_211:.3f}s"
        )
    results.append((
        "10. Launch, DLC ramek, czestotliwosci (0x201/0x210 ~20 Hz, 0x211 ~5 Hz) i logi",
        test10_ok,
    ))

    print(f"=== WYNIKI TESTOW ODBIOROWYCH (DoD / ICD_DRILL v1.0 FROZEN) NA {args.interface} ===")
    all_passed = True
    for name, passed in results:
        print(f" [{'PASS' if passed else 'FAIL'}] {name}")
        if not passed:
            all_passed = False

    print(f"\n--- Logi zapisane w {log_path} ---")
    print(log_text.strip())

    sys.exit(0 if all_passed else 1)


if __name__ == "__main__":
    main()