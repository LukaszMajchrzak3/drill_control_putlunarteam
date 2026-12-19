#!/usr/bin/env python3
"""Symulator STM32 zgodny z ICD_DRILL v1.0 (FROZEN) na natywnym SocketCAN.

Uwaga: predkosc symulacji dla AUTO_DRILL (9 mm/tick = 180 mm/s) i RETRACT
(14 mm/tick = 280 mm/s) jest celowo przyspieszona wzgledem rzeczywistych
15 mm/s (~21 s dla 320 mm), aby testy odbiorowe DoD konczyly sie szybko.
"""
import argparse
import os
import signal
import socket
import struct
import threading
import time

# Classic CAN 2.0A 11-bit Identifiers (ICD_DRILL v1.0 FROZEN)
CAN_ID_GLOBAL_ESTOP = 0x001
CAN_ID_DRILL_CMD = 0x201
CAN_ID_DRILL_STATUS = 0x210
CAN_ID_PAYLOAD_SENSORS = 0x211

# Linux SocketCAN flags
CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x000007FF

# DLC constants
CAN_DLC_GLOBAL_ESTOP = 1
CAN_DLC_DRILL_CMD = 6
CAN_DLC_DRILL_STATUS = 8
CAN_DLC_PAYLOAD_SENSORS = 6

# Commands (0x201 B0)
CMD_IDLE = 0
CMD_MANUAL = 1
CMD_AUTO_DRILL = 2
CMD_RETRACT = 3
CMD_TARE_SCALE = 4

# Exec states (0x210 B0)
STATE_IDLE = 0
STATE_IN_PROGRESS = 1
STATE_DONE = 2
STATE_ERROR = 3

# Error codes (0x210 B2)
ERR_OK = 0
ERR_TIMEOUT = 1
ERR_OVERCURRENT = 2
ERR_LIMIT_HIT = 3
ERR_ESTOP = 4

# Limit switch bitmasks (0x210 B3)
LIMIT_TOP_BIT = 0x01
LIMIT_BOTTOM_BIT = 0x02

CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)

MCU_WATCHDOG_SEC = 0.500
STATUS_PERIOD_SEC = 0.050      # 20 Hz
SENSORS_EVERY_N_TICKS = 4      # 200 ms = 5 Hz


def clamp_int(val: int, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(val)))


class VirtualSTM32:
    def __init__(self, iface: str, control_file: str):
        self.iface = iface
        self.control_file = control_file
        self.running = True
        self.lock = threading.Lock()

        self.exec_state = STATE_IDLE
        self.last_seq_id = 0
        self.error_code = ERR_OK
        self.depth_mm = 0.0
        self.current_ma = 50
        self.sample_weight_g = 156.4
        self.motor_temp_deci_c = 285
        self.estop_latched = False
        self.last_estop_rx_time = 0.0
        self.estop_seq_id = 0
        self.estop_idle_seen = False

        self.active_cmd = CMD_IDLE
        self.target_rpm = 0
        self.target_feed_mm_s = 0
        self.last_cmd_rx_time = time.monotonic()

        self.inject_overcurrent = False
        self.inject_limit_hit = False
        self.silence_bus = False
        self.pending_sensors_flush = False

        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.settimeout(0.05)
        self.sock.bind((self.iface,))

    def _compute_limits(self) -> int:
        mask = 0
        if self.depth_mm <= 0.0:
            mask |= LIMIT_TOP_BIT
        if self.depth_mm >= 320.0:
            mask |= LIMIT_BOTTOM_BIT
        return mask

    def _send_frame(self, raw_frame: bytes) -> None:
        try:
            self.sock.send(raw_frame)
        except OSError:
            pass

    def poll_control_file(self) -> None:
        if not self.control_file or not os.path.exists(self.control_file):
            return
        try:
            with open(self.control_file, "r", encoding="utf-8") as f:
                mode = f.read().strip().upper()
        except OSError:
            return
        if not mode:
            return
        with self.lock:
            self.inject_overcurrent = (mode == "OVERCURRENT")
            self.inject_limit_hit = (mode == "LIMIT_HIT")
            self.silence_bus = (mode == "SILENCE")

    def process_frame(self, raw_can_id: int, dlc: int, data: bytes, now: float) -> None:
        if raw_can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG):
            return
        can_id = raw_can_id & CAN_SFF_MASK
        dlc = min(dlc, 8)

        with self.lock:
            if can_id == CAN_ID_GLOBAL_ESTOP and dlc >= CAN_DLC_GLOBAL_ESTOP:
                if data[0] == 0x01:
                    self.estop_latched = True
                    self.last_estop_rx_time = now
                    self.estop_seq_id = self.last_seq_id
                    self.estop_idle_seen = False
                    self.active_cmd = CMD_IDLE
                    self.target_rpm = 0
                    self.target_feed_mm_s = 0
                    self.exec_state = STATE_ERROR
                    self.error_code = ERR_ESTOP
                    self.current_ma = 0
                return

            if can_id == CAN_ID_DRILL_CMD and dlc >= CAN_DLC_DRILL_CMD:
                cmd, seq, rpm, feed_mm_s = struct.unpack("<BBhh", data[:CAN_DLC_DRILL_CMD])
                self.last_cmd_rx_time = now

                if self.estop_latched:
                    if cmd == CMD_IDLE and (now - self.last_estop_rx_time) >= 0.10:
                        self.estop_idle_seen = True
                    if cmd in (CMD_MANUAL, CMD_AUTO_DRILL, CMD_RETRACT, CMD_TARE_SCALE) and \
                            (now - self.last_estop_rx_time) >= 0.10 and \
                            (seq != self.estop_seq_id or (cmd == CMD_MANUAL and self.estop_idle_seen)):
                        self.estop_latched = False
                        self.estop_idle_seen = False
                    else:
                        self.exec_state = STATE_ERROR
                        self.error_code = ERR_ESTOP
                        self.current_ma = 0
                        return

                if cmd == CMD_IDLE:
                    self.active_cmd = CMD_IDLE
                    self.target_rpm = 0
                    self.target_feed_mm_s = 0
                    self.exec_state = STATE_IDLE
                    self.error_code = ERR_OK
                    self.current_ma = 50
                    self.last_seq_id = seq
                elif cmd == CMD_AUTO_DRILL:
                    if self.exec_state not in (STATE_DONE, STATE_ERROR) or seq != self.last_seq_id:
                        if seq != self.last_seq_id and self.depth_mm >= 320.0:
                            self.depth_mm = 0.0
                        self.active_cmd = CMD_AUTO_DRILL
                        self.last_seq_id = seq
                        self.target_rpm = rpm
                        self.target_feed_mm_s = feed_mm_s
                        self.exec_state = STATE_IN_PROGRESS
                        self.error_code = ERR_OK
                        self.current_ma = 1450
                elif cmd == CMD_RETRACT:
                    if self.exec_state not in (STATE_DONE, STATE_ERROR) or seq != self.last_seq_id:
                        self.active_cmd = CMD_RETRACT
                        self.last_seq_id = seq
                        self.target_rpm = rpm
                        self.target_feed_mm_s = feed_mm_s
                        self.exec_state = STATE_IN_PROGRESS
                        self.error_code = ERR_OK
                        self.current_ma = 1450
                elif cmd == CMD_TARE_SCALE:
                    if self.exec_state not in (STATE_DONE, STATE_ERROR) or seq != self.last_seq_id:
                        self.active_cmd = CMD_TARE_SCALE
                        self.last_seq_id = seq
                        self.target_rpm = 0
                        self.target_feed_mm_s = 0
                        self.sample_weight_g = 0.0
                        self.exec_state = STATE_DONE
                        self.error_code = ERR_OK
                        self.current_ma = 50
                        # Wysłane ściśle przed 0x210 DONE w tej samej iteracji pętli TX
                        self.pending_sensors_flush = True
                elif cmd == CMD_MANUAL:
                    self.active_cmd = CMD_MANUAL
                    self.last_seq_id = seq
                    self.target_rpm = rpm
                    self.target_feed_mm_s = feed_mm_s
                    self.exec_state = STATE_IN_PROGRESS
                    self.error_code = ERR_OK
                    self.current_ma = 1100

    def rx_loop(self) -> None:
        while self.running:
            try:
                raw = self.sock.recv(CAN_FRAME_SIZE)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(raw) < CAN_FRAME_SIZE:
                continue
            raw_can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, raw)
            self.process_frame(raw_can_id, dlc, data, time.monotonic())

    def step_simulation(self, now: float, dt: float) -> None:
        with self.lock:
            if self.silence_bus:
                return
            if not self.estop_latched and self.exec_state == STATE_IN_PROGRESS:
                if (now - self.last_cmd_rx_time) > MCU_WATCHDOG_SEC:
                    self.exec_state = STATE_ERROR
                    self.error_code = ERR_TIMEOUT
                    self.current_ma = 0
                    self.active_cmd = CMD_IDLE
                    self.target_rpm = 0
                    self.target_feed_mm_s = 0
                elif self.inject_overcurrent:
                    self.exec_state = STATE_ERROR
                    self.error_code = ERR_OVERCURRENT
                    self.current_ma = 0
                elif self.inject_limit_hit:
                    self.exec_state = STATE_ERROR
                    self.error_code = ERR_LIMIT_HIT
                    self.current_ma = 0
                elif self.active_cmd == CMD_AUTO_DRILL:
                    self.depth_mm = min(320.0, self.depth_mm + 9.0)
                    if self.depth_mm >= 320.0:
                        self.depth_mm = 320.0
                        self.exec_state = STATE_DONE
                        self.error_code = ERR_OK
                        self.current_ma = 50
                elif self.active_cmd == CMD_RETRACT:
                    self.depth_mm = max(0.0, self.depth_mm - 14.0)
                    if self.depth_mm <= 0.0:
                        self.depth_mm = 0.0
                        self.exec_state = STATE_DONE
                        self.error_code = ERR_OK
                        self.current_ma = 50
                elif self.active_cmd == CMD_MANUAL:
                    self.depth_mm = max(0.0, min(320.0, self.depth_mm + self.target_feed_mm_s * dt))

    def pack_status_frame(self) -> bytes:
        with self.lock:
            status_payload = struct.pack(
                "<BBBBhH",
                clamp_int(self.exec_state, 0, 255),
                clamp_int(self.last_seq_id, 0, 255),
                clamp_int(self.error_code, 0, 255),
                clamp_int(self._compute_limits(), 0, 255),
                clamp_int(round(self.depth_mm), -32768, 32767),
                clamp_int(self.current_ma, 0, 65535),
            )
            return struct.pack(CAN_FRAME_FMT, CAN_ID_DRILL_STATUS, CAN_DLC_DRILL_STATUS, status_payload)

    def pack_sensors_frame(self) -> bytes:
        with self.lock:
            sensors_payload = struct.pack(
                "<fh",
                float(self.sample_weight_g),
                clamp_int(self.motor_temp_deci_c, -32768, 32767),
            ).ljust(8, b"\x00")
            return struct.pack(CAN_FRAME_FMT, CAN_ID_PAYLOAD_SENSORS, CAN_DLC_PAYLOAD_SENSORS, sensors_payload)

    def tx_and_sim_loop(self) -> None:
        tick = 0
        prev_t = time.monotonic()
        while self.running:
            t0 = time.monotonic()
            dt = max(0.0, min(0.5, t0 - prev_t))
            prev_t = t0

            self.poll_control_file()
            self.step_simulation(t0, dt)

            with self.lock:
                silence = self.silence_bus
                flush_sensors = self.pending_sensors_flush
                if not silence and flush_sensors:
                    self.pending_sensors_flush = False

            if not silence:
                if flush_sensors or (tick % SENSORS_EVERY_N_TICKS == 0):
                    self._send_frame(self.pack_sensors_frame())
                self._send_frame(self.pack_status_frame())

            tick += 1
            elapsed = time.monotonic() - t0
            if elapsed < STATUS_PERIOD_SEC:
                time.sleep(STATUS_PERIOD_SEC - elapsed)

    def run(self) -> None:
        rx = threading.Thread(target=self.rx_loop, daemon=True)
        rx.start()
        try:
            self.tx_and_sim_loop()
        finally:
            self.running = False
            self.sock.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", default="vcan0")
    parser.add_argument("--control-file", default="")
    args = parser.parse_args()

    sim = VirtualSTM32(args.interface, args.control_file)

    def stop_handler(_sig, _frame):
        sim.running = False

    signal.signal(signal.SIGTERM, stop_handler)
    signal.signal(signal.SIGINT, stop_handler)
    sim.run()


if __name__ == "__main__":
    main()