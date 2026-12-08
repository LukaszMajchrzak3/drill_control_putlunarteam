#!/usr/bin/env python3
import argparse
import os
import signal
import socket
import struct
import threading
import time

CAN_ID_GLOBAL_ESTOP = 0x001
CAN_ID_DRILL_CMD = 0x201
CAN_ID_DRILL_STATUS = 0x210
CAN_ID_PAYLOAD_SENSORS = 0x211

CMD_IDLE = 0
CMD_MANUAL = 1
CMD_AUTO_DRILL = 2
CMD_RETRACT = 3
CMD_RESET_ERROR = 4

STATUS_IDLE = 0
STATUS_IN_PROGRESS = 1
STATUS_DONE = 2
STATUS_ERROR = 3

ERR_OK = 0
ERR_TIMEOUT = 1
ERR_OVERCURRENT = 2
ERR_STALL = 3
ERR_LIMIT_HIT = 4
ERR_ESTOP = 5

CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)


class VirtualSTM32:
    def __init__(self, iface: str, control_file: str):
        self.iface = iface
        self.control_file = control_file
        self.running = True
        self.lock = threading.Lock()

        self.status = STATUS_IDLE
        self.error_code = ERR_OK
        self.limit_switches = 0
        self.seq_id = 0
        self.depth_mm = 0.0
        self.current_ma = 50
        self.sample_weight_g = 156.4
        self.motor_temp_deci_c = 285
        self.estop_latched = False

        self.active_cmd = CMD_IDLE
        self.target_rpm = 0
        self.target_feed_z1 = 0
        self.target_feed_z2 = 0

        self.inject_overcurrent = False
        self.silence_bus = False

        self.sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, CAN_RAW := socket.CAN_RAW)
        self.sock.settimeout(0.05)
        self.sock.bind((self.iface,))

    def poll_control_file(self):
        if not self.control_file or not os.path.exists(self.control_file):
            return
        try:
            with open(self.control_file, "r", encoding="utf-8") as f:
                mode = f.read().strip()
        except OSError:
            return
        with self.lock:
            self.inject_overcurrent = (mode == "OVERCURRENT")
            self.silence_bus = (mode == "SILENCE")

    def rx_loop(self):
        while self.running:
            try:
                raw = self.sock.recv(CAN_FRAME_SIZE)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(raw) < CAN_FRAME_SIZE:
                continue
            can_id, dlc, data = struct.unpack(CAN_FRAME_FMT, raw)
            can_id &= 0x7FF

            with self.lock:
                if can_id == CAN_ID_GLOBAL_ESTOP and dlc >= 1:
                    if data[0] == 0x01:
                        self.estop_latched = True
                        self.active_cmd = CMD_IDLE
                        self.status = STATUS_IDLE
                        self.error_code = ERR_OK
                        self.current_ma = 50
                        self.seq_id = 0
                    else:
                        self.estop_latched = False
                elif can_id == CAN_ID_DRILL_CMD and dlc >= 8:
                    cmd, seq, rpm, f_z1, f_z2 = struct.unpack("<BBhhh", data[:8])
                    if self.estop_latched:
                        self.status = STATUS_IDLE
                        self.current_ma = 50
                        continue

                    if cmd == CMD_IDLE:
                        self.active_cmd = CMD_IDLE
                        self.target_rpm = 0
                        self.target_feed_z1 = 0
                        self.target_feed_z2 = 0
                        self.status = STATUS_IDLE
                        self.error_code = ERR_OK
                        self.current_ma = 50
                        self.seq_id = seq
                    elif cmd == CMD_RESET_ERROR:
                        self.status = STATUS_IDLE
                        self.error_code = ERR_OK
                        self.current_ma = 50
                        self.seq_id = seq
                    elif cmd == CMD_AUTO_DRILL:
                        if self.status not in (STATUS_DONE, STATUS_ERROR) or seq != self.seq_id:
                            if seq != self.seq_id and self.depth_mm >= 320.0:
                                self.depth_mm = 0.0
                            self.active_cmd = CMD_AUTO_DRILL
                            self.seq_id = seq
                            self.target_rpm = rpm
                            self.target_feed_z1 = f_z1
                            self.target_feed_z2 = f_z2
                            self.status = STATUS_IN_PROGRESS
                            self.error_code = ERR_OK
                            self.current_ma = 1450
                    elif cmd == CMD_RETRACT:
                        if self.status not in (STATUS_DONE, STATUS_ERROR) or seq != self.seq_id:
                            self.active_cmd = CMD_RETRACT
                            self.seq_id = seq
                            self.target_rpm = rpm
                            self.target_feed_z1 = f_z1
                            self.target_feed_z2 = f_z2
                            self.status = STATUS_IN_PROGRESS
                            self.error_code = ERR_OK
                            self.current_ma = 1450
                    elif cmd == CMD_MANUAL:
                        self.active_cmd = CMD_MANUAL
                        self.target_rpm = rpm
                        self.target_feed_z1 = f_z1
                        self.target_feed_z2 = f_z2
                        self.status = STATUS_IN_PROGRESS
                        self.error_code = ERR_OK
                        self.current_ma = 1100

    def tx_and_sim_loop(self):
        dt = 0.05
        while self.running:
            t0 = time.monotonic()
            self.poll_control_file()

            with self.lock:
                if not self.estop_latched and self.status == STATUS_IN_PROGRESS:
                    if self.inject_overcurrent:
                        self.status = STATUS_ERROR
                        self.error_code = ERR_OVERCURRENT
                        self.current_ma = 0
                    elif self.active_cmd == CMD_AUTO_DRILL:
                        self.depth_mm = min(320.0, self.depth_mm + 9.0)
                        if self.depth_mm >= 320.0:
                            self.depth_mm = 320.0
                            self.status = STATUS_DONE
                            self.error_code = ERR_OK
                            self.current_ma = 50
                    elif self.active_cmd == CMD_RETRACT:
                        self.depth_mm = max(0.0, self.depth_mm - 14.0)
                        if self.depth_mm <= 0.0:
                            self.depth_mm = 0.0
                            self.status = STATUS_DONE
                            self.error_code = ERR_OK
                            self.current_ma = 50
                    elif self.active_cmd == CMD_MANUAL:
                        self.depth_mm = max(0.0, min(350.0, self.depth_mm + max(0.5, self.target_feed_z1 * dt)))

                if not self.silence_bus:
                    status_payload = struct.pack(
                        "<BBBBhH",
                        self.status,
                        self.error_code,
                        self.limit_switches,
                        self.seq_id,
                        int(round(self.depth_mm)),
                        int(self.current_ma),
                    )
                    self.sock.send(struct.pack(CAN_FRAME_FMT, CAN_ID_DRILL_STATUS, 8, status_payload))

                    sensors_payload = struct.pack(
                        "<fh2x",
                        float(self.sample_weight_g),
                        int(self.motor_temp_deci_c),
                    )
                    self.sock.send(struct.pack(CAN_FRAME_FMT, CAN_ID_PAYLOAD_SENSORS, 6, sensors_payload))

            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)

    def run(self):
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
