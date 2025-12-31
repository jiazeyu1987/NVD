import math
import queue
import struct
import sys
import threading

import numpy as np
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
                             QHBoxLayout, QGroupBox, QLabel, QLineEdit,
                             QPushButton, QTextEdit, QGridLayout, QMessageBox)
from PyQt6.QtCore import QTimer, Qt
from PyQt6.QtGui import QDoubleValidator
from pymodbus import FramerType
from pymodbus.client import ModbusTcpClient

import socket
import time


class DashboardClient:
    def __init__(self, ip):
        self.ip = ip
        self.port = 29999
        self.timeout = 2.0

    def send_raw(self, command):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(self.timeout)
                s.connect((self.ip, self.port))
                s.recv(1024)

                cmd_str = command + "\n"
                s.sendall(cmd_str.encode('utf-8'))

                response = s.recv(1024).decode('utf-8').strip()
                return response
        except socket.timeout:
            return "ERROR: Timeout"
        except Exception as e:
            return f"ERROR: {e}"

    def close_safety_popup(self):
        return self.send_raw("close safety popup")

    def close_general_popup(self):
        return self.send_raw("close popup")

    def unlock_protective_stop(self):
        return self.send_raw("unlock protective stop")

    def power_on(self):
        return self.send_raw("power on")

    def brake_release(self):
        return self.send_raw("brake release")

    def get_robot_mode(self):
        return self.send_raw("robotmode")

    def recover_from_protective_stop(self):
        print("[Dashboard] Recovering from Protective Stop...")
        self.close_safety_popup()
        self.unlock_protective_stop()

        time.sleep(1.0)
        self.brake_release()
        return True

    def recover_from_emergency_stop(self):
        print("[Dashboard] Recovering from Emergency Stop...")

        self.close_safety_popup()

        mode = self.get_robot_mode()
        if "POWER_OFF" in mode or "IDLE" not in mode:
            self.send_raw("power on")
            print("  -> Powering on (waiting 3s)...")
            time.sleep(3.0)

        resp = self.brake_release()
        print(f"  -> Brake release: {resp}")

        time.sleep(5.0)
        return True

class URScriptFactory:
    @staticmethod
    def stop(acc=3.0):
        return f"stopj({acc})"

    @staticmethod
    def freedrive_start(free_axes=[1, 1, 1, 1, 1, 1]):

        axes_str = str(free_axes).replace(" ", "")

        return (f"def my_fd():\n"
                f"\tfreedrive_mode(freeAxes={axes_str}, feature=p[0,0,0,0,0,0])\n"
                f"\twhile True:\n"
                f"\t\tsync()\n"
                f"\tend\n"
                f"end\n"
                f"my_fd()\n")

    @staticmethod
    def freedrive_end():
        return "stopj(2.0)\n"

    @staticmethod
    def move_relative_tool(x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg, v=0.1, a=0.1):
        tx = x_mm / 1000.0
        ty = y_mm / 1000.0
        tz = z_mm / 1000.0

        trx = math.radians(rx_deg)
        try_ = math.radians(ry_deg)
        trz = math.radians(rz_deg)

        pose_str = f"p[{tx},{ty},{tz},{trx},{try_},{trz}]"

        cmd = f"movel(pose_trans(get_actual_tcp_pose(), {pose_str}), a={a}, v={v})"
        return cmd

    @staticmethod
    def move_joint(target_joints, v=0.5, a=0.5):
        q_str = str(list(target_joints)).replace(' ', '')
        return f"movej({q_str}, a={a}, v={v})"

    @staticmethod
    def jog_speed(velocity_vector, acc=0.5, time_span=0.3):
        v_str = str(list(velocity_vector)).replace(' ', '')
        return f"speedl({v_str}, a={acc}, t={time_span})"

    @staticmethod
    def set_tool_digital_out(index, is_on):
        val_str = "True" if is_on else "False"
        return f"set_tool_digital_out({index}, {val_str})"


class SharedContext:
    def __init__(self):
        self.lock = threading.Lock()

        self.actual_TCP_pose = [0.0] * 6
        self.actual_q = [0.0] * 6
        self.actual_qd = [0.0] * 6
        self.robot_mode = 0
        self.safety_status = 1
        self.digital_inputs = 0

        self.is_running = False
        self.is_freedrive = False
        self.last_robot_update = 0
        self.latest_robot_error = None
        self.is_singularity = False
        self.robot_error_code = ""

        self.sensor_distance = 0.0
        self.sensor_connected = False
        self.sensor_msg = ""

        self.sensor_queue = queue.Queue()

    def update_robot_state(self, data):
        with self.lock:
            current_time = time.time()
            if self.last_robot_update == 0:
                self.last_robot_update = current_time
                time_since_last = 0
            else:
                time_since_last = current_time - self.last_robot_update

            if time_since_last > 0.5:
                print(f"[警告] 数据处理发生滞后! 间隔: {time_since_last * 1000:.1f}ms")

            self.last_robot_update = time.time()

            self.actual_q = data["actual_q"]
            self.actual_TCP_pose = data["actual_TCP_pose"]
            self.actual_qd = data["actual_qd"]

            mode = int(data.get("robot_mode", 0))
            status_bits = int(data.get("safety_status_bits", 0))
            self.digital_inputs = int(data.get("actual_digital_input_bits", 0))
            self.robot_mode = mode

            self.is_running = (status_bits & (1 << 3)) > 0

            self.is_freedrive = (mode == 5) or ((status_bits & (1 << 5)) > 0)

    def set_robot_error(self, msg):
        with self.lock:
            self.latest_robot_error = msg

    def clear_robot_error(self):
        with self.lock:
            self.latest_robot_error = None

    def get_snapshot(self):
        with self.lock:
            is_alive = (time.time() - self.last_robot_update) < 1.0

            return {
                "pose": list(self.actual_TCP_pose),
                "joints": list(self.actual_q),
                "velocities": list(self.actual_qd),
                "running": self.is_running,
                "robot_alive": is_alive,
                "mode": self.robot_mode,
                "io_bits": self.digital_inputs
            }

    def update_sensor_data(self, dist, connected):
        with self.lock:
            self.sensor_distance = dist
            self.sensor_connected = connected

    def set_sensor_msg(self, msg):
        with self.lock:
            self.sensor_msg = msg

    def get_sensor_snapshot(self):
        with self.lock:
            return {
                "distance": self.sensor_distance,
                "connected": self.sensor_connected,
                "msg": self.sensor_msg
            }


class ControlCommander:
    def __init__(self, ip):
        self.ip = ip
        self.port = 30003
        self.timeout = 1.0
        self.sock = None
        self._connect()

    def _connect(self):
        try:
            if self.sock:
                self.sock.close()
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.settimeout(2.0)

            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            if hasattr(socket, 'SIO_KEEPALIVE_VALS'):
                self.sock.ioctl(socket.SIO_KEEPALIVE_VALS, (1, 10000, 2000))

            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock.connect((self.ip, self.port))
            print("[Commander] Connected with Keep-Alive.")
            return True
        except Exception as e:
            print(f"[Commander] Connect fail: {e}")
            self.sock = None
            return False

    def _send_script(self, script):
        if not script.endswith("\n"):
            script += "\n"
        data = script.encode('utf-8')

        for attempt in range(2):
            if self.sock is None:
                if not self._connect():
                    time.sleep(0.5)
                    continue

            try:
                self.sock.sendall(data)
                return
            except (socket.timeout, socket.error, BrokenPipeError) as e:
                print(f"[Commander] Send error ({e}), reconnecting...")
                self.sock = None

        print("[Commander] Failed to send command after retry.")

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except:
                pass
            self.sock = None

    def stop(self):
        script = URScriptFactory.stop(acc=3.0)
        self._send_script(script)

    def freedrive_start(self):
        script = URScriptFactory.freedrive_start()
        self._send_script(script)

    def freedrive_end(self):
        script = URScriptFactory.freedrive_end()
        self._send_script(script)

    def move_relative_tool(self, x=0, y=0, z=0, rx=0, ry=0, rz=0,v=0.1, a=0.1):
        script = URScriptFactory.move_relative_tool(x, y, z, rx, ry, rz,v,a)
        self._send_script(script)

    def rotate_joint_relative(self, joint_index, angle_deg, current_joints, v=0.1, a=0.3):
        rads = math.radians(angle_deg)
        target_q = list(current_joints)
        target_q[joint_index] += rads
        script = URScriptFactory.move_joint(target_q, v, a)
        self._send_script(script)

    def set_tool_digital_out(self, index, is_on):
        script = URScriptFactory.set_tool_digital_out(index, is_on)
        self._send_script(script)

    def _get_base_velocity(self, current_pose_vec, tool_speed_vec):
        r_vec = np.array(current_pose_vec[3:6])
        theta = np.linalg.norm(r_vec)

        if theta < 1e-6:
            R = np.eye(3)
        else:
            k = r_vec / theta
            K = np.array([
                [0, -k[2], k[1]],
                [k[2], 0, -k[0]],
                [-k[1], k[0], 0]
            ])
            R = np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * (K @ K)

        v_tool_linear = np.array(tool_speed_vec[0:3])
        v_tool_angular = np.array(tool_speed_vec[3:6])

        v_base_linear = R @ v_tool_linear
        v_base_angular = R @ v_tool_angular

        return list(v_base_linear) + list(v_base_angular)

    def jog_continuous(self, velocity_vector_tool, current_pose, acc=0.8):
        vel_base = self._get_base_velocity(current_pose, velocity_vector_tool)

        v_str = str([float(f"{x:.4f}") for x in vel_base]).replace(' ', '')
        script = f"speedl({v_str}, a={acc}, t=0.3)"
        self._send_script(script)

    def jog_stop(self):
        script = "stopl(1.0)"
        self._send_script(script)

    def is_robot_steady(self, ctx, pos_target=None, pos_threshold=0.001, vel_threshold=0.005):
        snapshot = ctx.get_snapshot()
        if not snapshot["robot_alive"]:
            print("[Check] Robot disconnected")
            return False

        current_velocities = snapshot["velocities"]
        is_physically_stopped = all(abs(v) < vel_threshold for v in current_velocities)

        is_program_running = snapshot["running"]

        at_target = True
        if pos_target is not None:
            current_pose = np.array(snapshot["pose"])
            dist = np.linalg.norm(current_pose[:3] - np.array(pos_target[:3]))
            at_target = dist < pos_threshold

        if is_program_running:
            return False

        if not is_physically_stopped:
            return False

        if pos_target is not None and not at_target:
            return False

        return True


class RTDEHandshake:
    def __init__(self, sock):
        self.sock = sock

    def send_packet(self, cmd, payload=b''):
        packet_len = len(payload) + 3
        header = struct.pack('>HB', packet_len, cmd)
        self.sock.sendall(header + payload)

    def recv_packet(self):
        header = self._recv_exact(3)
        if not header: return None, None
        packet_len, packet_type = struct.unpack('>HB', header)
        payload = self._recv_exact(packet_len - 3)
        return packet_type, payload

    def _recv_exact(self, n):
        data = b''
        while len(data) < n:
            chunk = self.sock.recv(n - len(data))
            if not chunk: return None
            data += chunk
        return data


class RobotDataMonitor:
    def __init__(self, ip, shared_context):
        self.ip = ip
        self.ctx = shared_context
        self.is_monitoring = False
        self.threads = []
        self._rtde_sock = None
        self._err_sock = None

        self.SUBTYPE_ABS_OFFSET = 14
        self.ERR_FIRST_ABS_FROM = 15

        self.rtde_config = [
            ("timestamp", "d", 1),
            ("target_q", "6d", 6),
            ("actual_q", "6d", 6),
            ("actual_TCP_pose", "6d", 6),
            ("actual_TCP_force", "6d", 6),
            ("actual_qd", "6d", 6),
            ("robot_mode", "i", 1),
            ("safety_status_bits", "i", 1),
            ("actual_digital_input_bits", "Q", 1),
        ]
        self.rtde_varnames = ",".join([item[0] for item in self.rtde_config])
        self.struct_fmt = "!" + "".join([item[1] for item in self.rtde_config])
        self.pkt_size = struct.calcsize(self.struct_fmt)

        self.rtde_frequency = 125.0

    def start_monitoring(self):
        if self.is_monitoring: return
        self.is_monitoring = True

        t1 = threading.Thread(target=self._worker_30004_rtde, daemon=True)
        t2 = threading.Thread(target=self._worker_30001_err, daemon=True)

        self.threads = [t1, t2]
        for t in self.threads: t.start()
        print("[Monitor] monitor start (RTDE:30004 + Err:30001)")

    def stop_monitoring(self):
        self.is_monitoring = False

        try:
            if self._rtde_sock:
                self._rtde_sock.shutdown(socket.SHUT_RDWR)
                self._rtde_sock.close()
        except:
            pass

        try:
            if self._err_sock:
                self._err_sock.shutdown(socket.SHUT_RDWR)
                self._err_sock.close()
        except:
            pass

        for t in self.threads:
            t.join(timeout=1.0)
        print("[Monitor] Stopped.")

    def _worker_30004_rtde(self):
        print("[Monitor] RTDE thread start...")
        while self.is_monitoring:
            s = None
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(2.0)
                s.connect((self.ip, 30004))

                rtde = RTDEHandshake(s)

                rtde.send_packet(86, struct.pack('>H', 2))
                _, _ = rtde.recv_packet()

                rtde.send_packet(80)
                rtde.recv_packet()

                payload = struct.pack('>d', self.rtde_frequency) + self.rtde_varnames.encode('ascii')
                rtde.send_packet(79, payload)

                ptype, payload = rtde.recv_packet()
                if not payload or payload[0] == 0:
                    print("[Monitor] RTDE config faild")
                    continue

                rtde.send_packet(83)
                ptype, payload = rtde.recv_packet()
                if not payload or payload[0] == 0:
                    print("[Monitor] RTDE start refuse")
                    continue

                print("[Monitor] RTDE data stream")

                while self.is_monitoring:
                    ptype, payload = rtde.recv_packet()
                    if not ptype: break
                    if ptype == 85:
                        data_bytes = payload[1:]
                        if len(data_bytes) == self.pkt_size:
                            unpacked = struct.unpack(self.struct_fmt, data_bytes)

                            data_dict = {}
                            idx = 0

                            for name, fmt_char, count in self.rtde_config:
                                if count > 1:
                                    data_dict[name] = list(unpacked[idx: idx + count])
                                else:
                                    data_dict[name] = unpacked[idx]
                                idx += count

                            self.ctx.update_robot_state(data_dict)
                        else:
                            pass

            except Exception as e:
                if self.is_monitoring:
                    print(f"[Monitor] RTDE error: {e}")
                    time.sleep(2)
            finally:
                if s:
                    try:
                        s.sendall(struct.pack('>HB', 3, 72))
                        s.close()
                    except:
                        pass

    def _worker_30001_err(self):
        print("[Monitor] 30001 err monitor start...")
        while self.is_monitoring:
            s = None
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(5.0)
                s.connect((self.ip, 30001))

                while self.is_monitoring:
                    head = self._recv_exact(s, 4)
                    if not head or len(head) != 4:
                        break

                    length = struct.unpack('!i', head)[0]

                    if length < 4 or length > 4096:
                        break

                    body = self._recv_exact(s, length - 4)
                    if not body or len(body) != (length - 4):
                        break

                    self._parse_30001(head + body)

            except Exception as e:
                print(f'30001 exception---{e}')
                time.sleep(2)
            finally:
                if s: s.close()

    def _recv_exact(self, sock, n):
        data = b''
        try:
            while len(data) < n:
                chunk = sock.recv(n - len(data))
                if not chunk: return None
                data += chunk
        except:
            return None
        return data

    def _parse_30001(self, frame):
        if len(frame) < 5: return

        mtype = frame[4]

        if mtype == 20:
            if len(frame) < 15: return

            sub_type = frame[14]

            if sub_type == 6:
                if len(frame) >= 23:
                    code = struct.unpack('!i', frame[15:19])[0]
                    arg = struct.unpack('!i', frame[19:23])[0]

                    err_msg = f"System Fault: C{code}A{arg}"
                    print(f"[30001] {err_msg}")
                    self.ctx.set_robot_error(err_msg)

            elif sub_type == 10:
                raw_text = frame[15:].decode('utf-8', errors='ignore')
                clean_text = self._clean_ur_string(raw_text)

                err_msg = f"Runtime Error: {clean_text}"
                print(f"[30001] {err_msg}")
                self.ctx.set_robot_error(err_msg)

            elif sub_type == 0:
                raw_text = frame[15:].decode('utf-8', errors='ignore')
                clean_text = self._clean_ur_string(raw_text)
                print(f"[30001 Info] {clean_text}")

        elif mtype == 16:
            payload = frame[5:]
            if len(payload) > 0:
                safety_mode = payload[0]
                modes = {
                    1: "Normal", 2: "Reduced", 3: "Protective Stop",
                    4: "Recovery", 5: "Safeguard Stop", 9: "System Fault"
                }
                mode_str = modes.get(safety_mode, f"Unknown({safety_mode})")
                if safety_mode in [3, 5, 9]:
                    err_msg = f"Safety Stop: {mode_str}"
                    self.ctx.set_robot_error(err_msg)

    def _clean_ur_string(self, raw_str):
        import string
        printable = set(string.printable)

        start_idx = 0
        for i, char in enumerate(raw_str):
            if char in printable and (i + 1 < len(raw_str) and raw_str[i + 1] in printable):
                start_idx = i
                break
        return raw_str[start_idx:]


class SensorController:
    def __init__(self, ip, shared_context, port=54321):
        self.ip = ip
        self.port = port
        self.ctx = shared_context
        self.is_running = False
        self.thread = None
        self.client = None

    def start(self):
        if self.is_running: return
        self.is_running = True
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()
        print("[Sensor] Thread Started")

    def stop(self):
        self.is_running = False
        if self.thread:
            self.thread.join(timeout=1.0)
        print("[Sensor] Thread Stopped")

    def _worker(self):
        self.client = ModbusTcpClient(self.ip, port=self.port, framer=FramerType.RTU, timeout=2.0)

        while self.is_running:
            try:
                if not self.client.socket:
                    if self.client.connect():
                        try:
                            rr = self.client.read_input_registers(address=0, count=1, slave=1)

                            if rr.isError():
                                continue

                            self.ctx.set_sensor_msg("connected")
                            self.ctx.update_sensor_data(0.0, True)

                        except Exception as _:
                            self.client.close()
                            time.sleep(2.0)
                            continue
                    else:
                        self.ctx.set_sensor_msg("connect broken")
                        self.ctx.update_sensor_data(0.0, False)
                        time.sleep(2.0)
                        continue

                if not self.ctx.sensor_queue.empty():
                    cmd_type, val = self.ctx.sensor_queue.get(block=False)
                    self._handle_command(cmd_type, val)

                self._read_distance()

                time.sleep(0.1)

            except Exception as e:
                err_msg = str(e)
                if "No response" in err_msg or "10054" in err_msg:
                    err_msg = f"[Sensor] Connection Lost: {err_msg} (Reconnecting...)"
                else:
                    err_msg = f"[Sensor] Loop Error: {e}"

                self.ctx.set_sensor_msg(err_msg)
                self.ctx.update_sensor_data(0.0, False)

                try:
                    self.client.close()
                except:
                    pass

                time.sleep(2.0)

        if self.client:
            self.client.close()

    def _read_distance(self):
        rr = self.client.read_input_registers(address=0, count=2, slave=1)
        if not rr.isError():
            val_high = rr.registers[0]
            val_low = rr.registers[1]
            raw_value = (val_high << 16) | val_low
            dist = raw_value / 1000.0
            self.ctx.update_sensor_data(dist, True)
        else:
            pass

    def _handle_command(self, cmd_type, val):
        try:
            if cmd_type == 'laser':
                reg_val = 0 if val else 1
                self.client.write_registers(address=0x0010, values=[reg_val], slave=1)
                self.ctx.set_sensor_msg(f"激光 {'开启' if val else '关闭'}")

            elif cmd_type == 'teach':
                self.client.write_registers(address=0x0003, values=[1], slave=1)
                self.ctx.set_sensor_msg("单点示教完成")


            elif cmd_type == 'set_limits':
                high_mm, low_mm = val
                self._write_32bit_int(address=0x000C, value_mm=high_mm)
                self._write_32bit_int(address=0x000D, value_mm=low_mm)
                self.ctx.set_sensor_msg(f"阈值更新: H={high_mm}, L={low_mm}")

        except Exception as e:
            self.ctx.set_sensor_msg(f"指令失败: {e}")

    def _write_32bit_int(self, address, value_mm):
        val_int = int(value_mm * 1000)
        packed = struct.pack('>i', val_int)
        regs = struct.unpack('>HH', packed)
        self.client.write_registers(address=address, values=list(regs), slave=1)

class RobotSystemTester(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("UR 机械臂 & 传感器 综合测试工具 (PyQt6)")
        self.resize(1000, 800)

        self.ctx = SharedContext()
        self.monitor = None
        self.commander = None
        self.sensor = None

        self.is_connected = False
        self.last_error_msg = None
        self.init_ui()

        self.timer_ui = QTimer()
        self.timer_ui.timeout.connect(self.update_ui_data)

        self.timer_sensor = QTimer()
        self.timer_sensor.timeout.connect(self.update_sensor_data)

        self.jog_timer = QTimer()
        self.jog_timer.timeout.connect(self._on_jog_timer_tick)
        self.jog_current_vel = [0] * 6
        self.last_press_time = 0
        self.is_jogging = False

        self.is_physical_fd_active = False
        self.last_sensor_msg = ""

    def init_ui(self):
        main_widget = QWidget()
        self.setCentralWidget(main_widget)
        main_layout = QVBoxLayout()
        main_widget.setLayout(main_layout)

        main_layout.addWidget(self.create_connection_group())

        content_layout = QHBoxLayout()

        left_layout = QVBoxLayout()
        left_layout.addWidget(self.create_monitor_group())
        left_layout.addWidget(self.create_dashboard_group())
        left_layout.addWidget(self.create_log_group())

        right_layout = QVBoxLayout()
        right_layout.addWidget(self.create_robot_control_group())
        right_layout.addWidget(self.create_sensor_control_group())
        right_layout.addWidget(self.create_directional_control_group())

        content_layout.addLayout(left_layout, 1)
        content_layout.addLayout(right_layout, 1)

        main_layout.addLayout(content_layout)

    def create_connection_group(self):
        group = QGroupBox("系统连接")
        layout = QHBoxLayout()

        layout.addWidget(QLabel("机械臂 IP:"))
        self.ip_input = QLineEdit("172.30.38.165")
        layout.addWidget(self.ip_input)

        self.btn_connect = QPushButton("连接系统")
        self.btn_connect.clicked.connect(self.toggle_connection)
        layout.addWidget(self.btn_connect)

        self.lbl_status = QLabel("状态: 未连接")
        self.lbl_status.setStyleSheet("color: red; font-weight: bold;")
        layout.addWidget(self.lbl_status)

        group.setLayout(layout)
        return group

    def create_monitor_group(self):
        group = QGroupBox("30004 实时数据监控 (125Hz 数据源)")
        layout = QGridLayout()

        self.lbl_tcp_labels = []
        axis_names = ["X (m)", "Y (m)", "Z (m)", "Rx (rad)", "Ry (rad)", "Rz (rad)"]
        for i, name in enumerate(axis_names):
            layout.addWidget(QLabel(name), 0, i)
            val_lbl = QLabel("0.000")
            val_lbl.setStyleSheet("border: 1px solid gray;")
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.lbl_tcp_labels.append(val_lbl)
            layout.addWidget(val_lbl, 1, i)

        layout.addWidget(QLabel("关节角度 (rad):"), 2, 0, 1, 6)
        self.lbl_joint_labels = []
        for i in range(6):
            val_lbl = QLabel("0.00")
            val_lbl.setStyleSheet("border: 1px solid gray;")
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
            self.lbl_joint_labels.append(val_lbl)
            layout.addWidget(val_lbl, 3, i)

        self.lbl_robot_mode = QLabel("模式: 未知")
        self.lbl_safety_status = QLabel("安全状态: 未知")
        layout.addWidget(self.lbl_robot_mode, 4, 0, 1, 3)
        layout.addWidget(self.lbl_safety_status, 4, 3, 1, 3)

        group.setLayout(layout)
        return group

    def create_log_group(self):
        group = QGroupBox("30001 错误日志 & 系统消息")
        layout = QVBoxLayout()
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setStyleSheet("background-color: #2b2b2b; color: #dcdcdc; font-family: Consolas;")
        layout.addWidget(self.log_text)

        btn_clear = QPushButton("清空日志")
        btn_clear.clicked.connect(self.log_text.clear)
        layout.addWidget(btn_clear)

        group.setLayout(layout)
        return group

    def create_robot_control_group(self):
        group = QGroupBox("全方位运动控制 (长按连续 / 短按步进)")
        layout = QVBoxLayout()

        param_layout = QHBoxLayout()

        param_layout.addWidget(QLabel("距离步进(mm):"))
        self.step_input = QLineEdit("3.0")
        self.step_input.setFixedWidth(50)
        param_layout.addWidget(self.step_input)

        param_layout.addWidget(QLabel("角度步进(deg):"))
        self.rot_step_input = QLineEdit("5.0")
        self.rot_step_input.setFixedWidth(50)
        param_layout.addWidget(self.rot_step_input)

        layout.addLayout(param_layout)

        grid = QGridLayout()

        sp_t = 0.02
        sp_r = 0.2

        controls = [
            ("X (前后)", [sp_t, 0, 0, 0, 0, 0], [-sp_t, 0, 0, 0, 0, 0], 0),
            ("Y (左右)", [0, sp_t, 0, 0, 0, 0], [0, -sp_t, 0, 0, 0, 0], 1),
            ("Z (上下)", [0, 0, -sp_t, 0, 0, 0], [0, 0, sp_t, 0, 0, 0], 2),
            ("Rx (翻滚)", [0, 0, 0, sp_r, 0, 0], [0, 0, 0, -sp_r, 0, 0], 3),
            ("Ry (俯仰)", [0, 0, 0, 0, sp_r, 0], [0, 0, 0, 0, -sp_r, 0], 4),
            ("Rz (偏航)", [0, 0, 0, 0, 0, sp_r], [0, 0, 0, 0, 0, -sp_r], 5),
        ]

        grid.addWidget(QLabel("轴名称"), 0, 0)
        grid.addWidget(QLabel("正向 (+)"), 0, 1)
        grid.addWidget(QLabel("反向 (-)"), 0, 2)

        for label_text, pos_vec, neg_vec, row in controls:
            grid.addWidget(QLabel(label_text), row + 1, 0)
            btn_pos = QPushButton("+")
            btn_pos.setFixedHeight(40)
            btn_pos.setAutoRepeat(False)
            btn_pos.pressed.connect(lambda v=pos_vec: self.on_btn_pressed(v))
            btn_pos.released.connect(lambda v=pos_vec: self.on_btn_released(v))
            grid.addWidget(btn_pos, row + 1, 1)

            btn_neg = QPushButton("-")
            btn_neg.setFixedHeight(40)
            btn_neg.setAutoRepeat(False)
            btn_neg.pressed.connect(lambda v=neg_vec: self.on_btn_pressed(v))
            btn_neg.released.connect(lambda v=neg_vec: self.on_btn_released(v))
            grid.addWidget(btn_neg, row + 1, 2)

        layout.addLayout(grid)

        hbox_tool_rot = QHBoxLayout()

        btn_cw = QPushButton("⟳ 顺时针 90°")
        btn_cw.clicked.connect(lambda: self.quick_rotate_tool(-90))

        btn_ccw = QPushButton("⟲ 逆时针 90°")
        btn_ccw.clicked.connect(lambda: self.quick_rotate_tool(90))

        hbox_tool_rot.addWidget(btn_cw)
        hbox_tool_rot.addWidget(btn_ccw)
        layout.addLayout(hbox_tool_rot)

        layout.addSpacing(10)
        btn_stop = QPushButton("紧急停止 (STOP)")
        btn_stop.setStyleSheet("background-color: red; color: white; font-weight: bold;")
        btn_stop.clicked.connect(self.emergency_stop)
        layout.addWidget(btn_stop)

        btn_fd = QPushButton("开启拖动示教 (FreeDrive)")
        btn_fd.setCheckable(True)
        btn_fd.toggled.connect(self.toggle_freedrive)
        layout.addWidget(btn_fd)

        hbox_io = QHBoxLayout()

        hbox_io.addWidget(QLabel("工具DO索引:"))
        self.tool_io_idx = QLineEdit("0")
        self.tool_io_idx.setFixedWidth(40)
        self.tool_io_idx.setAlignment(Qt.AlignmentFlag.AlignCenter)
        hbox_io.addWidget(self.tool_io_idx)

        self.btn_tool_do = QPushButton("输出 OFF")
        self.btn_tool_do.setCheckable(True)
        self.btn_tool_do.setStyleSheet("background-color: #e0e0e0;")
        self.btn_tool_do.toggled.connect(self.toggle_tool_do)
        hbox_io.addWidget(self.btn_tool_do)


        layout.addLayout(hbox_io)

        group.setLayout(layout)
        return group

    def on_btn_pressed(self, vel_vector):
        if not self.commander or not self.is_connected: return

        self.last_press_time = time.time()
        self.jog_current_vel = vel_vector
        self.is_jogging = True

        self.jog_timer.start(60)

    def _on_jog_timer_tick(self):
        if not self.is_jogging: return
        current_pose = self.ctx.actual_TCP_pose

        if not current_pose or sum(abs(x) for x in current_pose) < 0.001:
            return

        self.commander.jog_continuous(self.jog_current_vel, current_pose)

    def on_btn_released(self, vel_vector):
        self.jog_timer.stop()
        self.is_jogging = False


        if not self.commander: return

        duration = time.time() - self.last_press_time

        if duration < 0.25:
            self._handle_short_press_step(vel_vector)
        else:
            self.commander.jog_stop()
            self.log("[Jog] 停止")

    def _handle_short_press_step(self, vel_vector):
        try:
            is_rotation = any(v != 0 for v in vel_vector[3:])

            if is_rotation:
                step_val = 0.2
                rx_dir = 1 if vel_vector[3] > 0 else (-1 if vel_vector[3] < 0 else 0)
                ry_dir = 1 if vel_vector[4] > 0 else (-1 if vel_vector[4] < 0 else 0)
                rz_dir = 1 if vel_vector[5] > 0 else (-1 if vel_vector[5] < 0 else 0)

                self.commander.move_relative_tool(
                    x=0, y=0, z=0,
                    rx=rx_dir * step_val,
                    ry=ry_dir * step_val,
                    rz=rz_dir * step_val,
                    v=0.5, a=0.5
                )
                self.log(f"[步进] 旋转 {step_val}°")

            else:
                step_val = 0.02

                x_dir = 1 if vel_vector[0] > 0 else (-1 if vel_vector[0] < 0 else 0)
                y_dir = 1 if vel_vector[1] > 0 else (-1 if vel_vector[1] < 0 else 0)
                z_dir = 1 if vel_vector[2] > 0 else (-1 if vel_vector[2] < 0 else 0)

                self.commander.move_relative_tool(
                    x=x_dir * step_val,
                    y=y_dir * step_val,
                    z=z_dir * step_val,
                    rx=0, ry=0, rz=0,
                    v=0.05, a=0.1
                )
                self.log(f"[步进] 平移 {step_val}mm")

        except ValueError:
            self.log("[错误] 步进值输入非法")

    def send_move_cmd_logic(self, dx_mm, dy_mm, dz_mm):
        self.commander.move_relative_tool(dx_mm, dy_mm, dz_mm)

    def toggle_tool_do(self, checked):
        if not self.commander:
            self.log("[错误] 未连接控制器")
            self.btn_tool_do.blockSignals(True)
            self.btn_tool_do.setChecked(not checked)
            self.btn_tool_do.blockSignals(False)
            return

        try:
            idx = int(self.tool_io_idx.text())

            self.commander.set_tool_digital_out(idx, checked)

            if checked:
                self.btn_tool_do.setText(f"DO[{idx}] 开启 (ON)")
                self.btn_tool_do.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
                self.log(f"工具端 DO[{idx}] -> 开启")
            else:
                self.btn_tool_do.setText(f"DO[{idx}] 关闭 (OFF)")
                self.btn_tool_do.setStyleSheet("background-color: #e0e0e0; color: black;")
                self.log(f"工具端 DO[{idx}] -> 关闭")

        except ValueError:
            self.log("[错误] IO索引请输入整数 (通常为 0 或 1)")
            self.btn_tool_do.blockSignals(True)
            self.btn_tool_do.setChecked(not checked)
            self.btn_tool_do.blockSignals(False)
    def create_sensor_control_group(self):
        group = QGroupBox("位移传感器控制 (Modbus 54321)")
        layout = QVBoxLayout()

        self.lbl_sensor_val = QLabel("距离: --- mm")
        self.lbl_sensor_val.setStyleSheet("font-size: 16px; font-weight: bold; color: blue;")
        self.lbl_sensor_val.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.lbl_sensor_val)

        h_layout = QHBoxLayout()

        self.btn_laser = QPushButton("开启激光")
        self.btn_laser.setCheckable(True)
        self.btn_laser.toggled.connect(self.toggle_laser)
        h_layout.addWidget(self.btn_laser)

        btn_teach = QPushButton("单点示教")
        btn_teach.clicked.connect(self.sensor_teach)
        h_layout.addWidget(btn_teach)

        layout.addLayout(h_layout)

        form_layout = QGridLayout()

        form_layout.addWidget(QLabel("上限(mm):"), 0, 0)
        self.thresh_high_input = QLineEdit("100.0")
        form_layout.addWidget(self.thresh_high_input, 0, 1)

        form_layout.addWidget(QLabel("下限(mm):"), 1, 0)
        self.thresh_low_input = QLineEdit("10.0")
        form_layout.addWidget(self.thresh_low_input, 1, 1)

        btn_set_thresh = QPushButton("应用阈值")
        btn_set_thresh.clicked.connect(self.set_sensor_limit)
        form_layout.addWidget(btn_set_thresh, 0, 2, 2, 1)

        layout.addLayout(form_layout)

        group.setLayout(layout)
        return group

    def create_directional_control_group(self):
        group = QGroupBox("方向控制")
        layout = QVBoxLayout()

        # 步进距离输入框
        step_layout = QHBoxLayout()
        step_layout.addWidget(QLabel("步进距离:"))
        self.step_distance_input = QLineEdit("1.0")
        self.step_distance_input.setValidator(QDoubleValidator(0.0, 999.99, 2))
        self.step_distance_input.setFixedWidth(80)
        step_layout.addWidget(self.step_distance_input)
        step_layout.addWidget(QLabel("mm"))
        step_layout.addStretch()
        layout.addLayout(step_layout)

        # 上下左右按钮布局 (十字形)
        grid_layout = QGridLayout()
        grid_layout.setSpacing(5)

        # 上按钮
        btn_up = QPushButton("↑ 上")
        btn_up.setFixedHeight(50)
        btn_up.clicked.connect(lambda: self.on_direction_button("上"))
        grid_layout.addWidget(btn_up, 0, 1)

        # 左按钮
        btn_left = QPushButton("← 左")
        btn_left.setFixedHeight(50)
        btn_left.clicked.connect(lambda: self.on_direction_button("左"))
        grid_layout.addWidget(btn_left, 1, 0)

        # 右按钮
        btn_right = QPushButton("→ 右")
        btn_right.setFixedHeight(50)
        btn_right.clicked.connect(lambda: self.on_direction_button("右"))
        grid_layout.addWidget(btn_right, 1, 2)

        # 下按钮
        btn_down = QPushButton("↓ 下")
        btn_down.setFixedHeight(50)
        btn_down.clicked.connect(lambda: self.on_direction_button("下"))
        grid_layout.addWidget(btn_down, 2, 1)

        layout.addLayout(grid_layout)
        group.setLayout(layout)
        return group

    def on_direction_button(self, direction):
        step = self.step_distance_input.text()
        print(f"[方向控制] 方向: {direction}, 步进距离: {step} mm")
        self.log(f"[方向控制] 方向: {direction}, 步进距离: {step} mm")

    def create_dashboard_group(self):
        group = QGroupBox("系统管理 (Dashboard: 29999)")
        layout = QGridLayout()

        btn_power = QPushButton("1. 上电 (Power On)")
        btn_power.clicked.connect(self.on_dash_power_on)
        layout.addWidget(btn_power, 0, 0)

        btn_brake = QPushButton("2. 松刹车 (Brake Release)")
        btn_brake.clicked.connect(self.on_dash_brake_release)
        layout.addWidget(btn_brake, 0, 1)

        btn_close_popup = QPushButton("关闭弹窗")
        btn_close_popup.clicked.connect(self.on_dash_close_popup)
        layout.addWidget(btn_close_popup, 1, 0)

        btn_unlock = QPushButton("解锁保护停止 (Unlock)")
        btn_unlock.clicked.connect(self.on_dash_unlock)
        layout.addWidget(btn_unlock, 1, 1)

        btn_recover = QPushButton("🛡️ 一键自动复位 (Recover)")
        btn_recover.setStyleSheet("font-weight: bold;")
        btn_recover.setToolTip("自动执行：关弹窗 -> 解锁 -> (如有需要)上电 -> 松刹车")
        btn_recover.clicked.connect(self.on_dash_smart_recover)
        layout.addWidget(btn_recover, 2, 0, 1, 2)

        btn_crash = QPushButton("💥 触发保护性停止 (Protective Stop)")
        btn_crash.setStyleSheet("background-color: orange; font-weight: bold;")
        btn_crash.setToolTip("发送超高加速度指令，强制触发安全停止")
        btn_crash.clicked.connect(self.trigger_fake_crash)

        btn_crash = QPushButton("💥 触发保护性停止 (Protective Stop)")
        btn_crash.setStyleSheet("background-color: orange; font-weight: bold;")
        btn_crash.setToolTip("发送超高加速度指令，强制触发安全停止")
        btn_crash.clicked.connect(self.trigger_fake_crash)
        layout.addWidget(btn_crash)

        group.setLayout(layout)
        return group

    def trigger_fake_crash(self):
        if not self.commander: return

        fake_crash_script = "speedl([1.0, 1.0, 1.0, 0, 0, 0], a=50.0, t=0.05)\n"

        self.commander._send_script(fake_crash_script)
        self.log("[测试] 已发送违规指令，等待触发保护性停止...")

    def log(self, msg):
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.append(f"[{timestamp}] {msg}")

    def toggle_connection(self):
        if not self.is_connected:
            ip = self.ip_input.text().strip()
            self.dash_client = DashboardClient(ip)
            self.log(f"正在连接到 {ip} ...")

            try:
                self.monitor = RobotDataMonitor(ip, self.ctx)
                self.monitor.start_monitoring()
                self.log("Monitor (30004/30001) 已启动")

                self.commander = ControlCommander(ip)
                if not self.commander.sock:
                    raise Exception("无法连接到 30003")
                self.log("Commander (30003) 已连接")

                self.sensor_monitor = SensorController(ip, self.ctx, port=54321)
                self.sensor_monitor.start()

                self.is_connected = True
                self.btn_connect.setText("断开连接")
                self.lbl_status.setText("状态: 已连接")
                self.lbl_status.setStyleSheet("color: green; font-weight: bold;")

                self.timer_ui.start(100)
                self.timer_sensor.start(500)

            except Exception as e:
                self.log(f"连接失败: {e}")
                self.emergency_stop()
        else:
            self.timer_ui.stop()
            self.timer_sensor.stop()

            if self.monitor: self.monitor.stop_monitoring()
            if self.commander: self.commander.close()
            if self.sensor: self.sensor_monitor.stop()

            self.is_connected = False
            self.btn_connect.setText("连接系统")
            self.lbl_status.setText("状态: 未连接")
            self.lbl_status.setStyleSheet("color: red; font-weight: bold;")
            self.log("已断开连接")

    def update_ui_data(self):
        if not self.is_connected: return

        snapshot = self.ctx.get_snapshot()

        pose = snapshot.get("pose", [0] * 6)
        for i, val in enumerate(pose):
            self.lbl_tcp_labels[i].setText(f"{val:.4f}")

        joints = snapshot.get("joints", [0] * 6)
        for i, val in enumerate(joints):
            self.lbl_joint_labels[i].setText(f"{val:.2f}")


        velocities = snapshot.get("velocities", [0] * 6)
        is_physically_moving = any(abs(v) > 0.01 for v in velocities)

        is_program_running = snapshot.get("running", False)
        alive = snapshot.get("robot_alive", False)
        mode = snapshot.get("mode", -1)

        status_text = f"模式: {mode} | 程序: {'运行中' if is_program_running else '停止'}"

        if is_physically_moving:
            status_text += " | [ ⚠️ 正在移动 ]"
            self.lbl_robot_mode.setStyleSheet("color: blue; font-weight: bold;")
        else:
            status_text += " | [ 静止 ]"
            self.lbl_robot_mode.setStyleSheet("color: black;")

        self.lbl_robot_mode.setText(status_text)

        err = self.ctx.latest_robot_error
        if err and err != self.last_error_msg:
            self.log(f"[ROBOT ERROR] {err}")
            self.log(f"[ROBOT ERROR] {err}")
            self.last_error_msg = err

        if not alive:
            self.lbl_status.setText("状态: 数据中断")
            self.lbl_status.setStyleSheet("color: orange; font-weight: bold;")
        else:
            self.lbl_status.setText("状态: 已连接")
            self.lbl_status.setStyleSheet("color: green; font-weight: bold;")

        io_bits = snapshot.get("io_bits", 0)
        is_di16_high = (io_bits & (1 << 16)) > 0

        if is_di16_high and not self.is_physical_fd_active:
            if self.commander:
                self.commander.freedrive_start()
                self.is_physical_fd_active = True
                self.log("[IO控制] 物理按钮按下 - 开启 FreeDrive")

        elif not is_di16_high and self.is_physical_fd_active:
            if self.commander:
                self.commander.freedrive_end()
                self.is_physical_fd_active = False
                self.log("[IO控制] 物理按钮松开 - 关闭 FreeDrive")

        sensor_snap = self.ctx.get_sensor_snapshot()

        if sensor_snap['connected']:
            self.lbl_sensor_val.setText(f"距离: {sensor_snap['distance']:.2f} mm")
        else:
            self.lbl_sensor_val.setText("距离: ---")

        msg = sensor_snap['msg']
        if msg and msg != self.last_sensor_msg:
            self.log(f"[Sensor] {msg}")
            self.last_sensor_msg = msg

    def update_sensor_data(self):
        if not self.is_connected or not self.sensor: return

        try:
            val = self.sensor.get_distance()
            if val is not None:
                self.lbl_sensor_val.setText(f"距离: {val:.2f} mm")
            else:
                self.lbl_sensor_val.setText("距离: Error")
        except Exception as e:
            print(f"Sensor read error: {e}")

    def send_move_cmd(self, x_dir, y_dir, z_dir):
        if not self.commander: return
        try:

            step = float(self.step_input.text())
            cmd_x = (x_dir / 10.0) * step if x_dir != 0 else 0
            cmd_y = (y_dir / 10.0) * step if y_dir != 0 else 0
            cmd_z = (z_dir / 10.0) * step if z_dir != 0 else 0

            self.commander.move_relative_tool(cmd_x, cmd_y, cmd_z)
            self.log(f"发送移动: {cmd_x}, {cmd_y}, {cmd_z}")
        except ValueError:
            self.log("输入步进值错误")

    def send_rotate_cmd(self):
        if not self.commander: return
        try:
            idx = int(self.joint_idx_input.text())
            deg = float(self.joint_deg_input.text())

            current_joints = self.ctx.joint_angles
            self.commander.rotate_joint_relative(idx, deg, current_joints)
            self.log(f"发送旋转: 关节{idx} 转 {deg}度")
        except Exception as e:
            self.log(f"旋转指令错误: {e}")

    def quick_rotate_tool(self, angle_deg):
        if not self.commander:
            self.log("[错误] 未连接控制器")
            return

        try:
            joint_index = 5

            current_joints = self.ctx.actual_q

            if not current_joints or all(v == 0 for v in current_joints):
                self.log("[错误] 无法获取当前关节角度，请检查连接")
                return

            self.commander.rotate_joint_relative(joint_index, angle_deg, current_joints, v=0.5, a=0.5)

            direction = "逆时针" if angle_deg > 0 else "顺时针"
            self.log(f"发送指令: 末端 {direction} 旋转 90度")
            print(self.commander.is_robot_steady(self.ctx))

        except Exception as e:
            self.log(f"执行旋转失败: {e}")

    def emergency_stop(self):
        if self.commander:
            self.commander.stop()
        self.log("!!! 发送停止指令 !!!")

    def toggle_freedrive(self, checked):
        if not self.commander: return
        if checked:
            self.commander.freedrive_start()
            self.log("进入 FreeDrive 模式")
        else:
            self.commander.freedrive_end()
            self.log("退出 FreeDrive 模式")


    def toggle_laser(self, checked):
        self.ctx.sensor_queue.put(('laser', checked))
        self.btn_laser.setText("关闭激光" if checked else "开启激光")

    def sensor_teach(self):
        self.ctx.sensor_queue.put(('teach', None))

    def set_sensor_limit(self):
        try:
            val_high = float(self.thresh_high_input.text())
            val_low = float(self.thresh_low_input.text())

            if val_low >= val_high:
                self.log("[警告] 下限必须小于上限")
                return

            self.ctx.sensor_queue.put(('set_limits', (val_high, val_low)))

        except ValueError:
            self.log("阈值输入非法，请输入数字")


    def _check_dash_conn(self):
        """辅助函数：检查 Dashboard 是否连接"""
        if not self.is_connected or not hasattr(self, 'dash_client'):
            self.log("[错误] 请先连接系统")
            return False
        return True

    def on_dash_power_on(self):
        if not self._check_dash_conn(): return
        resp = self.dash_client.power_on()
        self.log(f"[Dashboard] 上电: {resp}")

    def on_dash_brake_release(self):
        if not self._check_dash_conn(): return
        resp = self.dash_client.brake_release()
        self.log(f"[Dashboard] 松刹车: {resp}")

    def on_dash_close_popup(self):
        if not self._check_dash_conn(): return
        resp1 = self.dash_client.close_safety_popup()
        resp2 = self.dash_client.close_general_popup()
        self.log(f"[Dashboard] 关闭弹窗: Safety={resp1}, General={resp2}")

    def on_dash_unlock(self):
        if not self._check_dash_conn(): return
        resp = self.dash_client.unlock_protective_stop()
        self.log(f"[Dashboard] 解锁保护停止: {resp}")

    def on_dash_smart_recover(self):
        if not self._check_dash_conn(): return

        reply = QMessageBox.question(self, '确认复位',
                                     "将自动执行：关闭弹窗 -> 解锁 -> 上电 -> 松刹车。\n机械臂可能会动作，确定执行吗？",
                                     QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                                     QMessageBox.StandardButton.No)

        if reply == QMessageBox.StandardButton.Yes:
            self.log("[Dashboard] 开始自动复位流程 (界面可能会短暂卡顿)...")
            QApplication.processEvents()

            try:
                self.dash_client.recover_from_protective_stop()
                self.log("[Dashboard] 复位指令发送完成")
            except Exception as e:
                self.log(f"[Dashboard] 复位异常: {e}")

if __name__ == '__main__':
    app = QApplication(sys.argv)
    window = RobotSystemTester()
    window.show()
    sys.exit(app.exec())