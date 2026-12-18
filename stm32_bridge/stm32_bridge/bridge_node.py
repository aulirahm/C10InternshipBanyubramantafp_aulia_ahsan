"""Node ROS2: jembatan serial (FT232RL / USART2) <-> topic ROS2.

Subscribe:
  thruster_cmd  std_msgs/Float32MultiArray   6 nilai, -1.0..+1.0 (urutan T1..T6)
  kill          std_msgs/Bool                True = KILL (thruster mati), False = ARM

Publish:
  imu/data_raw  sensor_msgs/Imu              acc (m/s^2), gyro (rad/s); hanya jika IMU STM32 OK
  depth         std_msgs/Float32             meter (SIMULASI jika sensor depth belum dipakai)
  stm32/status  std_msgs/UInt8               bit0 KILL, bit1 FAILSAFE, bit2 IMU_OK, bit3 DEPTH_REAL
  stm32/killed  std_msgs/Bool

Keselamatan (berlapis):
  1. Node mengirim frame ke STM32 terus-menerus (20 Hz). Node mati / kabel lepas
     -> STM32 men-KILL sendiri setelah 500 ms.
  2. Jika tidak ada thruster_cmd selama 'cmd_timeout' detik -> thruster dikirim netral.
  3. Setelah KILL oleh failsafe atau reset STM32, node TIDAK meng-ARM ulang otomatis.
     Kirim kill=False lagi secara sengaja.
  4. Serial putus / tersambung ulang -> status kembali disarmed.
"""
import math
import time

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Float32MultiArray, UInt8

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # rclpy lama
    class ExternalShutdownException(Exception):
        pass

from .protocol import (
    MSG_CMD_KILL, MSG_CMD_THRUSTER, MSG_TELEMETRY,
    FrameParser, Telemetry, build, decode_telemetry, thruster_payload,
)

G = 9.80665
DEG2RAD = math.pi / 180.0

ARM_RETRY_S = 0.25      # kirim ulang ARM jika STM32 belum melapor ARMED
ARM_GRACE_S = 0.6       # setelah ARM, abaikan status failsafe lama selama ini
TELEM_STALE_S = 0.5     # telemetri lebih tua dari ini dianggap basi
NEUTRAL = [0.0] * 6


class Stm32Bridge(Node):

    def __init__(self) -> None:
        super().__init__('stm32_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('cmd_timeout', 1.0)        # detik, gunakan float (mis. 1.0)
        self.declare_parameter('send_rate_hz', 20.0)      # harus >= 4 Hz (failsafe STM32 = 500 ms)
        self.declare_parameter('publish_sim_depth', True)

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        send_rate = max(4.0, float(self.get_parameter('send_rate_hz').value))
        self.publish_sim_depth = bool(self.get_parameter('publish_sim_depth').value)

        # --- publisher / subscriber ---
        self.pub_imu = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.pub_depth = self.create_publisher(Float32, 'depth', 10)
        self.pub_status = self.create_publisher(UInt8, 'stm32/status', 10)
        self.pub_killed = self.create_publisher(Bool, 'stm32/killed', 10)
        self.create_subscription(Float32MultiArray, 'thruster_cmd', self.on_thruster_cmd, 10)
        self.create_subscription(Bool, 'kill', self.on_kill, 10)

        # --- state ---
        self.ser = None
        self.parser = FrameParser()
        self.armed_requested = False
        self.thr_cmd = list(NEUTRAL)
        self.thr_stamp = -1e9
        self.telem = None            # Telemetry terakhir
        self.telem_stamp = -1e9
        self.prev_status = None
        self.prev_tick = None
        self.last_arm_sent = -1e9
        self.cmd_stale_logged = False

        self.open_serial()
        self.create_timer(0.01, self.tick_read)
        self.create_timer(1.0 / send_rate, self.tick_send)
        self.create_timer(1.0, self.tick_reconnect)

    # ------------------------------------------------------------------ serial
    def open_serial(self) -> bool:
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().warn(f'Gagal membuka {self.port}: {e}', throttle_duration_sec=5.0)
            return False
        self.parser = FrameParser()
        self.armed_requested = False
        self.telem = None
        self.telem_stamp = -1e9
        self.prev_status = None
        self.prev_tick = None
        self.get_logger().info(f'Serial {self.port} @ {self.baud} terhubung (status: DISARMED)')
        return True

    def drop_serial(self, reason: str) -> None:
        self.get_logger().error(f'Serial terputus: {reason}. Status kembali DISARMED.')
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.armed_requested = False

    def write(self, data: bytes) -> bool:
        if self.ser is None:
            return False
        try:
            self.ser.write(data)
            return True
        except (serial.SerialException, OSError) as e:
            self.drop_serial(str(e))
            return False

    def tick_reconnect(self) -> None:
        if self.ser is None:
            self.open_serial()

    # --------------------------------------------------------------- dari ROS2
    def on_thruster_cmd(self, msg: Float32MultiArray) -> None:
        vals = list(msg.data)
        if len(vals) != 6:
            self.get_logger().warn('thruster_cmd harus berisi 6 nilai (-1.0..1.0)',
                                   throttle_duration_sec=2.0)
            return
        self.thr_cmd = vals
        self.thr_stamp = time.monotonic()

    def on_kill(self, msg: Bool) -> None:
        if msg.data:
            self.armed_requested = False
            self.thr_cmd = list(NEUTRAL)
            self.write(build(MSG_CMD_KILL, b'\x01'))
            self.get_logger().info('KILL dikirim ke STM32')
        else:
            if self.ser is None:
                self.get_logger().warn('Serial belum terhubung, ARM diabaikan')
                return
            self.thr_cmd = list(NEUTRAL)
            self.thr_stamp = -1e9            # perintah lama tidak boleh ikut berlaku
            self.armed_requested = True
            self.send_arm()
            self.get_logger().info('ARM dikirim ke STM32')

    def send_arm(self) -> None:
        self.last_arm_sent = time.monotonic()
        self.write(build(MSG_CMD_KILL, b'\x00'))

    # ---------------------------------------------------------- kirim berkala
    def tick_send(self) -> None:
        if self.ser is None:
            return
        now = time.monotonic()

        if now - self.telem_stamp > 2.0:
            self.get_logger().warn('Tidak ada telemetri dari STM32 (cek wiring TX/RX, GND, baud)',
                                   throttle_duration_sec=5.0)

        if not self.armed_requested:
            self.write(build(MSG_CMD_KILL, b'\x01'))     # KILL berulang = keep-alive yang aman
            return

        fresh = (now - self.telem_stamp) < TELEM_STALE_S and self.telem is not None
        since_arm = now - self.last_arm_sent

        if fresh and self.telem.killed and self.telem.failsafe and since_arm > ARM_GRACE_S:
            self.get_logger().error('STM32 masuk FAILSAFE (data terputus > 500 ms). '
                                    'Thruster mati; kirim kill=False untuk ARM ulang.')
            self.armed_requested = False
            self.write(build(MSG_CMD_KILL, b'\x01'))
            return

        stm_killed = (not fresh) or self.telem.killed
        if stm_killed and since_arm > ARM_RETRY_S:
            self.send_arm()                              # ARM mungkin hilang/rusak -> ulangi

        if now - self.thr_stamp <= self.cmd_timeout:
            cmd = self.thr_cmd
            self.cmd_stale_logged = False
        else:
            cmd = NEUTRAL
            if not self.cmd_stale_logged:
                self.get_logger().warn(f'thruster_cmd tidak diterima > {self.cmd_timeout:.1f} s, '
                                       'thruster dikirim netral')
                self.cmd_stale_logged = True
        self.write(build(MSG_CMD_THRUSTER, thruster_payload(cmd)))

    # --------------------------------------------------------------- terima
    def tick_read(self) -> None:
        if self.ser is None:
            return
        try:
            data = self.ser.read(512)
        except (serial.SerialException, OSError) as e:
            self.drop_serial(str(e))
            return
        if not data:
            return
        for msg_type, payload in self.parser.feed(data):
            if msg_type == MSG_TELEMETRY:
                tel = decode_telemetry(payload)
                if tel is not None:
                    self.on_telemetry(tel)

    def on_telemetry(self, tel: Telemetry) -> None:
        self.telem = tel
        self.telem_stamp = time.monotonic()
        log = self.get_logger()

        # Reset STM32 (tick_ms mundur) saat ARMED -> jangan ARM otomatis
        if self.prev_tick is not None and tel.tick_ms < self.prev_tick:
            log.warn('STM32 ter-RESET. Status DISARMED; kirim kill=False untuk ARM ulang.')
            self.armed_requested = False
        self.prev_tick = tel.tick_ms

        if self.prev_status is None:
            log.info(f'Telemetri pertama: killed={tel.killed} imu_ok={tel.imu_ok} '
                     f'depth={"ASLI" if tel.depth_real else "SIMULASI"}')
        else:
            changed = tel.status ^ self.prev_status
            if changed & 0x01:
                log.info('STM32: KILL aktif' if tel.killed else 'STM32: ARMED')
            if changed & 0x04 and not tel.imu_ok:
                log.warn('STM32: IMU tidak OK')
        self.prev_status = tel.status

        self.pub_status.publish(UInt8(data=tel.status))
        self.pub_killed.publish(Bool(data=tel.killed))

        if tel.depth_real or self.publish_sim_depth:
            self.pub_depth.publish(Float32(data=float(tel.depth_m)))

        if tel.imu_ok:
            imu = Imu()
            imu.header.stamp = self.get_clock().now().to_msg()
            imu.header.frame_id = self.frame_id
            imu.linear_acceleration.x = tel.acc_g[0] * G
            imu.linear_acceleration.y = tel.acc_g[1] * G
            imu.linear_acceleration.z = tel.acc_g[2] * G
            imu.angular_velocity.x = tel.gyro_dps[0] * DEG2RAD
            imu.angular_velocity.y = tel.gyro_dps[1] * DEG2RAD
            imu.angular_velocity.z = tel.gyro_dps[2] * DEG2RAD
            imu.orientation_covariance[0] = -1.0          # orientasi tidak tersedia
            self.pub_imu.publish(imu)

    # --------------------------------------------------------------- shutdown
    def safe_shutdown(self) -> None:
        """Dipanggil saat node berhenti: KILL beberapa kali lalu tutup serial."""
        if self.ser is None:
            return
        try:
            for _ in range(3):
                self.ser.write(build(MSG_CMD_KILL, b'\x01'))
                time.sleep(0.02)
            self.ser.close()
        except Exception:
            pass
        self.ser = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Stm32Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.safe_shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
