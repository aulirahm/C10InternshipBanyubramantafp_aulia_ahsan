"""Node ROS2: kontrol thruster dengan joystick PS / Xbox.

Subscribe:
  joy            sensor_msgs/Joy     dari joy_node
  stm32/killed   std_msgs/Bool       umpan balik dari stm32_bridge

Publish (dipakai stm32_bridge, firmware STM32 TIDAK diubah):
  thruster_cmd   std_msgs/Float32MultiArray   6 nilai -1.0..1.0
  kill           std_msgs/Bool                True = KILL, False = ARM

Kontrol (indeks default = layout Xbox; WAJIB dicek dengan 'ros2 run stm32_bridge joy_probe'):
  START (7)            ARM / jalankan thruster      (hanya jika semua stik di tengah)
  BACK  (6)            KILL / matikan thruster      (prioritas tertinggi)
  Stik kiri Y  (1)     maju / mundur   -> T1..T4 (gains_left + gains_right)
  Stik kiri X  (0)     belok kiri/kanan -> kiri (+): hanya T3-T4 kanan; kanan (-): hanya T1-T2 kiri
  Stik kanan Y (4)     naik / turun    -> T5-T6 (gains_vertical)
  RB (5) / LB (4)      maju / mundur manual dengan kecepatan = 'speed' (tahan tombol)
  Y (3) / A (0)        naikkan / turunkan 'speed' (batas kecepatan) per 'speed_step'

Keselamatan:
  - Awal selalu DISARMED. ARM ditolak jika stik tidak di tengah atau STM32/bridge tidak terhubung.
  - Joystick diam > joy_timeout -> KILL.
  - STM32 melapor KILL (failsafe / reset) -> kembali DISARMED, harus tekan START lagi.
  - Perubahan perintah dibatasi 'ramp_rate' per detik (mengurangi lonjakan arus).
"""
import time
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32MultiArray

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # rclpy lama
    class ExternalShutdownException(Exception):
        pass

DISARMED = 0
ARMED = 1
ARM_GRACE_S = 1.5       # setelah ARM, beri waktu STM32 melapor ARMED
LINK_TIMEOUT_S = 1.0    # stm32/killed lebih lama dari ini = bridge/STM32 tidak terhubung


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def mix_diff_turn(fwd: float, turn: float, limit: float) -> Tuple[float, float]:
    """Hitung dorongan (kiri, kanan) dari perintah maju dan belok (+kiri, -kanan).

    Belok memakai dorongan berlawanan:
      belok kiri  -> kanan (T3-T4) maju, kiri (T1-T2) mundur
      belok kanan -> kiri (T1-T2) maju, kanan (T3-T4) mundur
    Jika salah satu sisi menabrak batas 'limit', kedua sisi digeser bersama
    sehingga selisihnya (kemampuan berbelok) tetap terjaga.
    """
    left = fwd - turn
    right = fwd + turn

    over = max(left, right) - limit
    if over > 0.0:
        left -= over
        right -= over

    under = -limit - min(left, right)
    if under > 0.0:
        left += under
        right += under

    return clamp(left, -limit, limit), clamp(right, -limit, limit)

class JoystickTeleop(Node):

    def __init__(self) -> None:
        super().__init__('joystick_teleop')

        dp = self.declare_parameter
        dp('axis_forward', 1)
        dp('axis_forward_scale', 1.0)       # -1.0 jika arah stik terbalik
        dp('axis_turn', 0)
        dp('axis_turn_scale', 1.0)          # -1.0 jika arah belok terbalik
        dp('axis_vertical', 4)
        dp('axis_vertical_scale', 1.0)      # -1.0 jika arah stik terbalik
        dp('deadzone', 0.08)
        dp('analog_min', 0.1)
        dp('analog_use_speed_limit', True)
        dp('btn_arm', [7])
        dp('btn_kill', [6])
        dp('btn_speed_up', 3)
        dp('btn_speed_down', 0)
        dp('btn_manual_fwd', 5)
        dp('btn_manual_rev', 4)
        dp('speed_initial', 0.3)
        dp('speed_min', 0.1)
        dp('speed_max', 1.0)
        dp('speed_step', 0.1)
        # Matriks thruster T1..T6: kiri (T1-T2), kanan (T3-T4), vertikal (T5-T6)
        dp('gains_left', [1.0, 1.0, 0.0, 0.0, 0.0, 0.0])
        dp('gains_right', [0.0, 0.0, 1.0, 1.0, 0.0, 0.0])
        dp('gains_vertical', [0.0, 0.0, 0.0, 0.0, 1.0, 1.0])
        dp('rate_hz', 50.0)
        dp('joy_timeout', 0.0)
        dp('ramp_rate', 5.0)                # satuan/detik; 0 = tanpa pembatas
        dp('require_neutral_to_arm', True)
        dp('require_stm_link', True)

        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.axis_forward = int(gp('axis_forward'))
        self.axis_forward_scale = float(gp('axis_forward_scale'))
        self.axis_turn = int(gp('axis_turn'))
        self.axis_turn_scale = float(gp('axis_turn_scale'))
        self.axis_vertical = int(gp('axis_vertical'))
        self.axis_vertical_scale = float(gp('axis_vertical_scale'))
        self.deadzone = clamp(float(gp('deadzone')), 0.0, 0.9)
        self.analog_min = clamp(float(gp('analog_min')), 0.0, 0.9)
        self.analog_use_speed_limit = bool(gp('analog_use_speed_limit'))
        self.btn_arm = [int(x) for x in gp('btn_arm')]
        self.btn_kill = [int(x) for x in gp('btn_kill')]
        self.btn_speed_up = int(gp('btn_speed_up'))
        self.btn_speed_down = int(gp('btn_speed_down'))
        self.btn_manual_fwd = int(gp('btn_manual_fwd'))
        self.btn_manual_rev = int(gp('btn_manual_rev'))
        self.speed_min = float(gp('speed_min'))
        self.speed_max = float(gp('speed_max'))
        self.speed_step = float(gp('speed_step'))
        self.speed = clamp(float(gp('speed_initial')), self.speed_min, self.speed_max)
        self.gains_left = self._load_gains('gains_left', [1.0, 1.0, 0.0, 0.0, 0.0, 0.0])
        self.gains_right = self._load_gains('gains_right', [0.0, 0.0, 1.0, 1.0, 0.0, 0.0])
        self.gains_vertical = self._load_gains('gains_vertical', [0.0, 0.0, 0.0, 0.0, 1.0, 1.0])
        self.joy_timeout = float(gp('joy_timeout'))
        self.ramp_rate = float(gp('ramp_rate'))
        self.require_neutral = bool(gp('require_neutral_to_arm'))
        self.require_link = bool(gp('require_stm_link'))
        rate = max(10.0, float(gp('rate_hz')))

        self.pub_cmd = self.create_publisher(Float32MultiArray, 'thruster_cmd', 10)
        self.pub_kill = self.create_publisher(Bool, 'kill', 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_subscription(Bool, 'stm32/killed', self.on_stm_killed, 10)

        self.state = DISARMED
        self.joy = None
        self.joy_stamp = -1e9
        self.prev_buttons = []
        self.cmd = [0.0] * 6
        self.arm_time = -1e9
        self.stm_killed = None
        self.stm_stamp = -1e9
        self.last_tick = time.monotonic()
        self.last_kill_pub = -1e9
        self.warned_idx = set()

        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'Teleop siap (DISARMED). speed={self.speed:.2f}. START = ARM, BACK = KILL.')

    # ------------------------------------------------------------ input helpers
    def axis(self, idx: int) -> float:
        if self.joy is not None and 0 <= idx < len(self.joy.axes):
            return float(self.joy.axes[idx])
        self._warn_index('axis', idx)
        return 0.0

    def button(self, idx: int) -> bool:
        if self.joy is not None and 0 <= idx < len(self.joy.buttons):
            return bool(self.joy.buttons[idx])
        return False

    def _warn_index(self, kind: str, idx: int) -> None:
        if self.joy is not None and (kind, idx) not in self.warned_idx:
            self.warned_idx.add((kind, idx))
            self.get_logger().error(f'{kind} index {idx} tidak ada di pesan joy. '
                                    'Cek dengan: ros2 run stm32_bridge joy_probe')

    def _load_gains(self, name: str, fallback: List[float]) -> List[float]:
        """Ambil daftar 6 gain thruster dari parameter ROS."""
        vals = [float(x) for x in self.get_parameter(name).value]
        if len(vals) != 6:
            self.get_logger().error(f'{name} harus 6 nilai; memakai default {fallback}')
            return list(fallback)
        return vals

    def _scaled_axis(self, idx: int, scale: float) -> float:
        a = self.axis(idx) * scale
        mag = abs(a)
        if mag <= self.deadzone:
            return 0.0
        t = clamp((mag - self.deadzone) / (1.0 - self.deadzone), 0.0, 1.0)
        hi = self.speed if self.analog_use_speed_limit else 1.0
        lo = min(self.analog_min, hi)
        out = lo + t * (hi - lo)
        return out if a > 0 else -out

    def target_axes(self) -> Tuple[float, float, float]:
        """Kembalikan (maju_mundur, belok, naik_turun) masing-masing -1..1."""
        manual = ((1.0 if self.button(self.btn_manual_fwd) else 0.0)
                  - (1.0 if self.button(self.btn_manual_rev) else 0.0)) * self.speed
        fwd = clamp(self._scaled_axis(self.axis_forward, self.axis_forward_scale) + manual, -1.0, 1.0)
        turn = clamp(self._scaled_axis(self.axis_turn, self.axis_turn_scale), -1.0, 1.0)
        vert = clamp(self._scaled_axis(self.axis_vertical, self.axis_vertical_scale), -1.0, 1.0)
        return fwd, turn, vert

    # ---------------------------------------------------------------- callbacks
    def on_stm_killed(self, msg: Bool) -> None:
        self.stm_killed = bool(msg.data)
        self.stm_stamp = time.monotonic()

    def on_joy(self, msg: Joy) -> None:
        self.joy = msg
        self.joy_stamp = time.monotonic()

        buttons = list(msg.buttons)
        rising = {i for i, b in enumerate(buttons)
                  if b and not (i < len(self.prev_buttons) and self.prev_buttons[i])}
        self.prev_buttons = buttons

        if rising & set(self.btn_kill):          # KILL selalu menang
            self.do_kill('tombol KILL')
            return
        if rising & set(self.btn_arm):
            self.do_arm()
        if self.btn_speed_up in rising:
            self.change_speed(+self.speed_step)
        if self.btn_speed_down in rising:
            self.change_speed(-self.speed_step)

    # ------------------------------------------------------------------ aksi
    def change_speed(self, delta: float) -> None:
        new = round(clamp(self.speed + delta, self.speed_min, self.speed_max), 3)
        if new == self.speed:
            self.get_logger().info(f'Batas speed sudah di {self.speed:.0%} (min {self.speed_min:.0%}, '
                                   f'maks {self.speed_max:.0%})')
            return
        self.speed = new
        self.get_logger().info(f'Batas speed = {self.speed:.0%}')

    def do_arm(self) -> None:
        if self.state == ARMED:
            return
        now = time.monotonic()
        if self.require_link and (now - self.stm_stamp) > LINK_TIMEOUT_S:
            self.get_logger().warn('ARM ditolak: STM32/bridge tidak terhubung '
                                   '(stm32/killed tidak diterima). Jalankan bridge_node.')
            return
        if self.require_neutral and any(v != 0.0 for v in self.target_axes()):
            self.get_logger().warn('ARM ditolak: kembalikan semua stik ke tengah dan lepas tombol manual.')
            return
        self.cmd = [0.0] * 6
        self.state = ARMED
        self.arm_time = now
        self.pub_kill.publish(Bool(data=False))
        self.get_logger().info('ARMED: thruster aktif.')

    def do_kill(self, reason: str) -> None:
        was_armed = self.state == ARMED
        self.state = DISARMED
        self.cmd = [0.0] * 6
        self.pub_kill.publish(Bool(data=True))
        self.pub_cmd.publish(Float32MultiArray(data=list(self.cmd)))
        self.last_kill_pub = time.monotonic()
        if was_armed:
            self.get_logger().warn(f'KILL: {reason}. Tekan START untuk ARM lagi.')

    # ------------------------------------------------------------------- loop
    def tick(self) -> None:
        now = time.monotonic()
        dt = clamp(now - self.last_tick, 0.0, 0.2)
        self.last_tick = now

        if self.state == ARMED:
            if self.joy_timeout > 0.0 and now - self.joy_stamp > self.joy_timeout:
                self.do_kill('data joystick berhenti (joystick terlepas?)')
            elif now - self.arm_time > ARM_GRACE_S:
                if self.stm_killed or (now - self.stm_stamp) > LINK_TIMEOUT_S:
                    self.do_kill('STM32 melaporkan KILL / hubungan terputus')

        elif self.stm_killed is False and now - self.last_kill_pub > 1.0:
            # Kita DISARMED tetapi STM32 masih ARMED (mis. di-ARM dari tempat lain) -> sinkronkan
            self.pub_kill.publish(Bool(data=True))
            self.last_kill_pub = now

        if self.state == ARMED:
            fwd, turn, vert = self.target_axes()
            limit = self.speed if self.analog_use_speed_limit else 1.0
            left, right = mix_diff_turn(fwd, turn, limit)
            targets = [
                clamp(
                    left * self.gains_left[i]
                    + right * self.gains_right[i]
                    + vert * self.gains_vertical[i],
                    -1.0,
                    1.0,
                )
                for i in range(6)
            ]
            step = self.ramp_rate * dt if self.ramp_rate > 0 else 1e9
            for i in range(6):
                self.cmd[i] += clamp(targets[i] - self.cmd[i], -step, step)
        else:
            self.cmd = [0.0] * 6

        self.pub_cmd.publish(Float32MultiArray(data=[float(c) for c in self.cmd]))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JoystickTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.do_kill('node dihentikan')
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
