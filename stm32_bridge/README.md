# stm32_bridge

Jembatan serial STM32 (Blue Pill + FT232RL, USART2) <-> topic ROS2.

## Build
```bash
cd ~/ros2_ws/src && cp -r /path/ke/stm32_bridge .
sudo apt install python3-serial          # atau: pip install pyserial
cd ~/ros2_ws && colcon build --packages-select stm32_bridge
source install/setup.bash
sudo usermod -aG dialout $USER           # sekali saja, lalu login ulang (akses /dev/ttyUSB0)
```

## Jalankan
```bash
ros2 run stm32_bridge bridge_node --ros-args -p port:=/dev/ttyUSB0
# atau
ros2 launch stm32_bridge bridge.launch.py port:=/dev/ttyUSB0
```

## Topic
| Topic | Tipe | Arah | Keterangan |
|---|---|---|---|
| `thruster_cmd` | `std_msgs/Float32MultiArray` | masuk | 6 nilai -1.0..1.0 (T1..T6). Publish terus (>= 5 Hz) |
| `kill` | `std_msgs/Bool` | masuk | `True` = KILL, `False` = ARM |
| `imu/data_raw` | `sensor_msgs/Imu` | keluar | m/s^2 dan rad/s, tanpa orientasi |
| `depth` | `std_msgs/Float32` | keluar | meter (SIMULASI bila sensor depth belum dipakai) |
| `stm32/status` | `std_msgs/UInt8` | keluar | bit0 KILL, bit1 FAILSAFE, bit2 IMU_OK, bit3 DEPTH_REAL |
| `stm32/killed` | `std_msgs/Bool` | keluar | True bila thruster tanpa daya |

## Uji cepat
```bash
ros2 topic pub --once /kill std_msgs/msg/Bool "{data: false}"          # ARM
ros2 topic pub -r 10 /thruster_cmd std_msgs/msg/Float32MultiArray "{data: [0.2,0,0,0,0,0]}"
ros2 topic pub --once /kill std_msgs/msg/Bool "{data: true}"           # KILL
ros2 topic echo /stm32/status
```

## Perilaku keselamatan
- Boot dan reset STM32 selalu KILL; thruster hanya hidup setelah ARM yang disengaja.
- Tidak ada frame dari node > 500 ms -> STM32 KILL sendiri (failsafe).
- Tidak ada `thruster_cmd` > `cmd_timeout` (1.0 s) -> thruster dikirim netral.
- Setelah failsafe, reset STM32, atau serial putus: node TIDAK meng-ARM ulang otomatis.

## Tes tanpa ROS / hardware
```bash
python3 test/test_protocol.py
python3 test/sim_node_logic.py
```

---

# Kontrol joystick (PS / Xbox)

Node `joystick_teleop` mengubah input joystick menjadi `thruster_cmd` dan `kill` untuk `bridge_node`.
Firmware STM32 tidak diubah.

## Persiapan
```bash
sudo apt install ros-$ROS_DISTRO-joy
cd ~/ros2_ws && colcon build --packages-select stm32_bridge && source install/setup.bash
```

## Langkah 1: cek nomor axis / tombol joystick Anda (WAJIB, beda tiap controller & driver)
```bash
ros2 run joy joy_node                      # terminal 1
ros2 run stm32_bridge joy_probe            # terminal 2, lalu gerakkan stik / tekan tombol
```
Catat nomornya, lalu sesuaikan `config/teleop.yaml` (edit di `src/stm32_bridge/config/` lalu build ulang).

## Langkah 2: jalankan semuanya
```bash
ros2 launch stm32_bridge teleop.launch.py port:=/dev/ttyUSB0
```

## Kontrol (default layout Xbox)
| Input | Fungsi |
|---|---|
| START | ARM / jalankan thruster (ditolak jika stik tidak di tengah) |
| BACK | KILL / matikan thruster (prioritas tertinggi) |
| Stik kiri atas/bawah | maju/mundur (`T1..T4` sama besar), mengikuti `speed` |
| Stik kiri kiri/kanan | belok kiri (hanya `T3-T4` kanan lebih besar) / belok kanan (hanya `T1-T2` kiri lebih besar) |
| Stik kanan atas/bawah | naik/turun (`T5-T6`), mengikuti `speed` |
| RB / LB (tahan) | maju / mundur manual (`T1..T4`) dengan kecepatan = `speed` |
| Y / A | naikkan / turunkan `speed` (10 % per tekan, 10..100 %; mengatur batas stik & RB/LB) |

## Keselamatan
- Awal selalu DISARMED. ARM ditolak bila stik tidak di tengah atau STM32/bridge tidak terhubung.
- Default `joy_timeout: 0.0` agar thruster tetap bergerak terus selama stik didorong atau tombol ditahan (set `> 0`, mis. `0.5`, bila ingin auto-KILL saat `/joy` berhenti).
- STM32 melapor KILL (failsafe/reset) -> teleop kembali DISARMED; tekan START lagi.
- Perubahan perintah dibatasi `ramp_rate` (5 per detik = 0 -> penuh dalam 0,2 s).
- `gains_left`, `gains_right`, dan `gains_vertical` menentukan sisi kiri (`T1-T2`), sisi kanan (`T3-T4`), dan vertikal (`T5-T6`) serta arahnya (0 = diam, negatif = dibalik).

## Tes tanpa hardware
```bash
python3 test/sim_teleop.py       # teleop + bridge + model firmware
```
