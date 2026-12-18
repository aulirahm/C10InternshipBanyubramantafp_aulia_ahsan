<div align="center">
# Final Project Kelompok 4 Programming
</div>

Ini adalah proyek sederhana untuk belajar cara menggerakkan thruster dengan menggunakan ros2 dan stm32.

## Persyaratan

- ROS 2 sudah terpasang
- Segala kebutuhan telah tersedia dan saling menyambung sesuai dengan kebutuhan. 

## Cara menggunakan :

1. Buka terminal dan jalankan :
```
cd /path/ && colcon build --packages-select stm32_bridge
source install/setup.bash
sudo usermod -aG dialout $USER           # sekali saja, lalu login ulang 
```
2. Sesuaikan konfigurasi joystick dengan melihatnya di :
```bash
ros2 run joy joy_node                      # terminal 1
ros2 run stm32_bridge joy_probe 
```
Catat nomornya, lalu sesuaikan di `config/teleop.yaml` 
3. Jalankann :
```
ros2 launch stm32_bridge teleop.launch.py port:=/dev/ttyUSB0
```

## Petunjuk kontrol kapal
Selama belum ter-arm, kapal tidak bergerak. Itu disengaja, supaya thruster tidak menyala tanpa sengaja saat sistem dihidupkan. Jadi, tekan START terlebih dahulu untuk dis-arm.
|-----|-----|-----|
| Stik kiri Y	| axis 1	| Maju / mundur	T1-T4 |
| Stik kiri X	| axis 0	| Belok kiri / kanan	Untuk Kiri: T3-T4. Untuk Kanan: T1-T2 |
| Stik kanan Y	| axis 4 |	Naik / turun	T5-T6 |
| RB | button 5 |	Maju manual pada kecepatan speed (tahan)	Horizontal |
| LB | button 4	| Mundur manual pada kecepatan speed (tahan)	Horizontal |
