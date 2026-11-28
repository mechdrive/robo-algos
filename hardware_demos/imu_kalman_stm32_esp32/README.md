# MPU6050 IMU Tilt Kalman Filter (ESP32 / STM32)

Fuses noisy accelerometer tilt angle $\theta_{\text{acc}} = \operatorname{atan2}(a_y, a_z)$ with gyroscope rate $\dot{\theta}_{\text{gyro}}$ while online-estimating gyroscope bias $b_g$:

$$\mathbf{x} = \begin{bmatrix} \theta \\ b_g \end{bmatrix}$$

## Wiring (ESP32 / Nucleo I2C)

| MPU6050 Pin | ESP32 Pin | STM32 Nucleo Pin |
| :--- | :--- | :--- |
| VCC | 3.3V | 3.3V |
| GND | GND | GND |
| SDA | GPIO 21 | PB9 (I2C1_SDA) |
| SCL | GPIO 22 | PB8 (I2C1_SCL) |
