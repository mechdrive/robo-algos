# PID Motor Speed Control with Quadrature Encoder

Uses `rfs::control::PIDController` with quadrature encoder pulse counting to regulate DC motor angular speed (rad/s or RPM) via PWM duty cycle.

## Hardware Setup
- Motor driver: L298N / TB6612FNG (PWM + DIR pins)
- Quadrature encoder: Channel A on interrupt-capable GPIO, Channel B for direction
- Control loop: 50 Hz (`dt = 0.02 s`)
