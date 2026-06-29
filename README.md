@"
# Rover Control Architecture

This rover project uses two microcontrollers: an Arduino Uno for sensor acquisition and an ESP32-C3 for motor control.

```text
                Arduino Uno
         ------------------------
         Reads IMU
         Reads ultrasonic
         Reads temperature
         Counts wheel encoders
         ↓
      Builds sensor packet
         ↓ UART (115200 baud)
         ↓

               ESP32-C3
         ------------------------
         Receives packet
         Decodes sensor data
         Makes driving decisions
         Sets motor direction
         Sets PWM duty cycle
         ↓

         Motor Driver (TB6612/L298/etc.)
         ↓

           DC Motors