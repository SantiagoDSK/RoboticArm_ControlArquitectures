# RoboticArm_ControlArquitectures

A small 4-DoF robotic arm we built. The base and the shoulder are DC motors with a PID controller, and the elbow and the gripper are servos. You can drive it with a PS5 controller.

## What's in here

- `brazo_pid_dc/brazo_pid_dc.ino`: the Arduino Nano R4 sketch. It runs the motor control and the safety checks, and listens for commands over USB.
- `mando.py`: drive the arm with a PS5 controller.
- `pid_tool.py`: run step tests, identify the motors and plot the results.

## Getting started

1. Upload the sketch to the Arduino.
2. Install the Python packages: `pip install pyserial pygame numpy matplotlib`
3. Close the Arduino Serial Monitor (only one program can use the port) and run `python mando.py --port COM5`.
4. Press OPTIONS to switch the motors on. CREATE stops them.

If you open the Serial Monitor instead (115200 baud), type `h` to see every command.
