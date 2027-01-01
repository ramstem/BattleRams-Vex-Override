# MotionView for BattleRams

MotionView is the desktop planner and live viewer. MVLib streams the robot’s LemLib pose, drivetrain telemetry, and autonomous events to it. Planned paths are useful for drafting and comparing routes. BattleRams executes the routines selected on the Brain.

## One-time setup

1. Install MotionView 1.4.x for your computer from the [MotionView releases](https://github.com/lewispinstein-hue/MotionView/releases).
2. Download `libmvlib@3.0.1.zip` from the [MVLib downloads](https://github.com/lewispinstein-hue/MotionView/tree/main/MVLib) into the root of your BattleRams PROS project. Leave it zipped.
3. In the PROS terminal, build and upload to an available Brain slot.

   ```sh
   pros c fetch libmvlib@3.0.1.zip
   pros c apply libmvlib@3.0.1
   pros make
   pros upload
   ```

The robot starts streaming after initialization when the MVLib headers and library are installed. A checkout without MVLib still builds with normal terminal output. With MVLib installed, read robot messages in MotionView and use the telemetry logger for new messages. Leave the PROS serial terminal closed while MotionView owns the port.

## First recording

1. Connect the computer directly to the Brain over USB. Open MotionView, select the Brain’s serial connection, and choose the VEX Override field.
2. Start the uploaded program and wait for the IMU to calibrate. On the Brain, select **PID FORWARD 24 IN** and hold **HOLD TO RUN** with the robot on a clear test area.
3. Check for a trace from **(0, 0)** toward **(0, 24)** and the matching start and finish events. The measurements are in inches. Save the recording, then use it to check the origin, heading, and scale before overlaying a planned route.
4. For a match routine, use that routine’s initial `chassis.setPose()` for your starting reference. Translate planned waypoints into the corresponding LemLib moves in `src/auton.cpp` and compare the next recorded run to the plan.

[Upstream MVLib installation guide](https://github.com/lewispinstein-hue/MotionView/tree/main/MVLib)
