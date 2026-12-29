# 5763X · V5 Brain

## Start here

1. Extract the whole ZIP. Open the folder containing `project.pros` and `Makefile` in VS Code with PROS. The project includes EZ-Template and LVGL.
2. Review the port table below. The main code already calls the new screen during initialization and the selected routine during autonomous. Do not copy a second `main.cpp` into the project.
3. Build the project in PROS. With a V5 Brain connected, upload to an unused program slot. Keep your existing working project and slot available while checking this version.
4. Start the program with the robot stationary while the IMU calibrates. Check **Motors** and **Odom** before running a routine. The top right starts at **Auton: none**. Tap a tile to preview it, then tap **Select** to choose it for autonomous.

Opening `5763X-Simulator.html` in a desktop browser works offline. You can test changes without connecting a robot. Temperatures and odometry in the HTML are examples. The Brain reads actual motors and EZ-Template odometry.

## Change an auton once

Edit **`include/auton_code.hpp`**. Each tile has a Step array. The table at the bottom gives the tile names and order. For example, this version of Scan drives forward 36 inches, faces 90 degrees, then backs up 7 inches.

```cpp
inline constexpr Step scanSteps[] = {
  drive(36, 110), turn(90), drive(-7)
};
```

Rebuild and upload. Both the Brain drawing and the competition callback use the updated array. The display never runs a motion command. A tile tap only plays a preview, and the confirmed choice stays selected even while you inspect another routine. Red and Blue change the tile color only. Field enable locks selection and color changes. Selection and colors reset when the program restarts.

For browser editing, expand **Edit auton code**. Change the command list and the map updates immediately. Click **Replay** to see the movement. **Save auton_code.hpp** exports all six tiles together. Put the downloaded file in the project's `include` folder with that exact filename, then rebuild and upload. If you edit the header in VS Code, use **Open auton_code.hpp** in the simulator to reload it. The HTML starts with the shipped routines each time it opens.

| Command | What it does |
| --- | --- |
| `drive(24)`, `drive(-12, 80)` | Drive a signed distance in inches. Default power is 127. |
| `turn(45)`, `turn(-90, 80)` | Face an absolute heading in degrees, clockwise positive. Default power is 90. |
| `drive(12, 100, true)`, `turn(45, 90, true)` | Chain into the next move. End with a regular move. A fourth boolean controls slew, on by default for drive and off for turn. |
| `leftSwing(90, 127, 25, true)` | Swing using the left side, opposite power 25, then chain. Opposite power defaults to zero and must be below the moving side's power. |
| `rightSwing(-90)` | Swing using the right side. |
| `ramp(-24, 30, -6, 100)` | Drive backward at 30, switch to 100 after 6 inches, finish at 24. The last power defaults to 127. |
| `lift(800, 127)` | Send an absolute target to the cascade in its configured encoder units at 127 RPM. The next command starts immediately. |
| `waitMs(100)` | Wait 100 milliseconds. |

Keep six tile names of up to eight characters. Use literal numbers, `true` and `false` as shown. The browser supports these commands and line comments. The other EZ examples in `src/autons.cpp` are outside the six tiles. Arbitrary C++, sensor-dependent branches and custom calls there are not translated into a simulated path. For a new command, extend the step types, geometry, execution and browser model together.

The preview starts at (0, 0) facing +Y and scales to fit. Mint shows forward travel, orange shows reverse, gray shows future commands, and the white arrow shows heading. Timing, chaining and swings are estimates. Simulated swing arcs assume 12 inches between drive sides. Wheel slip, tuning, load, collisions and sensor feedback can change the real path. **Odom** on the Brain shows live encoder and IMU estimates in inches and degrees. The competition callback resets the origin at the start of autonomous.

## Motor groups and wiring

| Group or device | Smart Port assignments |
| --- | --- |
| Left Drive | −15 front, −14 back |
| Right Drive | 16 front, 17 back |
| Cascade | −10 right top, 9 right bottom, 1 left top, −2 left bottom |
| IMU | 19 |
| Driver rumble distance sensor | 11 |
| Claw distance sensor in the existing project | 12 |
| Claw piston | ADI expander 20, channel A |

Negative motor ports indicate reversed motors. The display shows physical port numbers. Drive wheels are 3.25 inches at 450 wheel RPM. Verify the sensor ports and positions on the actual robot. The existing unused `pin()` helper has an out-of-range motor command and an unbounded wait. None of these six routines calls it. Leave it unused.

**Motors** reads the left and right motor vectors from the chassis, then all global `brain::MotorGroup` objects in registration order. Each group keeps its declared port order. To add a future group, declare it once in `include/subsystems.hpp` using the same wrapper as Cascade. For example, if ports 3 and 4 are available, the declaration would be

```cpp
inline brain::MotorGroup intake("INTAKE", {-3, 4});
```

Use the group as a normal PROS motor group. Plain `pros::MotorGroup` objects outside the wrapper do not register a group name. Add optional short position labels in `include/robot_ports.hpp`. Declare groups globally before the UI starts. Avoid adding or destroying group objects from other tasks while running.

Every half second while **Motors** is visible, the Brain scans ports 1–21. Any connected motor outside the registered groups gets its own gold row in ascending port order. Duplicate physical ports appear once, under the first matching group. A disconnected grouped motor keeps its position with dashes. A disconnected solo disappears. Use **Previous** and **Next** when there are additional pages. Large groups continue under the same heading. Bars scale from 0 to 70 °C.

## Integration and checks

The current driver controls are split arcade, R1/R2 for Cascade and L1 for the claw. The custom screen replaces the stock selector, PID tuner and Down+B shortcut. Set `CUSTOM_BRAIN` to 0 in `src/main.cpp` and rebuild to restore the stock screen mode.

For a manual merge into a newer team branch, bring over `src/brain.cpp` and the headers `auton_code.hpp`, `brain_view.hpp`, `motor_layout.hpp`, `named_motor_group.hpp`, `robot_ports.hpp`, `route_types.hpp`, `routes.hpp` and `run_route.hpp`. Compare `src/main.cpp`, `src/autons.cpp` and `include/subsystems.hpp` against your branch before merging their changes. Keep just one screen task and one competition callback.

The packaged tests use a host C++20 compiler, Node.js 18+ and a POSIX shell. Run `sh tests/run.sh` from this folder to test the shipped routines. The expected paths in these tests describe the original six routines. Update the tests when you intentionally change them. The host tests use simulated hardware and a JavaScript test harness. A V5 target build and on-robot checks still need to be done with PROS and your hardware.
