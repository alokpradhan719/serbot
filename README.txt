SAFEPATH - AUTONOMOUS PORTER ROBOT
=================================

SafePath is a small ESP32-based porter robot with a browser dashboard.
The ESP32 controls the motors, servo and ultrasonic sensors, and provides
local safety stops. The dashboard handles mapping, route planning and
mission control. A separate host-side C++ navigation library contains
grid navigation components and tests.

The dashboard also includes a Three.js 3D visualization and a separate,
software-only sensor simulation. The 3D view visualizes the dashboard's
existing map and estimated robot pose; it is not a 3D scanner or a source
of additional physical measurements.


FEATURES
========

Robot and dashboard
-------------------
- ESP32 Wi-Fi access point and HTTP/JSON API.
- Front HC-SR04 ultrasonic sensor on a servo and a fixed rear HC-SR04.
- Timed drive and turn commands, servo sweeps, scans and live status.
- Dashboard controls for mapping, choosing start/end cells, returning
  home, and running repeated porter shuttle trips.
- Mapping and path-planning visualization, including free, occupied,
  unknown and temporary obstacle cells, planned paths and robot trails.
- Calibration controls for approximate drive distance and turning angle.
- Map save/load, progress statistics and a live activity log.
- A prominent STOP control. The robot also stops locally when an
  obstacle is detected inside its configured stopping distance or when
  dashboard commands stop arriving during a move.
- A read-only JSON telemetry panel with copy and download actions.

2D and 3D map views
------------------
- Switch between 2D and 3D views; the default view is 3D.
- Both views show the same dashboard map and estimated robot position.
- The 3D scene includes the floor, map grid, robot model, start/end/home
  markers, current target, planned path and driven trail.
- Occupied cells, unconfirmed obstacles and temporary obstacles are
  rendered distinctly. Occupied-cell block height represents map
  confidence, not the physical height of an obstacle.
- Front and rear sensor beams, the servo-mounted front sensor, and
  measured echo points are visualized. Echo points are positioned using
  the estimated robot pose and the sensor's approximate mounting height.
- Hover over a map cell to inspect its state and occupancy estimate.
  When Set start or Set end is active, click a cell in either view.
- 3D controls: left-drag to rotate, right-drag (or modifier-drag) to pan,
  mouse wheel to zoom. Fit, Top, 3D and Follow control the camera;
  Beams, Echoes, Trail and Grid toggle display layers.
- The selected 2D/3D view and 3D layer visibility are saved in the
  browser when local storage is available.
- Three.js and OrbitControls are bundled locally. If WebGL cannot start,
  the dashboard falls back to the 2D map.

Important 3D limitations:
- Robot position is estimated from timed moves; there are no wheel
  encoders. Calibration and wall-based correction can reduce drift but
  do not make the pose exact.
- The 3D robot is a visual approximation, not a CAD model.
- The ultrasonic sensors measure distances at their sensor locations;
  they do not measure obstacle height or produce a full 3D scan.
- The 3D view is visualization only. It does not control the robot or
  improve navigation accuracy.

Virtual sensor simulation
-------------------------
- Open dashboard/simulation.html to use the independent Day 2 simulator.
- It loads a deterministic two-corridor fixture and models a fixed-step
  robot, virtual 2D LiDAR and virtual MPU6050 readings.
- The page provides eight browser-based checks for LiDAR distance and
  direction, missing returns, gyro direction, a 90-degree turn,
  repeatability and corridor clearance. It can also display sample data.
- All simulator sensor readings are generated in software. They are not
  readings from the physical robot and are not connected to its controls.

Navigation library
------------------
The C++17 library under firmware/safepath_auto/src/nav provides A*,
navigation core types, occupancy-grid handling, conversion from an
occupancy grid to an A* grid, sensor mapping, route replanning and
obstacle inflation. Five host-side CTest executables cover A*, occupancy
grid integration, route replanning, sensor mapping and obstacle
inflation.

The host-side C++ tests are separate from the ESP32 firmware and the
browser simulator. Passing them does not by itself verify firmware
behavior or physical robot operation.


PROJECT LAYOUT
==============

firmware/safepath_auto/safepath_auto.ino   ESP32 firmware and phone page
firmware/safepath_auto/src/nav/            C++ navigation library
dashboard/index.html                       Robot control dashboard
dashboard/style.css                        Dashboard styling
dashboard/js/app.js                        Dashboard mapping and missions
dashboard/js/map.js                        2D map
dashboard/js/map3d.js                      Three.js 3D map visualization
dashboard/js/telemetry.js                  Read-only JSON telemetry panel
dashboard/js/vendor/                       Locally bundled Three.js libraries
dashboard/simulation.html                  Virtual sensor simulator and checks
dashboard/js/robot_model.js                Fixed-step simulated robot
dashboard/js/lidar_simulator.js            Virtual 2D LiDAR
dashboard/js/mpu6050_simulator.js           Virtual MPU6050
dashboard/fixtures/                        Simulation environment data
tests/                                      Host-side C++ tests
CMakeLists.txt                             Host-side C++ build and CTest setup


QUICK START - DASHBOARD
=======================

1. Start the ESP32 firmware and connect the laptop to the robot's Wi-Fi.
   The current firmware defaults are:
     SSID:     SafePath_Robot
     Password: SafePath123
     Robot IP: 192.168.4.1

2. From the repository root, start a local web server:

     python -m http.server 8000

   If Python is installed as "py" on Windows, this also works:

     py -m http.server 8000

3. Open this page in a current Chrome or Edge browser:

     http://localhost:8000/dashboard/index.html

4. Click Connect. Allow local network access if the browser asks.
   The connection indicator should show the robot as online.

5. Before autonomous operation, place the robot in a clear test area,
   verify the STOP button, and calibrate drive distance and turning angle
   under Calibration & settings. Keep the STOP control accessible.

6. To map an area, use Initiate mapping. Set or confirm start and end
   cells, then configure the trip count and wait time before starting a
   shuttle. Use Pause, Return home or STOP as needed.

The robot also hosts a manual phone-control page at:

     http://192.168.4.1

Use the local web server above for the dashboard and simulator. In
particular, the simulator loads its fixture with fetch(), which requires
serving the files over HTTP rather than opening simulation.html directly
as a file.


QUICK START - DAY 2 SIMULATOR
=============================

With the local web server running, open:

     http://localhost:8000/dashboard/simulation.html

Click Run All Day 2 Tests to execute the checks. Click Generate Sample
Sensor Data to display a simulated robot pose, LiDAR scan and IMU sample.
The simulator is independent of the ESP32 connection.


FIRMWARE AND WIRING
===================

The firmware is firmware/safepath_auto/safepath_auto.ino. Upload it to an
ESP32 using the Arduino IDE or another compatible Arduino build workflow.
Install the ESP32Servo library before compiling.

Current pin assignments in the sketch:
  L298N IN1=26, IN2=27, IN3=14, IN4=25
  L298N ENA=33, ENB=32 (remove the ENA/ENB jumpers when using PWM)
  Servo signal=23
  Front HC-SR04 TRIG=4, ECHO=18
  Rear HC-SR04 TRIG=19, ECHO=21

Use the voltage divider specified by the hardware design on each
HC-SR04 ECHO connection before connecting it to the ESP32. Check the
board, motor driver and sensor power requirements before wiring. Review
the pin definitions and safety settings in the sketch before changing
hardware.

The firmware provides these laptop-facing GET endpoints at the robot IP:
  /api/ping       Connection check
  /api/status     Current status and sensor values
  /api/drive      Timed forward/reverse command
  /api/turn       Timed left/right turn
  /api/scan       Servo scan
  /api/stop       Stop command
  /api/telemetry  Read-only JSON telemetry packet

The telemetry endpoint reports sensor, servo, motion, command, Wi-Fi and
uptime information. Battery voltage is not measured by the current
hardware, so telemetry reports battery availability as false. Telemetry
does not issue movement commands.


BUILD AND RUN THE C++ TESTS
==========================

Requirements: CMake 3.16 or newer and a C++17 compiler.

From the repository root:

  cmake -S . -B build
  cmake --build build --config Release
  ctest --test-dir build -C Release --output-on-failure

The generated build directory is local output and is not required in the
repository. These commands build and run the host-side C++ library tests;
they do not compile the Arduino sketch.


SAFETY AND CALIBRATION NOTES
============================

- Test in a small, clear area with the robot attended. Keep STOP
  reachable and verify braking before running a mission.
- Timed movement is approximate and can drift as the battery, floor or
  load changes. Recalibrate when behavior changes.
- The front sensor is servo-mounted; the rear sensor is fixed. Their
  readings have limited range and can miss objects depending on geometry.
- If the estimated position drifts, stop the robot, return it to its
  marked home position and facing, then use Robot is at home in the Map
  file section.
- Save a map locally from the dashboard if it should be reused later.
- The Week 2 progress tracker is browser-local display state. Its Day 2
  completion checkbox asks for confirmation and is not a test result
  reported by the simulator or stored on a server.
