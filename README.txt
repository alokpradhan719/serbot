SAFEPATH - AUTONOMOUS PORTER ROBOT
===================================


FOLDERS
  firmware/safepath_auto/safepath_auto.ino  -> upload to the ESP32 (needs ESP32Servo library)
  dashboard/index.html                      -> open on the laptop (double-click). Works offline.

The robot only executes simple commands and brakes by itself.
The laptop does all thinking: mapping, path planning, obstacle detours, shuttle.
Wiring is exactly the same as before. Nothing new to buy.

QUICK START
 1. Upload safepath_auto.ino (USB), then unplug USB and switch the battery on.
 2. Laptop: join Wi-Fi "SafePath_Robot" (password SafePath123).
 3. Open dashboard/index.html in Chrome or Edge, click Connect.
    If the browser asks to allow access to local network devices, click Allow.
    If Connect still fails: open a terminal in the dashboard folder, run
        python -m http.server 8000
    and open http://localhost:8000
 4. Calibrate (Calibration & settings): "Test: drive 2 s" -> measure cm -> Apply.
    "Test: turn 90°" -> enter how many degrees it really turned -> Apply.
 5. Mark a HOME spot on the floor with tape. Put the robot there facing "ahead".
 6. Click "Initiate mapping". The robot explores, then comes back home.
 7. Start = home, End = picked automatically (or click Set start / Set end on the map).
 8. Set trips, click "Start shuttle". STOP button halts everything at any time.

TIPS
 - Use a small, tidy area first (about 3 m x 3 m) with straight walls or cardboard walls.
 - Without wheel sensors, position is estimated from time and corrected with the walls.
   If the robot gets confused: STOP, put it on the home mark facing ahead,
   click "Robot is at home" (Map file section), then continue.
 - Save the map (Map file > Save map) so you do not need to map again next time.
 - Recalibrate when the battery is getting low (the robot gets slower).
 - The phone page at http://192.168.4.1 still works for manual driving.


=====================================================================
 WHAT'S NEW (v1.1) - 3D MAP + JSON TELEMETRY
=====================================================================
Nothing that already worked was replaced. Driving, scanning, safety
braking, mapping, path planning and the shuttle all run exactly as
before. Only these things were ADDED:

1) 3D MAP  (dashboard, opens by default - "3D | 2D" switch above the map)
   - Same map as the 2D view, drawn in 3D: free floor, cells the robot
     drove on, obstacle blocks, unconfirmed obstacles (see-through),
     temporary obstacles (orange), planned path, trail, S / E / home.
   - A 3D model of the robot that turns its sensor head with the real
     servo angle, with live sensor beams from both HC-SR04s
     (front at 10.4 cm, rear at 6.8 cm). Beams turn amber / red when
     something is close.
   - Echo points: every measured echo from every scan as a dot
     (green = front sensor, violet = rear sensor).
   - Mouse: left-drag = rotate, right-drag = pan, wheel = zoom.
     Buttons: Fit, Top, 3D, Follow, and layer toggles.
   - Hover a cell to see what it is and how sure the map is.
   - "Set start" / "Set end" also work by clicking a cell in 3D.
   - Works with no internet (Three.js is inside js/vendor/).
   Please note:
   - Block HEIGHT shows how CERTAIN the map is, not how tall the object
     is. Ultrasonic sensors cannot measure height.
   - The robot position is still an ESTIMATE from timed moves (no wheel
     encoders). The 3D view shows it, it does not make it more exact.
   - The 3D robot is a visual approximation, not a CAD model.
   - If a computer has no WebGL, the page falls back to the 2D map.

2) JSON TELEMETRY  (firmware + dashboard)
   - New firmware address:  http://192.168.4.1/api/telemetry
     One JSON packet with front/rear distance (+ valid flag + mounting
     height), servo angle, motor state and speed, current command,
     last scan points, phone-scan values, safety settings, Wi-Fi info,
     uptime and a packet counter (seq). Units: cm, deg, ms.
     -1 = no echo. Battery is reported as "available": false because
     battery voltage is not wired to the ESP32.
   - It only REPORTS values. It never moves the robot.
   - Dashboard card "Robot JSON telemetry" shows it live
     (only polls while the card is open), with Copy / Download.
   - If the card says "Upload the updated firmware", the ESP32 still has
     the old sketch - upload safepath_auto.ino again.

FILES ADDED / CHANGED
   firmware/safepath_auto/safepath_auto.ino  + telemetry section, + 1 route line
   dashboard/js/map3d.js                     NEW  (3D map)
   dashboard/js/telemetry.js                 NEW  (JSON panel)
   dashboard/js/vendor/three.min.js          NEW  (Three.js r147, MIT licence)
   dashboard/js/vendor/OrbitControls.js      NEW  (camera controls)
   dashboard/js/app.js                       + read-only getters for the 3D view,
                                               + scan hook, + 3D click-to-pick
   dashboard/js/robot.js                     + telemetry() request
   dashboard/index.html / style.css          + 3D view, switch, telemetry card

Test the JSON in a browser while on the robot Wi-Fi:
   http://192.168.4.1/api/telemetry
