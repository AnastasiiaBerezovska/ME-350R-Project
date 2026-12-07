# ME-350R-Project

Members: Anastasiia Brund, Peter Nguyen, Pablo Pena

### A walking robot designed to deliver food and beverages using a linkage-driven locomotion mechanism and an onboard tray.

## Project Track: Legs and Locomotion

## Overview
Our goal is to build a robotic waiter that can carry snacks and drinks to a user. The proposed robot combines a walking mechanism with a tray mounted above the chassis, with an emphasis on smooth, stable motion to reduce spills and keep the payload secure.
The primary control mode will be remote control. As an extension, we plan to add computer vision so the robot can respond to a user's hand wave and move toward them.

[BOM](https://docs.google.com/spreadsheets/d/16ZARARR6a1qfLJMSYsjxh-cHdoF95DUiiNxAMhKOWgo/edit?usp=sharing)

<img width="822" height="696" alt="FinalCAD" src="https://github.com/user-attachments/assets/bea3d6d3-b472-46b3-b2b4-84213a224034" />
<img width="576" height="1024" alt="FinalRobot" src="https://github.com/user-attachments/assets/4a673274-d89e-4b3b-b288-a0bf38d032bf" />

### Initial Jansen Linkage Simulation
<img src="./Python/PythonImages/jansenlinkagesim.gif" alt="Initial Linkage Simulation" width="450">

### Initial Jansen Linkage 3D Print
<img src="./CAD/CADImages/jansenlinkage3Dprint.jpeg" alt="Initial Linkage Print" width="450">

### Initial Jansen Linkage 3D Print Motion Test

We initially printed with PETG to physically validate the proof of concept. We needed a way to ground the link during the motion test. Coincidentally, we found a  pizza box outside, which was perfect for testing (perfect for the theme of a food delivery robot, no?). The joints were a bit stiff during testing due to some incorrect tolerancing issues with the 3D-printed pin joints, and our input crank didn't yield perfectly controlled motion since the user would manually turn the crank, attempting to approximate circular motion.


<img src="./CAD/CADImages/bindingtest.gif" alt ="Binding Test" width="450">

### Python Synthesis

Moving from this, we created a Python optimization program that takes my starting dimensions and adjusts the link lengths so the foot hits seven target points along a 70 mm stance, while also keeping the joint angles in a range where the mechanism won’t bind. It brought the path error from the initial design down from about 7 mm to under 2 mm.

<img src="./Python/PythonImages/targetpath.png" alt="Initial Linkage Simulation" width="450">
<img src="./Python/PythonImages/pythonsim.gif" alt="Initial Linkage Simulation" width="450">


## Build

We 3D printed a version of the linkage that connected 2 legs together with one crank that would be hand-actuated to further validate the linkage geometry before committing to the full build. Although we successfully got the predicted output motion, we found that 3D printing the linkages took too much time (~5 hours for 1 set of 2 legs). With a bot of 8 total legs, this would result in about 20 hours of downtime waiting for the prints to finish. Additionally, we started by 3D printing pins to connect the leg joints, and the pin tolerances were not ideal. We found that some pins had too much friction, making the friction inside the linkage because the clearances we designed of 0.15mm were too tight. Additionally, because we printed the pins on their long cylindrical face, the layer lines provided inconsistent contact. This made it difficult to get a smooth hand-cranking experience (which is why the video demo is in timelapse). To resolve these 2 issues, we decided to move to laser cutting the leg linkages, choosing to optimize for iteration and speed since design changes were still likely early on. Laser cutting took about 10 minutes for 4 legs (~20 minutes of total manufacturing time), and we decided to use bolts and nuts as the pins for our legs instead, getting rid of us needing to figure out the tolerancing on the leg joints. 

https://github.com/user-attachments/assets/3d5dc907-4e7f-432a-a2bc-3a3a518d8b38


After testing the hand-crank-powered mechanism, we decided to hook up the linkage to a motor to see how it would perform. We used the spec'd-out 12V 30 RPM gear motor, directly hooking it up to the 12V power supply.

<img width="548" height="569" alt="motorandlinkage" src="https://github.com/user-attachments/assets/f85d6f0d-2abe-4159-9a0b-eb8cbf58d86d" />


https://github.com/user-attachments/assets/54d2b643-821f-4bde-be4a-9358a7a51671

## CV

Afterwards, we tested how the CV would be able to control the motors. We performed a test, hooking up the Raspberry Pi Pico directly to a laptop camera and tested if the motors would respond to a wave command.

<table><tr>
<td valign="top">

https://github.com/user-attachments/assets/ab52b6bb-3338-4798-b853-3c715cff3eb6

</td>
<td valign="top">

https://github.com/user-attachments/assets/0f0f26c8-911c-490f-a384-ba61b3063bf4

</td>
</tr></table>

We built a vision and control system that lets a walking robot respond to a hand wave. A laptop processes webcam video with MediaPipe and sends drive commands over USB to a Raspberry Pi Pico running our custom firmware.

- **Wave detection and person identification.** We detect an open hand moving back and forth and use pose landmarks to identify who waved when multiple people are in view. Each wave triggers one maneuver. The system waits for the hand to become still before accepting another wave. We configured the webcam to capture MJPG video at 1280 x 720, up from 640 x 480.
- **Command feedback and safety stops.** The Pico acknowledges every drive command, so we can verify receipt in the terminal. The motors stop automatically after 300 ms without communication from the laptop. Pressing the spacebar also stops the robot.
- **Motor tuning and turning.** We got the motors moving by raising the firmware’s PWM limit from 153 to 255 and running them at 200. In simple mode, the robot walks forward on the first wave and turns around and walks back on each subsequent wave. Because turning in place was slow, we broke each turnaround into short turns with steps in between and increased the walking time per wave.
- **Simulation and testing.** We built a simulator and wrote tests for the driving code. We also developed a follow mode that uses an ArUco marker to track the robot and guide it toward the person who waved. We tested follow mode in simulation only.
- **Camera troubleshooting.** We tested a lower camera clock and added initialization retries on the ESP32-CAM. The board still could not detect the camera, so we suspect an issue with the camera module or ribbon cable.

<details>
<summary>How to run</summary>

The code is in `wave_walker_esp32cam/` on the `Anastasiia_Branch` branch.

Setup (once):
```bash
git clone https://github.com/AnastasiiaBerezovska/ME-350R-Project.git
cd ME-350R-Project
git checkout Anastasiia_Branch
cd wave_walker_esp32cam
python3 -m venv ~/venvs/ml
source ~/venvs/ml/bin/activate
pip install -r requirements.txt
python setup_assets.py
```
Upload `firmware/walker_usb/walker_usb.ino` to the Pico with the Arduino IDE (board: Raspberry Pi Pico).

Run (Pico plugged in over USB):
```bash
cd wave_walker_esp32cam
source ~/venvs/ml/bin/activate
python walker.py check --port /dev/ttyACM0
python walker.py simple --port /dev/ttyACM0 --drive --pwm 200 --turn-pwm 200
```
Click the camera window first. Space stops, T turns around, Q quits. `--walk-seconds` and `--turn-seconds` change how long it walks and turns.

Follow mode (needs the marker on the robot, only tested in simulation):
```bash
python walker.py follow --port /dev/ttyACM0 --drive --pwm 200 --turn-pwm 200 --marker-height-m 0.30
```

</details>

We performed an initial walking test with the legs fully assembled. We found that the bot wouldn't walk perfectly straight as intended, and noticed that the legs weren't fully secure and could bend around the spacers. Additionally, we found that some of the bolts connecting the links weren't tightened as securely, so the joints could wobble around their pin slots 

https://github.com/user-attachments/assets/ff2c5536-2e08-42c2-80dc-8995a4ee9c34


## What we would change

* Our intended ESP32CAM didn't work as expected, and we didn't have time to order another camera, which is why we ended up connecting a data cable to a laptop to get access to a camera for the CV. If we had more time to debug the ESP32CAM, it would allow us to connect the camera directly to the Raspberry Pi Pico and not have the 9ft data cable sticking out the side. 
* Ideally, we would use a battery to power the rest of the bot instead of using an AC-to-DC converter and plugging it into a wall.
* A higher-power motor. The 30 RPM motors slow to ~24 RPM at rated load, and the 1.9:1 reduction we added for torque cut the crank to ~12.6 RPM (about 1.5 cm/s at my ~70 mm stride). A motor with more power, not just more RPM, could drive the crank directly without giving up speed for torque.
* A motor driver that doesn't draw as much voltage
* Crimped connectors/PCB

## Contributions 

* Anastasiia: Python synthesis, CV wave detection, Pico firmware, robot marker tracking & calibration, walk & turn modes, simulator & tests
* Pablo: Electrical wiring of bot, CAD for chassis & spacers, manufacturing of gears, spacers, chassis, & tray, physical assembly of robot
* Peter: CAD for linkages based on synthesis dimensions, spacers, & gears, manufacturing of spacers, physical assembly of robot
