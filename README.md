# Smart Traffic – adaptive 2-phase intersection

```
pico/Final/        MicroPico project (signal controller, MicroPython)
  main.py          HTTP API + control loop (runs on the Pico AND on the laptop)
  controller.py    T_sw = F(f, w_t, w_c, p_t) state machine
  config.py        WiFi, ports, optional LED/button pins
web/               Node.js web app
  server.js        serves the app, forwards /api/* to the controller
  public/          three.js 3D simulation + control panel
  test/headless.mjs  runs the simulation without a browser
API.md             API contract between the web app and the Pico
```

## Run everything on the laptop (no Pico needed)

```bash
# terminal 1 – controller (same code the Pico runs)
cd pico/Final
python main.py                 # -> http://localhost:8080

# terminal 2 – web app
cd web
npm install                    # first time only
npm start                      # -> open http://localhost:3000
```

## Use a Pico 2 W over USB

Keep both laptop processes running. The Python process on port 8080 automatically forwards requests to a recognized board. The laptop generates simulated sensor readings. The board estimates traffic, detects sirens, localizes the sound and controls the lights. No Wi-Fi credentials are needed in USB mode.

1. Use a data cable and a Pico 2 W running MicroPython. A drive named RP2350 in BOOTSEL mode is not a serial port. Install [Pico 2 W MicroPython](https://micropython.org/download/RPI_PICO2_W/) first if needed.
2. Install the host dependencies once from the repository root with `python -m pip install --target .usb-libs -r pico/requirements-usb.txt`. Use Python 3.9 or later.
3. For initial installation or updates, select **Local simulation only** and click **Connect** to release the port. Close other serial consoles. Run `python pico/install_usb.py` from the repository root. If several Raspberry Pi serial devices are present, specify the port, for example `python pico/install_usb.py COM5`. The installer checks the board model, backs up the four application scripts and any existing .env on the device under /traffic_backup_TIMESTAMP, sets USB and virtual audio mode, copies the scripts and reboots. It replaces the previous startup application. It does not flash MicroPython.
4. Select **Auto · USB first** and click **Connect**. The controller panel shows **Pico USB** and the port once the board responds. **Local simulation** means the PC is processing the data. For a demonstration that must run on the board, use **Pico USB only**. Without a board that mode holds the simulated signals red.

Auto mode scans Raspberry Pi USB serial ports every two seconds. It waits for the project's beacon and verifies a handshake before forwarding any sensor packets. A hot switch resets traffic history and starts an all-red clearance interval. The next sensor snapshots rebuild the estimates. Auto mode returns to the PC if the board disconnects. Reconnect to switch back. Settings and counters are local to each controller.

The serial port is shared with the MicroPython console. Switch to local-only mode before opening Thonny or mpremote. Use one simulation tab per controller. Run `python pico/test_usb.py` to exercise the host and USB protocol with a simulated serial port.

## Run with a Pico 2 W over Wi-Fi

1. Copy `pico/Final/.env.example` to `pico/Final/.env`, set `TRANSPORT=wifi` and fill in your WiFi (2.4 GHz only).
   `.env` is git-ignored; `config.py` reads it.
2. Upload the controller, **including `.env`**, and start it:
   ```bash
   cd pico/Final
   mpremote cp .env config.py controller.py siren.py main.py :
   mpremote repl        # press Ctrl-D to soft-reset and run main.py, Ctrl-] to exit
   ```
   (Or in VS Code with MicroPico: **Upload project to Pico**, then reset; check that `.env` was uploaded.)
   The serial console prints `Pico IP: 192.168.x.x`.
3. Select **Pico Wi-Fi** under **Controller**, enter that IP and click **Connect**,
   or start the server with `node server.js --pico 192.168.x.x`.

The laptop and the Pico must be on the same network.
If the controller can't be reached, the simulation holds every signal at red.

Optional hardware: set the GPIO numbers in `config.py` (`LED_PINS`, `PED_LED_PINS`, `BUTTON_PIN`).
Pins left as `None` are ignored.

## Web app

- Cars drive straight or turn right. The web app sends simulated mmWave tracks and virtual ToF range readings to the controller.
- Pedestrians walk to a crosswalk and press the button (`ped`) if it isn't WALK, then cross on WALK.
  The on-screen **Pedestrian buttons** put a pedestrian at that crossing who presses right away.
- The panel shows T_keep vs T_sw (bar + 90 s chart), the inputs f / w_c / w_t / p_t, and queue counts (sim vs Pico).
- **Tuning parameters** edits the formula's constants live on the controller, so you can test different F.

## Virtual traffic sensors

Four roadside mmWave modules face incoming traffic. The blue sectors show the simulated 46 m range and 36° horizontal field of view. The settings are illustrative. The browser samples at 10 Hz of simulation time and sends the latest tracks with each sync (normally 5 Hz). Use **Show vehicle IDs and speeds** to toggle track labels. **Tracked** shows approaching vehicles in the lane. **Passed** shows the controller's cumulative count since reset.

The simulation models tracker output, using stable vehicle IDs and adding bounded errors of 8 cm longitudinally, 10 cm laterally and 0.08 m/s in speed. It assumes stationary targets remain visible. It does not simulate raw radio signals, reflections, vehicle occlusion or track ID swaps. No physical radar or UART driver is required.

The controller filters targets by lane and direction. A vehicle moving at up to 0.5 m/s for 0.6 seconds while its light is red or yellow joins the estimated queue. It stays counted during discharge until its front passes the stop line by 10 cm. Tracks expire after 0.8 seconds without updates. Long network gaps can miss a crossing, and vehicles beyond the sector do not contribute to the estimate.

Purple time-of-flight (ToF) sensors cover three cells at each end of each crosswalk. Click a ToF label to add a pedestrian and press the crossing button. Each cell counts as one person after reporting a distance of 0.4 to 2.3 m for at least 0.5 seconds. People sharing a cell count as one. The controller uses both waiting time and estimated demand. By default K_PC shortens the conflicting green by 0.5 seconds per person, subject to minimum green time and emergency priority.

Triggered devices turn orange. Hide sensors in the upper right to remove the markers while sensing continues. The comparison table shows the controller estimate minus the simulation count. Use one simulator tab per controller. These virtual sensors do not require physical GPIO or I2C connections.

Run `node web/test/sensors.mjs` and `python pico/test_sensors.py` from the project root.

## Police car and siren demo

Turn down the speaker volume, then click **Dispatch from a random approach**. The simulator chooses uniformly among entrances with space. The police car travels straight, obeys the signals and yields to pedestrians. The siren plays for eight seconds. Click **Stop siren** to end playback early. The controller recognizes the pattern after three timed transitions between 750 and 1000 Hz.

### Emergency priority

The controller estimates the approach in network mode. North and south use phase A, east and west use B. Only single-microphone ADC mode uses the direction provided by the simulator. Priority requires both a confirmed siren and an approach. The matching green stays on until the rear bumper clears the far crosswalk. A conflicting green can end after its minimum duration without waiting for the regular queue to clear. Yellow and all-red intervals run in full. All-red extends if pedestrians are still crossing.

The simulator handles one police car at a time. Stopping playback preserves confirmed priority. Priority ends when the car clears the intersection, the simulation resets, or matching reports stop for three seconds. This educational prototype is unsuitable for controlling real roads.

### Network audio and time difference of arrival (default)

No external microphone is required. During playback the browser sends 256 samples per channel at 16 kHz, a vehicle ID and pedestrian crossing status. It omits the vehicle coordinates, approach and target phase. Three virtual microphones form an equilateral triangle at the intersection centre. M1 faces north, M2 southwest and M3 southeast. The 14 cm spacing keeps the maximum delay below half a cycle at 1000 Hz. The browser uses a sound speed of 343 m/s, linear interpolation and distance attenuation to synthesize the channels.

The controller compares M1 with each other channel using normalized cross-correlation over lags of up to seven samples in either direction. Three matching estimates lock the direction. The model omits reflections, ambient noise and Doppler shifts.

All traces share a 1.25 ms window. Dots mark the same peak. The displayed delays are calculated from simulated distances relative to the earliest arrival. They do not represent the precision of the controller. The map enlarges the microphone spacing and outlines the earliest receiver in white. **Freeze traces** pauses only the display. The last frame remains visible after playback ends. Accuracy is the number of correct estimates divided by dispatches, including unresolved cases. Replays do not count as new dispatches. Resetting clears the statistics.

Run `node web/test/tdoa.mjs | python pico/test_tdoa.py` and `python pico/test_priority.py` from the project root.

Network audio works with both the laptop and the Pico 2 W, even when the speaker is muted. For hardware tests, upload the files above, enter the Pico IP under **Controller** and click **Connect**. Network delays and background-tab throttling may cause missed detections.

### Analog microphone

1. Use Pico 2 W MicroPython with `rp2.DMA` and `_thread`. With power disconnected, wire a 3.3 V analog microphone module with DC bias. Connect VCC to 3V3 OUT, GND to GND and AO to GP26 (ADC0, physical pin 31). Keep the output between 0 and 3.3 V.
2. Set `SIREN_MIC=1` in `pico/Final/.env`, upload the files again and reboot. After connecting, verify that the panel shows **GP26 microphone**. This mode ignores network audio.
3. Place the speaker near the microphone. Test with the speaker muted and unmuted. Verify that only audible playback triggers detection and that `siren.frames` increases in `/api/state`.

The RP2350 ADC samples at 16 kHz. DMA cycles through two 1024-byte buffer halves. Every 64 ms, Core 0 analyzes the first 256 samples of the completed half using the Goertzel algorithm. It also handles HTTP. Core 1 updates the signals. Processing delays may cause missed frames. Real siren detection accuracy and real-time deadlines have not been validated.
