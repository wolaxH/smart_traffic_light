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

## Run with the real Pico 2 W

1. Copy `pico/Final/.env.example` to `pico/Final/.env` and fill in your WiFi (2.4 GHz only).
   `.env` is git-ignored; `config.py` reads it.
2. Upload the controller, **including `.env`**, and start it:
   ```bash
   cd pico/Final
   mpremote cp .env config.py controller.py main.py :
   mpremote repl        # press Ctrl-D to soft-reset and run main.py, Ctrl-] to exit
   ```
   (Or in VS Code with MicroPico: **Upload project to Pico**, then reset; check that `.env` was uploaded.)
   The serial console prints `Pico IP: 192.168.x.x`.
3. Enter that IP in the web app's **Controller** box and click **Connect**,
   or start the server with `node server.js --pico 192.168.x.x`.

The laptop and the Pico must be on the same network.
If the controller can't be reached, the simulation holds every signal at red.

Optional hardware: set the GPIO numbers in `config.py` (`LED_PINS`, `PED_LED_PINS`, `BUTTON_PIN`).
Pins left as `None` are ignored.

## Web app

- Cars go straight through. When the light isn't green they stop and send `arrive`. Crossing the stop line sends `depart`.
- Pedestrians walk to a crosswalk and press the button (`ped`) if it isn't WALK, then cross on WALK.
  The on-screen **Pedestrian buttons** put a pedestrian at that crossing who presses right away.
- The panel shows T_keep vs T_sw (bar + 90 s chart), the inputs f / w_c / w_t / p_t, and queue counts (sim vs Pico).
- **Tuning parameters** edits the formula's constants live on the controller, so you can test different F.
