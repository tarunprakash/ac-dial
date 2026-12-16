# AC dial

Two serial-bus servos (Waveshare ST3215) turn the mode and temperature knobs of a window AC, without modifying the unit. Printed gears and brackets hook over the dial stems.

- `firmware/ac_dial/`: ESP32 firmware for the Waveshare Bus Servo Driver HAT (A). Serves a control page at `http://acdial.local` and links to Alexa through Sinric Pro. Copy `secrets.example.h` to `secrets.h` and fill in your own keys. `secrets.h` is git-ignored.
- `servo/`: laptop tools used while tuning (bench tests, jog page, AC panel).
- `cad/`, `print_quotes/`: models and printable parts.
- `plans/`, `reference/`: layout renders, handoff notes, measurement scripts and photos.

Build and flash:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=huge_app --output-dir firmware/build firmware/ac_dial
arduino-cli upload --fqbn esp32:esp32:esp32:PartitionScheme=huge_app -p /dev/cu.usbmodem* --input-dir firmware/build firmware/ac_dial
```
