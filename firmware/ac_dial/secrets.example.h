// Copy this file to secrets.h (same folder) and fill in your own values from sinric.pro.
// secrets.h turns Alexa on; without it the board still runs the web page.
//
// In the Sinric Pro portal: Device Templates -> new template with three capabilities:
//   Power State
//   Mode    instance "modeInstance1", values exactly: Low Cool, Warm, Exhaust, Off, Vent, High Cool, Hot, Heat
//   Range   instance "rangeInstance1", from 1 to 10, step 1   (temperature level)
// Then add a device from that template, called "AC", and copy its Device ID here.
// Optional: add a plain Switch device called "Heater" (on = Warm, off = Off) and put its ID in HEATER_ID.
#pragma once
#define APP_KEY        "paste-app-key-here"
#define APP_SECRET     "paste-app-secret-here"
#define DEVICE_ID      "paste-device-id-here"
#define MODE_INSTANCE  "modeInstance1"
#define RANGE_INSTANCE "rangeInstance1"
// #define HEATER_ID   "paste-heater-device-id-here"
