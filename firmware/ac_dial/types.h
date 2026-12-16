// Types used by ac_dial.ino (kept here so the Arduino builder's generated prototypes can see them).
#pragma once
#include <Arduino.h>
struct Result { bool ok; String text; };
enum CmdType { NONE, MODE, TEMP, CALIBRATE };
struct Cmd { CmdType type; int mode; double level; int seq; bool fromAlexa; };
