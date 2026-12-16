// The AC as one Sinric Pro "custom device": power on/off, a mode list and a 1-10 temperature range.
#pragma once
#include <SinricProDevice.h>
#include <Capabilities/PowerStateController.h>
#include <Capabilities/ModeController.h>
#include <Capabilities/RangeController.h>

class ACDial : public SinricProDevice,
               public PowerStateController<ACDial>,
               public ModeController<ACDial>,
               public RangeController<ACDial> {
  friend class PowerStateController<ACDial>;
  friend class ModeController<ACDial>;
  friend class RangeController<ACDial>;
 public:
  ACDial(const String &deviceId) : SinricProDevice(deviceId, "ACDial") {}
};
