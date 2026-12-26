#pragma once
#include <Arduino.h>
#include <Preferences.h>

// Field backstop for the headpat: if the hand filter can't tell a hand from some hair or
// a hat, the wearer switches headpat off on the spot. Hold the boot button 3-8 s, then let
// go; longer holds are left to other uses (the field logger's clear hold is much longer).
// Stored in NVS, so it survives power-off. The ears confirm through the headpat itself:
// switched on = one pat, switched off = two short pats.
class HeadpatSwitch
{
public:
    // Loads the stored setting. The pin's pinMode must already be set.
    void begin(uint8_t buttonPin);

    // Call on every animation pass.
    void update(uint32_t nowMs);

    bool enabled() const { return _isOn; }

    // 1 while the confirmation pat plays, else 0; the headpat treats it like a hand.
    float confirmationPat(uint32_t nowMs) const;

private:
    void toggle(uint32_t nowMs);

    Preferences _settings;
    uint8_t _pin = 0;
    bool _isOn = true;
    bool _wasDown = false;
    uint32_t _downSinceMs = 0;
    bool _switchedSinceBoot = false;
    uint32_t _switchedAtMs = 0;
};
