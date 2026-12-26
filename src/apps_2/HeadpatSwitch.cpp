#include "HeadpatSwitch.h"

namespace
{
constexpr uint32_t MIN_HOLD_MS = 3000;
constexpr uint32_t MAX_HOLD_MS = 8000;
constexpr uint32_t LONG_PAT_MS = 600;
constexpr uint32_t SHORT_PAT_MS = 150;
constexpr uint32_t PAT_GAP_MS = 250; // the release falls to ~13 % in between
} // namespace

void HeadpatSwitch::begin(uint8_t buttonPin)
{
    _pin = buttonPin;
    _settings.begin("foc_ears", false);
    _isOn = _settings.getBool("headpat", true);
    Serial.printf("Headpat %s (hold the boot button 3 s to switch)\n", _isOn ? "on" : "off");
}

void HeadpatSwitch::update(uint32_t nowMs)
{
    const bool down = digitalRead(_pin) == LOW;
    if (down && !_wasDown)
        _downSinceMs = nowMs;
    if (!down && _wasDown)
    {
        const uint32_t heldMs = nowMs - _downSinceMs;
        if (heldMs >= MIN_HOLD_MS && heldMs < MAX_HOLD_MS)
            toggle(nowMs);
    }
    _wasDown = down;
}

float HeadpatSwitch::confirmationPat(uint32_t nowMs) const
{
    if (!_switchedSinceBoot)
        return 0.0f;
    const uint32_t sinceMs = nowMs - _switchedAtMs;
    const bool firstPat = sinceMs < (_isOn ? LONG_PAT_MS : SHORT_PAT_MS);
    const bool secondPat = !_isOn && sinceMs >= SHORT_PAT_MS + PAT_GAP_MS &&
                           sinceMs < 2 * SHORT_PAT_MS + PAT_GAP_MS;
    return (firstPat || secondPat) ? 1.0f : 0.0f;
}

void HeadpatSwitch::toggle(uint32_t nowMs)
{
    _isOn = !_isOn;
    _settings.putBool("headpat", _isOn); // NVS appends; no flash erase for hundreds of switches
    _switchedAtMs = nowMs;
    _switchedSinceBoot = true;
    Serial.printf("Headpat %s\n", _isOn ? "on" : "off");
}
