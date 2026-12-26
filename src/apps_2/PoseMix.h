#pragma once
#include <span>

// How the animation behaviours share an ear.
//
// Picture a ladder. The ear starts at rest and climbs the levels from low to high. On every
// level, the poses there pull the ear from wherever it is toward where they want it, by their
// weight (0.3 = 30 % of the way) — the same step as a moving-average filter, with the weight as
// alpha. The top level pulls last, so a higher level beats a lower one, and a half-present
// behaviour only half-wins. Poses on the same level first agree on a meeting point (their
// angles averaged by weight), then pull as hard as the strongest of them.
// Movements are nudges added on their level; a pull from a higher level drags them along, so a
// full takeover fades them out and anything on the top level is never faded.

// Low to high: a higher level takes the ear over from everything below it.
enum class Level
{
    Social,    // perk forward while talking; head-motion bobs
    Attention, // listening in a direction
    BodyPose,  // what the wearer does with their head: look up, lean, show-off
    Touch,     // headpat
    Reflex,    // flicks — never faded
};

// A behaviour that wants the ear somewhere.
struct Pose
{
    float angle;  // rad from the forward stop: where the ear goes when this behaviour is at its fullest
    float weight; // 0..1: how strongly it pulls right now (0 = not there)
    Level level;
};

// A behaviour that moves the ear on top of wherever it is.
struct Movement
{
    float offset; // rad, added
    Level level;  // a pull from a higher level fades it
};

// One ear. sign mirrors what differs between the ears (+1 right, -1 left), so every behaviour
// is written once.
struct Side
{
    int index;
    float sign;
};
constexpr Side RIGHT_EAR{0, +1.0f};
constexpr Side LEFT_EAR{1, -1.0f};
constexpr Side BOTH_EARS[] = {RIGHT_EAR, LEFT_EAR};

// Climb the ladder from restAngle and return where the ear ends up.
float mixEar(float restAngle, std::span<const Pose> poses, std::span<const Movement> movements);
