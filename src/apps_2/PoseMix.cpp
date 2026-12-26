#include "PoseMix.h"
#include <Arduino.h>

namespace
{
    constexpr Level LOW_TO_HIGH[] = {Level::Social, Level::Attention, Level::BodyPose, Level::Touch, Level::Reflex};
} // namespace

float mixEar(float restAngle, std::span<const Pose> poses, std::span<const Movement> movements)
{
    float ear = restAngle;
    for (Level level : LOW_TO_HIGH)
    {
        // Poses on this level share: average their angles by weight...
        float weightedAngles = 0.0f, totalWeight = 0.0f, largestWeight = 0.0f;
        for (const Pose &pose : poses)
        {
            if (pose.level != level)
                continue;
            weightedAngles += pose.angle * pose.weight;
            totalWeight += pose.weight;
            largestWeight = max(largestWeight, pose.weight);
        }
        // ...then pull the ear from where it is toward them, as far as the strongest one wants.
        if (totalWeight > 0.0f)
            ear += (weightedAngles / totalWeight - ear) * largestWeight;

        for (const Movement &movement : movements)
            if (movement.level == level)
                ear += movement.offset;
    }
    return ear;
}
