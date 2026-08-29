#include <cassert>
#include <cmath>

#include "FSM/YawHoldController.h"

namespace {

constexpr float kEpsilon = 1e-5f;

bool nearlyEqual(float actual, float expected)
{
    return std::fabs(actual - expected) < kEpsilon;
}

}  // namespace

int main()
{
    YawHoldController controller(0.8f, 0.1f, 0.02f, 0.03f, 0.25f);

    // Beginning forward motion locks the current heading and needs no trim.
    assert(nearlyEqual(controller.update(0.0f, 0.2f, 0.0f, 0.0f), 0.0f));

    // Positive yaw is a left turn; the correction must request a right turn.
    assert(controller.update(0.0f, 0.2f, 0.1f, 0.0f) < 0.0f);

    // A deliberate turn command takes priority and becomes the new heading.
    assert(nearlyEqual(controller.update(0.20f, 0.2f, 0.2f, 0.0f), 0.20f));
    assert(nearlyEqual(controller.update(0.0f, 0.2f, 0.2f, 0.0f), 0.0f));

    // Heading error wraps at +/- pi instead of commanding a full revolution.
    controller.reset(3.13f);
    const float wrapped = controller.update(0.0f, 0.2f, -3.13f, 0.0f);
    assert(wrapped < 0.0f);
    assert(std::fabs(wrapped) < 0.05f);

    // Large errors cannot inject an excessive turning command into the policy.
    controller.reset(0.0f);
    assert(nearlyEqual(controller.update(0.0f, 0.2f, 1.5f, 0.0f), -0.25f));

    // When stopped, do not retain an old heading reference for the next walk.
    assert(nearlyEqual(controller.update(0.0f, 0.0f, 0.6f, 0.0f), 0.0f));
    assert(nearlyEqual(controller.update(0.0f, 0.2f, 0.6f, 0.0f), 0.0f));
    return 0;
}
