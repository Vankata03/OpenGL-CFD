#pragma once

#include <algorithm>
#include <cmath>

struct FlowDiagnostics {
    float maxDivergence = 0.0f;
    float averageDivergence = 0.0f;
    float cfl = 0.0f;
    float pressureResidual = 0.0f;
};

struct ForceDiagnostics {
    float drag = 0.0f;
    float lift = 0.0f;
    float dragCoefficient = 0.0f;
    float liftCoefficient = 0.0f;
};

inline float CalculateForceCoefficient(float force, float density, float inflowVelocity, float referenceLength)
{
    const float dynamicPressureLength = 0.5f * density * inflowVelocity * inflowVelocity * referenceLength;
    if (dynamicPressureLength <= 0.0f || !std::isfinite(dynamicPressureLength)) {
        return 0.0f;
    }
    return force / dynamicPressureLength;
}

inline ForceDiagnostics BuildForceDiagnostics(float drag, float lift, float density, float inflowVelocity, float referenceLength)
{
    ForceDiagnostics diagnostics;
    diagnostics.drag = drag;
    diagnostics.lift = lift;
    diagnostics.dragCoefficient = CalculateForceCoefficient(drag, density, inflowVelocity, referenceLength);
    diagnostics.liftCoefficient = CalculateForceCoefficient(lift, density, inflowVelocity, referenceLength);
    return diagnostics;
}
