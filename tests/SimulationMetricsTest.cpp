#include "SimulationMetrics.h"

#include <cmath>
#include <iostream>

namespace {
bool NearlyEqual(float lhs, float rhs, float tolerance)
{
    return std::abs(lhs - rhs) <= tolerance;
}
}

int main()
{
    FlowDiagnostics diagnostics;
    if (!std::isfinite(diagnostics.maxDivergence) ||
        !std::isfinite(diagnostics.averageDivergence) ||
        !std::isfinite(diagnostics.cfl) ||
        !std::isfinite(diagnostics.pressureResidual)) {
        std::cerr << "Expected finite default flow diagnostics\n";
        return 1;
    }

    ForceDiagnostics forces;
    if (!std::isfinite(forces.drag) ||
        !std::isfinite(forces.lift) ||
        !std::isfinite(forces.dragCoefficient) ||
        !std::isfinite(forces.liftCoefficient)) {
        std::cerr << "Expected finite default force diagnostics\n";
        return 1;
    }

    const float coefficient = CalculateForceCoefficient(4.0f, 1.0f, 2.0f, 0.5f);
    if (!NearlyEqual(coefficient, 4.0f, 0.0001f)) {
        std::cerr << "Expected coefficient 4.0, got " << coefficient << "\n";
        return 1;
    }

    if (!NearlyEqual(CalculateForceCoefficient(4.0f, 1.0f, 0.0f, 0.5f), 0.0f, 0.0001f)) {
        std::cerr << "Expected zero coefficient when inflow velocity is zero\n";
        return 1;
    }

    if (!NearlyEqual(CalculateForceCoefficient(4.0f, 0.0f, 2.0f, 0.5f), 0.0f, 0.0001f)) {
        std::cerr << "Expected zero coefficient when density is zero\n";
        return 1;
    }

    if (!NearlyEqual(CalculateForceCoefficient(4.0f, 1.0f, 2.0f, 0.0f), 0.0f, 0.0001f)) {
        std::cerr << "Expected zero coefficient when reference length is zero\n";
        return 1;
    }

    return 0;
}
