#include "FluidSolver.h"

#include <cmath>
#include <iostream>
#include <vector>

namespace {
bool NearlyEqual(float lhs, float rhs, float tolerance)
{
    return std::abs(lhs - rhs) <= tolerance;
}
}

int main()
{
    FluidSolver solver(64, 32);

    if (!(solver.GetCellSizeX() > 0.0f) || !(solver.GetCellSizeY() > 0.0f)) {
        std::cerr << "Expected positive cell sizes\n";
        return 1;
    }

    solver.m_Iterations = 20;
    solver.Step(0.01f);

    const FluidSolver::Diagnostics diagnostics = solver.GetDiagnostics();
    if (!std::isfinite(diagnostics.maxDivergence) ||
        !std::isfinite(diagnostics.averageDivergence) ||
        !std::isfinite(diagnostics.cfl) ||
        !std::isfinite(diagnostics.pressureResidual)) {
        std::cerr << "Expected finite diagnostics after a solver step\n";
        return 1;
    }

    if (diagnostics.maxDivergence < diagnostics.averageDivergence) {
        std::cerr << "Max divergence should be at least average divergence\n";
        return 1;
    }

    if (diagnostics.cfl <= 0.0f) {
        std::cerr << "Expected positive CFL after inflow is applied\n";
        return 1;
    }

    if (diagnostics.maxDivergence >= 20.0f) {
        std::cerr << "Expected projection to include inflow before final diagnostics, max divergence was "
                  << diagnostics.maxDivergence << "\n";
        return 1;
    }

    FluidSolver emptyTunnel(64, 32);
    emptyTunnel.SetObstacleMask(std::vector<float>(64 * 32, 0.0f));
    emptyTunnel.Step(0.01f);

    const std::vector<float>& velocityX = emptyTunnel.GetVelocityX();
    const std::vector<float>& velocityY = emptyTunnel.GetVelocityY();
    for (int y = 1; y < emptyTunnel.GetHeight() - 1; y++) {
        int leftBoundary = y * emptyTunnel.GetWidth();
        if (!NearlyEqual(velocityX[leftBoundary], emptyTunnel.m_InflowVelocity, 0.001f)) {
            std::cerr << "Expected fixed inlet u velocity at y=" << y
                      << ", got " << velocityX[leftBoundary] << "\n";
            return 1;
        }
        if (!NearlyEqual(velocityY[leftBoundary], 0.0f, 0.001f)) {
            std::cerr << "Expected zero inlet v velocity at y=" << y
                      << ", got " << velocityY[leftBoundary] << "\n";
            return 1;
        }
    }

    return 0;
}
