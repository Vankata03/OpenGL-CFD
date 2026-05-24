#include "FluidGrid3D.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
bool NearlyEqual(float lhs, float rhs, float tolerance)
{
    return std::abs(lhs - rhs) <= tolerance;
}
}

int main()
{
    const FluidGrid3D grid(96, 48, 48, 1.0f, 0.5f, 0.5f);

    if (grid.width != 96 || grid.height != 48 || grid.depth != 48) {
        std::cerr << "Unexpected grid dimensions\n";
        return 1;
    }

    if (grid.CellCount() != 96 * 48 * 48) {
        std::cerr << "Unexpected cell count\n";
        return 1;
    }

    if (!NearlyEqual(grid.dx, 1.0f / 94.0f, 0.000001f) ||
        !NearlyEqual(grid.dy, 0.5f / 46.0f, 0.000001f) ||
        !NearlyEqual(grid.dz, 0.5f / 46.0f, 0.000001f)) {
        std::cerr << "Unexpected cell sizes\n";
        return 1;
    }

    if (grid.Index(2, 3, 4) != 2 + 3 * 96 + 4 * 96 * 48) {
        std::cerr << "Unexpected flattened index\n";
        return 1;
    }

    const DispatchSize dispatch = CalculateDispatchSize(96, 48, 48, 8, 8, 4);
    if (dispatch.groupsX != 12 || dispatch.groupsY != 6 || dispatch.groupsZ != 12) {
        std::cerr << "Unexpected exact dispatch size\n";
        return 1;
    }

    const DispatchSize rounded = CalculateDispatchSize(97, 49, 50, 8, 8, 4);
    if (rounded.groupsX != 13 || rounded.groupsY != 7 || rounded.groupsZ != 13) {
        std::cerr << "Unexpected rounded dispatch size\n";
        return 1;
    }

    bool threw = false;
    try {
        FluidGrid3D invalid(2, 48, 48, 1.0f, 0.5f, 0.5f);
    } catch (const std::invalid_argument&) {
        threw = true;
    }

    if (!threw) {
        std::cerr << "Expected invalid dimensions to throw\n";
        return 1;
    }

    return 0;
}
