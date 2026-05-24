#pragma once

#include <stdexcept>

struct DispatchSize {
    int groupsX = 1;
    int groupsY = 1;
    int groupsZ = 1;
};

inline int CeilDivide(int value, int divisor)
{
    if (value <= 0 || divisor <= 0) {
        throw std::invalid_argument("CeilDivide expects positive values");
    }
    return (value + divisor - 1) / divisor;
}

inline DispatchSize CalculateDispatchSize(int width, int height, int depth, int groupX, int groupY, int groupZ)
{
    return {
        CeilDivide(width, groupX),
        CeilDivide(height, groupY),
        CeilDivide(depth, groupZ)
    };
}

struct FluidGrid3D {
    int width = 0;
    int height = 0;
    int depth = 0;
    float domainWidth = 1.0f;
    float domainHeight = 0.5f;
    float domainDepth = 0.5f;
    float dx = 1.0f;
    float dy = 1.0f;
    float dz = 1.0f;

    FluidGrid3D(int gridWidth, int gridHeight, int gridDepth,
                float worldWidth, float worldHeight, float worldDepth)
        : width(gridWidth), height(gridHeight), depth(gridDepth),
          domainWidth(worldWidth), domainHeight(worldHeight), domainDepth(worldDepth)
    {
        if (width < 3 || height < 3 || depth < 3) {
            throw std::invalid_argument("FluidGrid3D dimensions must be at least 3x3x3");
        }
        if (domainWidth <= 0.0f || domainHeight <= 0.0f || domainDepth <= 0.0f) {
            throw std::invalid_argument("FluidGrid3D domain dimensions must be positive");
        }

        dx = domainWidth / static_cast<float>(width - 2);
        dy = domainHeight / static_cast<float>(height - 2);
        dz = domainDepth / static_cast<float>(depth - 2);
    }

    int CellCount() const
    {
        return width * height * depth;
    }

    int Index(int x, int y, int z) const
    {
        return x + y * width + z * width * height;
    }
};
