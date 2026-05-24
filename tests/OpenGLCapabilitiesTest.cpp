#include "OpenGLCapabilities.h"

#include <iostream>

int main()
{
    if (!IsOpenGLVersionAtLeast(4, 3, 4, 3)) {
        std::cerr << "Expected 4.3 to satisfy 4.3\n";
        return 1;
    }

    if (!IsOpenGLVersionAtLeast(4, 6, 4, 3)) {
        std::cerr << "Expected 4.6 to satisfy 4.3\n";
        return 1;
    }

    if (IsOpenGLVersionAtLeast(4, 2, 4, 3)) {
        std::cerr << "Expected 4.2 to fail 4.3\n";
        return 1;
    }

    if (IsOpenGLVersionAtLeast(3, 3, 4, 3)) {
        std::cerr << "Expected 3.3 to fail 4.3\n";
        return 1;
    }

    if (!SupportsComputeShaders(4, 3)) {
        std::cerr << "Expected OpenGL 4.3 to support compute shaders\n";
        return 1;
    }

    if (SupportsComputeShaders(4, 2)) {
        std::cerr << "Expected OpenGL 4.2 to not support core compute shaders\n";
        return 1;
    }

    return 0;
}
