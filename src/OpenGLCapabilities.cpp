#include "OpenGLCapabilities.h"

#include <glad/glad.h>

bool IsOpenGLVersionAtLeast(int actualMajor, int actualMinor, int requiredMajor, int requiredMinor)
{
    if (actualMajor > requiredMajor) {
        return true;
    }
    if (actualMajor < requiredMajor) {
        return false;
    }
    return actualMinor >= requiredMinor;
}

bool SupportsComputeShaders(int major, int minor)
{
    return IsOpenGLVersionAtLeast(major, minor, 4, 3);
}

OpenGLVersion QueryOpenGLVersion()
{
    OpenGLVersion version;
    glGetIntegerv(GL_MAJOR_VERSION, &version.major);
    glGetIntegerv(GL_MINOR_VERSION, &version.minor);
    return version;
}

bool RuntimeSupportsOpenGL43()
{
    const OpenGLVersion version = QueryOpenGLVersion();
    return SupportsComputeShaders(version.major, version.minor);
}
