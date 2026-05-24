#pragma once

struct OpenGLVersion {
    int major = 0;
    int minor = 0;
};

bool IsOpenGLVersionAtLeast(int actualMajor, int actualMinor, int requiredMajor, int requiredMinor);
bool SupportsComputeShaders(int major, int minor);
OpenGLVersion QueryOpenGLVersion();
bool RuntimeSupportsOpenGL43();
