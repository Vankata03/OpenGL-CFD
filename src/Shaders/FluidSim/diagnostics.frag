#version 330 core
out vec4 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D divergenceTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(pressureTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

vec2 Velocity(ivec2 cell)
{
    if (Solid(cell) > 0.5) {
        return vec2(0.0);
    }
    return texelFetch(velocityTexture, ClampCell(cell), 0).rg;
}

float PressureNeumann(ivec2 neighbor, ivec2 center)
{
    float centerPressure = texelFetch(pressureTexture, center, 0).r;
    if (Solid(neighbor) > 0.5) {
        return centerPressure;
    }
    return texelFetch(pressureTexture, ClampCell(neighbor), 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec4(0.0);
        return;
    }

    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    vec2 left = Velocity(cell + ivec2(-1, 0));
    vec2 right = Velocity(cell + ivec2(1, 0));
    vec2 bottom = Velocity(cell + ivec2(0, -1));
    vec2 top = Velocity(cell + ivec2(0, 1));
    float currentDivergence = 0.5 * (right.x - left.x) / cellSize.x + 0.5 * (top.y - bottom.y) / cellSize.y;
    float divergence = abs(currentDivergence);
    float cfl = deltaTime * (abs(velocity.x) / cellSize.x + abs(velocity.y) / cellSize.y);

    float invDx = 1.0 / cellSize.x;
    float invDy = 1.0 / cellSize.y;
    float invDx2 = invDx * invDx;
    float invDy2 = invDy * invDy;
    float pCenter = texelFetch(pressureTexture, cell, 0).r;
    float laplacian =
        (PressureNeumann(cell + ivec2(-1, 0), cell) - 2.0 * pCenter + PressureNeumann(cell + ivec2(1, 0), cell)) * invDx2 +
        (PressureNeumann(cell + ivec2(0, -1), cell) - 2.0 * pCenter + PressureNeumann(cell + ivec2(0, 1), cell)) * invDy2;
    float residual = abs(laplacian - texelFetch(divergenceTexture, cell, 0).r);

    FragColor = vec4(divergence, divergence, cfl, residual);
}
