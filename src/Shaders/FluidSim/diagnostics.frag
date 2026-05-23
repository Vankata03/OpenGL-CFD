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
    float signedDivergence = texelFetch(divergenceTexture, cell, 0).r;
    float divergence = abs(signedDivergence);
    float cfl = deltaTime * (abs(velocity.x) / cellSize.x + abs(velocity.y) / cellSize.y);

    float invDx = 1.0 / cellSize.x;
    float invDy = 1.0 / cellSize.y;
    float invDx2 = invDx * invDx;
    float invDy2 = invDy * invDy;
    float pCenter = texelFetch(pressureTexture, cell, 0).r;
    float laplacian =
        (PressureNeumann(cell + ivec2(-1, 0), cell) - 2.0 * pCenter + PressureNeumann(cell + ivec2(1, 0), cell)) * invDx2 +
        (PressureNeumann(cell + ivec2(0, -1), cell) - 2.0 * pCenter + PressureNeumann(cell + ivec2(0, 1), cell)) * invDy2;
    float residual = abs(laplacian - signedDivergence);

    FragColor = vec4(divergence, divergence, cfl, residual);
}
