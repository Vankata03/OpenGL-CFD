#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D currentTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;
uniform float viscosity;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(currentTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

vec2 VelocityOrZero(ivec2 cell)
{
    if (Solid(cell) > 0.5) {
        return vec2(0.0);
    }
    return texelFetch(currentTexture, ClampCell(cell), 0).rg;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    float ax = deltaTime * viscosity / (cellSize.x * cellSize.x);
    float ay = deltaTime * viscosity / (cellSize.y * cellSize.y);
    float denominator = 1.0 + 2.0 * ax + 2.0 * ay;

    vec2 source = texelFetch(sourceTexture, cell, 0).rg;
    vec2 left = VelocityOrZero(cell + ivec2(-1, 0));
    vec2 right = VelocityOrZero(cell + ivec2(1, 0));
    vec2 bottom = VelocityOrZero(cell + ivec2(0, -1));
    vec2 top = VelocityOrZero(cell + ivec2(0, 1));

    FragColor = (source + ax * (left + right) + ay * (bottom + top)) / denominator;
}
