#version 330 core
out vec4 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D divergenceTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;

float Solid(ivec2 cell)
{
    ivec2 gridSize = textureSize(solidMaskTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(solidMaskTexture, clampedCell, 0).r;
}

float Pressure(ivec2 cell)
{
    ivec2 gridSize = textureSize(pressureTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(pressureTexture, clampedCell, 0).r;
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
    float pCenter = Pressure(cell);
    float laplacian =
        (Pressure(cell + ivec2(-1, 0)) - 2.0 * pCenter + Pressure(cell + ivec2(1, 0))) * invDx2 +
        (Pressure(cell + ivec2(0, -1)) - 2.0 * pCenter + Pressure(cell + ivec2(0, 1))) * invDy2;
    float residual = abs(laplacian - signedDivergence);

    FragColor = vec4(divergence, divergence, cfl, residual);
}
