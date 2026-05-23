#version 330 core
out float FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D currentTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;
uniform float diffusion;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(currentTexture, 0);
    return clamp(cell, ivec2(0), gridSize - ivec2(1));
}

float Solid(ivec2 cell)
{
    return texelFetch(solidMaskTexture, ClampCell(cell), 0).r;
}

float ScalarNoFlux(ivec2 neighbor, ivec2 center)
{
    if (Solid(neighbor) > 0.5) {
        return texelFetch(currentTexture, center, 0).r;
    }
    return texelFetch(currentTexture, ClampCell(neighbor), 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = 0.0;
        return;
    }

    float ax = deltaTime * diffusion / (cellSize.x * cellSize.x);
    float ay = deltaTime * diffusion / (cellSize.y * cellSize.y);
    float denominator = 1.0 + 2.0 * ax + 2.0 * ay;

    float source = texelFetch(sourceTexture, cell, 0).r;
    float left = ScalarNoFlux(cell + ivec2(-1, 0), cell);
    float right = ScalarNoFlux(cell + ivec2(1, 0), cell);
    float bottom = ScalarNoFlux(cell + ivec2(0, -1), cell);
    float top = ScalarNoFlux(cell + ivec2(0, 1), cell);

    FragColor = (source + ax * (left + right) + ay * (bottom + top)) / denominator;
}
