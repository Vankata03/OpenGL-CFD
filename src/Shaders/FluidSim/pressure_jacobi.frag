#version 330 core
out float FragColor;

uniform sampler2D pressureTexture;
uniform sampler2D divergenceTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;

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
        FragColor = 0.0;
        return;
    }

    float invDx = 1.0 / cellSize.x;
    float invDy = 1.0 / cellSize.y;
    float invDx2 = invDx * invDx;
    float invDy2 = invDy * invDy;
    float denominator = 2.0 * (invDx2 + invDy2);

    float left = PressureNeumann(cell + ivec2(-1, 0), cell);
    float right = PressureNeumann(cell + ivec2(1, 0), cell);
    float bottom = PressureNeumann(cell + ivec2(0, -1), cell);
    float top = PressureNeumann(cell + ivec2(0, 1), cell);
    float divergence = texelFetch(divergenceTexture, cell, 0).r;

    FragColor = ((left + right) * invDx2 + (bottom + top) * invDy2 - divergence) / denominator;
}
