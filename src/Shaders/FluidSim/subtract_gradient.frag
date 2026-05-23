#version 330 core
out vec2 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;

ivec2 ClampCell(ivec2 cell)
{
    ivec2 gridSize = textureSize(velocityTexture, 0);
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
        FragColor = vec2(0.0);
        return;
    }

    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    float left = PressureNeumann(cell + ivec2(-1, 0), cell);
    float right = PressureNeumann(cell + ivec2(1, 0), cell);
    float bottom = PressureNeumann(cell + ivec2(0, -1), cell);
    float top = PressureNeumann(cell + ivec2(0, 1), cell);

    velocity.x -= 0.5 * (right - left) / cellSize.x;
    velocity.y -= 0.5 * (top - bottom) / cellSize.y;
    FragColor = velocity;
}
