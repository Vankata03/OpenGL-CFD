#version 330 core
out float FragColor;

uniform sampler2D velocityTexture;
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

vec2 Velocity(ivec2 cell)
{
    if (Solid(cell) > 0.5) {
        return vec2(0.0);
    }
    return texelFetch(velocityTexture, ClampCell(cell), 0).rg;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = 0.0;
        return;
    }

    vec2 left = Velocity(cell + ivec2(-1, 0));
    vec2 right = Velocity(cell + ivec2(1, 0));
    vec2 bottom = Velocity(cell + ivec2(0, -1));
    vec2 top = Velocity(cell + ivec2(0, 1));
    FragColor = 0.5 * (right.x - left.x) / cellSize.x + 0.5 * (top.y - bottom.y) / cellSize.y;
}
