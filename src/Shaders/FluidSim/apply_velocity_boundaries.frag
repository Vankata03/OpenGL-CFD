#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform float inflowVelocity;
uniform int frontalSource;

vec2 Sample(ivec2 cell)
{
    ivec2 gridSize = textureSize(sourceTexture, 0);
    return texelFetch(sourceTexture, clamp(cell, ivec2(0), gridSize - ivec2(1)), 0).rg;
}

vec2 InteriorEdge(ivec2 cell)
{
    ivec2 gridSize = textureSize(sourceTexture, 0);
    bool bottom = cell.y == 0;
    bool top = cell.y == gridSize.y - 1;
    bool left = cell.x == 0;
    bool right = cell.x == gridSize.x - 1;

    if (bottom && left) {
        vec2 diagonal = Sample(ivec2(1, 1));
        vec2 horizontal = (frontalSource == 0) ? vec2(inflowVelocity, 0.0) : diagonal;
        vec2 vertical = vec2(diagonal.x, -diagonal.y);
        return 0.5 * (horizontal + vertical);
    }
    if (top && left) {
        vec2 diagonal = Sample(ivec2(1, gridSize.y - 2));
        vec2 horizontal = (frontalSource == 0) ? vec2(inflowVelocity, 0.0) : diagonal;
        vec2 vertical = vec2(diagonal.x, -diagonal.y);
        return 0.5 * (horizontal + vertical);
    }
    if (bottom && right) {
        vec2 diagonal = Sample(ivec2(gridSize.x - 2, 1));
        vec2 horizontal = diagonal;
        vec2 vertical = vec2(diagonal.x, -diagonal.y);
        return 0.5 * (horizontal + vertical);
    }
    if (top && right) {
        vec2 diagonal = Sample(ivec2(gridSize.x - 2, gridSize.y - 2));
        vec2 horizontal = diagonal;
        vec2 vertical = vec2(diagonal.x, -diagonal.y);
        return 0.5 * (horizontal + vertical);
    }

    if (bottom) {
        vec2 value = Sample(ivec2(cell.x, 1));
        return vec2(value.x, -value.y);
    }
    if (top) {
        vec2 value = Sample(ivec2(cell.x, gridSize.y - 2));
        return vec2(value.x, -value.y);
    }
    if (left) {
        if (frontalSource == 0) {
            return vec2(inflowVelocity, 0.0);
        }
        return Sample(ivec2(1, cell.y));
    }
    if (right) {
        return Sample(ivec2(gridSize.x - 2, cell.y));
    }

    return Sample(cell);
}

void main()
{
    FragColor = InteriorEdge(ivec2(gl_FragCoord.xy));
}
