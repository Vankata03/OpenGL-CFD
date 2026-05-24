#version 330 core
out float FragColor;

uniform sampler2D sourceTexture;

float Sample(ivec2 cell)
{
    ivec2 gridSize = textureSize(sourceTexture, 0);
    return texelFetch(sourceTexture, clamp(cell, ivec2(0), gridSize - ivec2(1)), 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    ivec2 gridSize = textureSize(sourceTexture, 0);

    bool bottom = cell.y == 0;
    bool top = cell.y == gridSize.y - 1;
    bool left = cell.x == 0;
    bool right = cell.x == gridSize.x - 1;

    if (bottom && left) {
        FragColor = Sample(ivec2(1, 1));
    } else if (top && left) {
        FragColor = Sample(ivec2(1, gridSize.y - 2));
    } else if (bottom && right) {
        FragColor = Sample(ivec2(gridSize.x - 2, 1));
    } else if (top && right) {
        FragColor = Sample(ivec2(gridSize.x - 2, gridSize.y - 2));
    } else if (bottom) {
        FragColor = Sample(ivec2(cell.x, 1));
    } else if (top) {
        FragColor = Sample(ivec2(cell.x, gridSize.y - 2));
    } else if (left) {
        FragColor = Sample(ivec2(1, cell.y));
    } else if (right) {
        FragColor = Sample(ivec2(gridSize.x - 2, cell.y));
    } else {
        FragColor = Sample(cell);
    }
}
