#version 330 core
out vec2 FragColor;

uniform sampler2D velocityTexture;
uniform sampler2D pressureTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float viscosity;

float Solid(ivec2 cell)
{
    ivec2 gridSize = textureSize(solidMaskTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(solidMaskTexture, clampedCell, 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (Solid(cell) > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    vec2 normal = vec2(0.0);
    bool boundary = false;
    if (Solid(cell + ivec2(-1, 0)) > 0.5) { normal.x += 1.0; boundary = true; }
    if (Solid(cell + ivec2(1, 0)) > 0.5) { normal.x -= 1.0; boundary = true; }
    if (Solid(cell + ivec2(0, -1)) > 0.5) { normal.y += 1.0; boundary = true; }
    if (Solid(cell + ivec2(0, 1)) > 0.5) { normal.y -= 1.0; boundary = true; }

    if (!boundary || length(normal) == 0.0) {
        FragColor = vec2(0.0);
        return;
    }

    normal = normalize(normal);
    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    // Report force on the obstacle; normal points from the solid into the fluid.
    vec2 pressureForce = -texelFetch(pressureTexture, cell, 0).r * normal;
    vec2 shearEstimate = viscosity * velocity / max(max(cellSize.x, cellSize.y), 0.000001);
    FragColor = pressureForce + shearEstimate;
}
