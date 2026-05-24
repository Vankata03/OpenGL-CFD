#version 330 core
layout (location = 0) out vec2 OutVelocity;
layout (location = 1) out float OutDye;

uniform sampler2D velocityTexture;
uniform sampler2D dyeTexture;
uniform sampler2D solidMaskTexture;
uniform float deltaTime;
uniform float inflowVelocity;
uniform float dyeDecay;
uniform int frontalSource;

float Solid(ivec2 cell)
{
    ivec2 gridSize = textureSize(solidMaskTexture, 0);
    ivec2 clampedCell = clamp(cell, ivec2(0), gridSize - ivec2(1));
    return texelFetch(solidMaskTexture, clampedCell, 0).r;
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    ivec2 gridSize = textureSize(velocityTexture, 0);

    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    float dye = max(texelFetch(dyeTexture, cell, 0).r - dyeDecay * deltaTime, 0.0);

    if (Solid(cell) > 0.5) {
        OutVelocity = vec2(0.0);
        OutDye = 0.0;
        return;
    }

    if (frontalSource == 0 && cell.x == 0) {
        velocity = vec2(inflowVelocity, 0.0);
        float y = float(cell.y) / max(float(gridSize.y - 1), 1.0);
        dye = (y > 0.45 && y < 0.55) ? 1.0 : 0.0;
    }

    if (frontalSource == 0 && cell.x == 1) {
        float y = float(cell.y) / max(float(gridSize.y - 1), 1.0);
        if (y > 0.45 && y < 0.55) {
            dye = 1.0;
        }
    }

    if (frontalSource == 0 && cell.x == gridSize.x - 1) {
        velocity = texelFetch(velocityTexture, ivec2(gridSize.x - 2, cell.y), 0).rg;
    }

    if (cell.y == 0 || cell.y == gridSize.y - 1) {
        velocity.y = -velocity.y;
    }

    if (frontalSource == 1) {
        vec2 normal = vec2(0.0);
        bool boundary = false;
        if (Solid(cell + ivec2(-1, 0)) > 0.5) { normal.x += 1.0; boundary = true; }
        if (Solid(cell + ivec2(1, 0)) > 0.5) { normal.x -= 1.0; boundary = true; }
        if (Solid(cell + ivec2(0, -1)) > 0.5) { normal.y += 1.0; boundary = true; }
        if (Solid(cell + ivec2(0, 1)) > 0.5) { normal.y -= 1.0; boundary = true; }
        if (boundary && length(normal) > 0.0) {
            velocity = normalize(normal) * 2.0;
            dye = 1.0;
        }
    }

    OutVelocity = velocity;
    OutDye = dye;
}
