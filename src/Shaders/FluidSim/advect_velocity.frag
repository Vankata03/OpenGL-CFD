#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform sampler2D velocityTexture;
uniform sampler2D solidMaskTexture;
uniform vec2 cellSize;
uniform float deltaTime;

vec2 ClampUv(vec2 uv)
{
    vec2 gridSize = vec2(textureSize(sourceTexture, 0));
    vec2 halfTexel = 0.5 / gridSize;
    return clamp(uv, halfTexel, vec2(1.0) - halfTexel);
}

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    if (texelFetch(solidMaskTexture, cell, 0).r > 0.5) {
        FragColor = vec2(0.0);
        return;
    }

    vec2 gridSize = vec2(textureSize(sourceTexture, 0));
    vec2 velocity = texelFetch(velocityTexture, cell, 0).rg;
    vec2 cellPosition = vec2(cell) + vec2(0.5);
    vec2 backPosition = cellPosition - deltaTime * velocity / cellSize;
    vec2 uv = ClampUv(backPosition / gridSize);
    FragColor = texture(sourceTexture, uv).rg;
}
