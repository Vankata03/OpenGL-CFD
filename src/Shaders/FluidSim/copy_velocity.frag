#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;

void main()
{
    ivec2 cell = ivec2(gl_FragCoord.xy);
    FragColor = texelFetch(sourceTexture, cell, 0).rg;
}
