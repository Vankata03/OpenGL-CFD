#version 330 core
out vec2 FragColor;

uniform sampler2D sourceTexture;
uniform ivec2 sourceSize;

void main()
{
    ivec2 outCell = ivec2(gl_FragCoord.xy);
    ivec2 baseCell = outCell * 2;
    vec2 sumValue = vec2(0.0);

    for (int y = 0; y < 2; y++) {
        for (int x = 0; x < 2; x++) {
            ivec2 sourceCell = baseCell + ivec2(x, y);
            if (sourceCell.x < sourceSize.x && sourceCell.y < sourceSize.y) {
                sumValue += texelFetch(sourceTexture, sourceCell, 0).rg;
            }
        }
    }

    FragColor = sumValue;
}
