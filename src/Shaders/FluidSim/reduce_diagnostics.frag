#version 330 core
out vec4 FragColor;

uniform sampler2D sourceTexture;
uniform ivec2 sourceSize;

void main()
{
    ivec2 outCell = ivec2(gl_FragCoord.xy);
    ivec2 baseCell = outCell * 2;
    vec4 reduced = vec4(0.0);

    for (int y = 0; y < 2; y++) {
        for (int x = 0; x < 2; x++) {
            ivec2 sourceCell = baseCell + ivec2(x, y);
            if (sourceCell.x < sourceSize.x && sourceCell.y < sourceSize.y) {
                vec4 value = texelFetch(sourceTexture, sourceCell, 0);
                reduced.x = max(reduced.x, value.x);
                reduced.y += value.y;
                reduced.z = max(reduced.z, value.z);
                reduced.w = max(reduced.w, value.w);
            }
        }
    }

    FragColor = reduced;
}
