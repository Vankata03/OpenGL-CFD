#version 430 core

in vec2 TexCoord;
out vec4 FragColor;

uniform sampler3D dyeTexture;
uniform sampler3D pressureTexture;
uniform sampler3D solidMaskTexture;
uniform int displayMode;
uniform int sliceAxis;
uniform float sliceOffset;
uniform float intensity;

vec3 sampleCoord()
{
    float z = clamp(sliceOffset, 0.0, 1.0);
    if (sliceAxis == 0) {
        return vec3(z, TexCoord.x, TexCoord.y);
    }
    if (sliceAxis == 1) {
        return vec3(TexCoord.x, z, TexCoord.y);
    }
    return vec3(TexCoord.x, TexCoord.y, z);
}

void main()
{
    vec3 coord = sampleCoord();
    float solid = texture(solidMaskTexture, coord).r;

    if (solid > 0.5) {
        FragColor = vec4(0.08, 0.08, 0.08, 1.0);
        return;
    }

    if (displayMode == 1) {
        float pressure = texture(pressureTexture, coord).r;
        vec3 color = pressure >= 0.0 ? vec3(pressure * intensity, 0.05, 0.05)
                                     : vec3(0.05, 0.1, -pressure * intensity);
        FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
        return;
    }

    float dye = texture(dyeTexture, coord).r;
    vec3 color = vec3(dye * intensity);
    FragColor = vec4(clamp(color, 0.0, 1.0), 1.0);
}
