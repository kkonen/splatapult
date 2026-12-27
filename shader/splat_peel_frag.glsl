/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

//
// 3d gaussian splat fragment shader
//

/*%%HEADER%%*/

uniform sampler2D depthTex;
uniform vec4 viewport;  // x, y, WIDTH, HEIGHT

in vec4 frag_color;  // radiance of splat
in vec2 frag_uv;  // local gaussian-space coordinates in [-k, +k]^2

out vec4 out_color;

void main()
{
    vec2 uv = gl_FragCoord.xy / viewport.zw;
    float depth = texture(depthTex, uv).r;
    if (gl_FragCoord.z <= depth)
    {
        discard;
    }

    // evaluate the gaussian in local quad coordinates
    float r2 = dot(frag_uv, frag_uv);
    if (r2 >= 7.0225f)
    {
        discard;
    }
    float g = exp(-0.5f * r2);

    out_color.rgb = frag_color.a * g * frag_color.rgb;
    out_color.a = frag_color.a * g;

    if ((frag_color.a * g) <= (10.0f / 256.0f))
    {
        discard;
    }

    /*
    // can be used to determine overdraw.
    float epsilon = 1.0f / 256.0f;
    out_color.rgb = frag_color.a * g * frag_color.rgb;
    out_color.rgb = frag_color.rgb * 0.00000001f + vec3(epsilon, epsilon, epsilon);
    out_color.a = 0.0f;
    */
}
