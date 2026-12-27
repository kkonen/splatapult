/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

//
// 3d gaussian splat fragment shader
//

/*%%HEADER%%*/

in vec4 frag_color;  // radiance of splat
in vec2 frag_uv;  // local gaussian-space coordinates in [-k, +k]^2

out vec4 out_color;

void main()
{
    // Evaluate Gaussian in local quad coordinates so clamped/large splats always fade
    // smoothly to zero before reaching the quad boundary (never hard squares).
    float r2 = dot(frag_uv, frag_uv);
    // Early discard outside 2.65-sigma ellipse before exp() to skip quad-corner ALU work
    if (r2 >= 7.0225f)
    {
        discard;
    }

    float g = exp(-0.5f * r2);

    // Smoothly feather the outer Gaussian tail to 0 before the 2.65-sigma quad boundary
    // so enlarged splats never show hard elliptical or square edges.
    float edgeFade = 1.0f - smoothstep(3.8f, 7.0225f, r2);
    float alpha = frag_color.a * g * edgeFade;

    if (alpha <= (1.0f / 256.0f))
    {
        discard;
    }

    out_color.rgb = alpha * frag_color.rgb;
    out_color.a = alpha;
}
