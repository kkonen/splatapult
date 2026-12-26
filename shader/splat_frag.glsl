/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

//
// 3d gaussian splat fragment shader
//

/*%%HEADER%%*/

in vec4 frag_color;  // radiance of splat
in vec4 frag_cov2inv;  // inverse of the 2D screen space covariance matrix of the guassian
in vec2 frag_p;  // 2D screen space center of the guassian

out vec4 out_color;

void main()
{
    vec2 d = gl_FragCoord.xy - frag_p;

    // TODO: Use texture for gaussian evaluation
    // evaluate the gaussian
    mat2 cov2Dinv = mat2(frag_cov2inv.xy, frag_cov2inv.zw);
    float r2 = dot(d, cov2Dinv * d);
    // Early discard outside 2.65-sigma ellipse before exp() to skip quad-corner ALU work
    if (r2 > 7.03f)
    {
        discard;
    }

    float g = exp(-0.5f * r2);

    // Smoothly feather the outer Gaussian tail to 0 before the 2.65-sigma quad boundary
    // so enlarged splats never show hard elliptical edges.
    float edgeFade = 1.0f - smoothstep(3.8f, 7.03f, r2);
    float alpha = frag_color.a * g * edgeFade;

    if (alpha <= (1.0f / 256.0f))
    {
        discard;
    }

    out_color.rgb = alpha * frag_color.rgb;
    out_color.a = alpha;
}
