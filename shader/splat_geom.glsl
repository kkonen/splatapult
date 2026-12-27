/*
    Copyright (c) 2024 Anthony J. Thibault
    This software is licensed under the MIT License. See LICENSE for more details.
*/

/*%%HEADER%%*/

uniform vec4 viewport;  // x, y, WIDTH, HEIGHT

layout(points) in;
layout(triangle_strip, max_vertices = 4) out;

in vec4 geom_color[];  // radiance of splat
in vec4 geom_cov2[];  // 2D screen space covariance matrix of the gaussian

out vec4 frag_color;  // radiance of splat
out vec2 frag_uv;  // local gaussian-space coordinates in [-k, +k]^2

void main()
{
    float WIDTH = viewport.z;
    float HEIGHT = viewport.w;

    // Early discard near-transparent splats before computing covariance inverse / ellipse
    if (geom_color[0].a <= (1.0f / 255.0f))
    {
        return;
    }

    // discard splats that end up outside of a guard band
    vec4 p4 = gl_in[0].gl_Position;
    vec3 ndcP = p4.xyz / p4.w;
    if (ndcP.z < 0.25f ||
        ndcP.x > 1.6f || ndcP.x < -1.6f ||
        ndcP.y > 1.6f || ndcP.y < -1.6f)
    {
        // discard this point
        return;
    }

    mat2 cov2D = mat2(geom_cov2[0].xy, geom_cov2[0].zw);

    // compute 2d extents for the splat, using covariance matrix ellipse
    // see https://cookierobotics.com/007/
    float k = 2.65f;
    float a = cov2D[0][0];
    float b = cov2D[0][1];
    float c = cov2D[1][1];
    float apco2 = (a + c) / 2.0f;
    float amco2 = (a - c) / 2.0f;
    float term = sqrt(amco2 * amco2 + b * b);
    float maj = apco2 + term;
    float minorEig = max(apco2 - term, 0.0f);

    float r1 = k * sqrt(maj);
    float r2 = k * sqrt(minorEig);
    if (r1 < 0.50f)
    {
        return;
    }

    // Cap extreme expanded quad sizes to prevent massive full-screen fragment overdraw,
    // preserving aspect ratio; local frag_uv guarantees the Gaussian always fades to 0
    // inside the quad and never clips into hard squares.
    float maxRadius = 0.14f * max(WIDTH, HEIGHT);
    float clampScale = min(1.0f, maxRadius / max(r1, 0.0001f));
    r1 *= clampScale;
    r2 = max(r2 * clampScale, min(r1, 0.75f));

    float theta;
    if (b == 0.0f)
    {
        theta = (a >= c) ? 0.0f : radians(90.0f);
    }
    else
    {
        theta = atan(maj - a, b);
    }

    vec2 majAxis = vec2(r1 * cos(theta), r1 * sin(theta));
    vec2 minAxis = vec2(r2 * cos(theta + radians(90.0f)), r2 * sin(theta + radians(90.0f)));

    vec2 offsets[4];
    offsets[0] = majAxis + minAxis;
    offsets[1] = -majAxis + minAxis;
    offsets[2] = majAxis - minAxis;
    offsets[3] = -majAxis - minAxis;

    vec2 uvs[4];
    uvs[0] = vec2( k,  k);
    uvs[1] = vec2(-k,  k);
    uvs[2] = vec2( k, -k);
    uvs[3] = vec2(-k, -k);

    vec2 offset;
    float w = gl_in[0].gl_Position.w;
    for (int i = 0; i < 4; i++)
    {
        // transform offset back into clip space, and apply it to gl_Position.
        offset = offsets[i];
        offset.x *= (2.0f / WIDTH) * w;
        offset.y *= (2.0f / HEIGHT) * w;

        gl_Position = gl_in[0].gl_Position + vec4(offset.x, offset.y, 0.0, 0.0);
        frag_color = geom_color[0];
        frag_uv = uvs[i];

        EmitVertex();
    }

    EndPrimitive();
}
