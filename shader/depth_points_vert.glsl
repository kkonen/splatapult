/*%%HEADER%%*/

uniform usampler2D depthTex;
uniform vec4 intrinsics;   // (fx, fy, cx, cy)
uniform mat4 mvpMat;       // projection * view * modelTransform
uniform vec2 depthRangeM;  // (minDepthM, maxDepthM)
uniform float pointSize;

out float vNormDepth;
out float vValid;

void main(void)
{
    ivec2 depthSize = textureSize(depthTex, 0);
    int u = gl_VertexID % depthSize.x;
    int v = gl_VertexID / depthSize.x;

    uint d = texelFetch(depthTex, ivec2(u, v), 0).r;
    if (d == 0u)
    {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
        gl_PointSize = 0.0;
        vNormDepth = 0.0;
        vValid = 0.0;
        return;
    }

    float z = float(d) * 0.001;
    float x = (float(u) - intrinsics.z) * z / intrinsics.x;
    float y = (float(v) - intrinsics.w) * z / intrinsics.y;

    gl_Position = mvpMat * vec4(x, y, z, 1.0);
    gl_PointSize = pointSize;
    vNormDepth = clamp((z - depthRangeM.x) / max(depthRangeM.y - depthRangeM.x, 0.001), 0.0, 1.0);
    vValid = 1.0;
}
