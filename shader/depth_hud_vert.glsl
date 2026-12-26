/*%%HEADER%%*/

uniform vec4 quadRectNdc; // (xMin, yMin, xMax, yMax) in NDC [-1, 1]

out vec2 vUv;

void main(void)
{
    vec2 corner = vec2(float(gl_VertexID & 1), float((gl_VertexID >> 1) & 1));
    vec2 pos = mix(quadRectNdc.xy, quadRectNdc.zw, corner);
    gl_Position = vec4(pos, 0.0, 1.0);
    // Flip V so row 0 of the depth image appears at the top of the HUD quad
    vUv = vec2(corner.x, 1.0 - corner.y);
}
