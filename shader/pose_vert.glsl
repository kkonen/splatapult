/*%%HEADER%%*/

uniform mat4 mvpMat;     // projection * view * modelTransform
uniform float pointSize;

in vec3 positionMm;      // camera-space joint position in millimeters

void main(void)
{
    vec3 posM = positionMm * 0.001;
    gl_Position = mvpMat * vec4(posM, 1.0);
    gl_PointSize = pointSize;
}
