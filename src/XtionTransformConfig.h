#pragma once

#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <string>

// Shared calibration transform (T_splat_from_cam) used by both
// DepthOverlayRenderer and PoseRenderer so 3D depth points and
// 3D skeletons stay locked in the exact same splat-space frame.
struct XtionTransformConfig
{
    // Translation in splat world units (meters)
    glm::vec3 translation = glm::vec3(0.0f, 0.0f, 0.0f);

    // Rotation in degrees: x = pitch (around X), y = yaw (around Y), z = roll (around Z).
    // Default pitch = 180 deg aligns OpenNI camera space (+X right, +Y down, +Z forward)
    // with OpenGL/Splatapult world space (+X right, +Y up, -Z forward).
    glm::vec3 rotationDeg = glm::vec3(180.0f, 0.0f, 0.0f);

    // Uniform scale factor
    float scale = 1.0f;

    glm::mat4 ToMatrix() const
    {
        glm::mat4 m(1.0f);
        m = glm::translate(m, translation);
        m = glm::rotate(m, glm::radians(rotationDeg.y), glm::vec3(0.0f, 1.0f, 0.0f));
        m = glm::rotate(m, glm::radians(rotationDeg.x), glm::vec3(1.0f, 0.0f, 0.0f));
        m = glm::rotate(m, glm::radians(rotationDeg.z), glm::vec3(0.0f, 0.0f, 1.0f));
        m = glm::scale(m, glm::vec3(scale));
        return m;
    }

    void Reset()
    {
        translation = glm::vec3(0.0f, 0.0f, 0.0f);
        rotationDeg = glm::vec3(180.0f, 0.0f, 0.0f);
        scale = 1.0f;
    }

    // Aligns T_splat_from_cam to an OpenGL camera-to-world matrix (e.g. FlyCam)
    // so camera +Z (forward in OpenNI) points along the viewer's -Z forward axis.
    void AlignToCamera(const glm::mat4& cameraMat)
    {
        translation = glm::vec3(cameraMat[3]);

        glm::mat3 camRot(
            glm::normalize(glm::vec3(cameraMat[0])),
            glm::normalize(glm::vec3(cameraMat[1])),
            glm::normalize(glm::vec3(cameraMat[2])));

        // Multiply by R_x(180 deg) = diag(1, -1, -1)
        glm::mat3 flipYZ(
            glm::vec3(1.0f, 0.0f, 0.0f),
            glm::vec3(0.0f, -1.0f, 0.0f),
            glm::vec3(0.0f, 0.0f, -1.0f));
        glm::mat3 r = camRot * flipYZ;

        // Decompose R = R_y(yaw) * R_x(pitch) * R_z(roll)
        float sinPitch = std::clamp(-r[2][1], -1.0f, 1.0f);
        float pitch = std::asin(sinPitch);
        float cosPitch = std::cos(pitch);
        float yaw = 0.0f;
        float roll = 0.0f;

        if (std::fabs(cosPitch) > 1e-4f)
        {
            yaw = std::atan2(r[2][0], r[2][2]);
            roll = std::atan2(r[0][1], r[1][1]);
        }
        else
        {
            yaw = std::atan2(-r[0][2], r[0][0]);
            roll = 0.0f;
        }

        rotationDeg = glm::vec3(glm::degrees(pitch), glm::degrees(yaw), glm::degrees(roll));
    }

    // Persistence helpers (<scene>_xtion_calib.json)
    bool SaveJson(const std::string& filename) const;
    bool LoadJson(const std::string& filename);
};
