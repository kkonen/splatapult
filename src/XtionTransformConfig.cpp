#include "XtionTransformConfig.h"

#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>

#include "core/log.h"

bool XtionTransformConfig::SaveJson(const std::string& filename) const
{
    try
    {
        nlohmann::json j;
        j["translation"] = { translation.x, translation.y, translation.z };
        j["rotationDeg"] = { rotationDeg.x, rotationDeg.y, rotationDeg.z };
        j["scale"] = scale;

        const glm::mat4 m = ToMatrix();
        nlohmann::json matArr = nlohmann::json::array();
        for (int col = 0; col < 4; ++col)
        {
            for (int row = 0; row < 4; ++row)
            {
                matArr.push_back(m[col][row]);
            }
        }
        j["T_splat_from_cam_col_major"] = matArr;

        std::ofstream ofs(filename);
        if (!ofs.is_open())
        {
            Log::E("XtionTransformConfig: failed to open \"%s\" for writing\n", filename.c_str());
            return false;
        }
        ofs << std::setw(2) << j << "\n";
        return ofs.good();
    }
    catch (const std::exception& e)
    {
        Log::E("XtionTransformConfig::SaveJson failed: %s\n", e.what());
        return false;
    }
}

bool XtionTransformConfig::LoadJson(const std::string& filename)
{
    try
    {
        std::ifstream ifs(filename);
        if (!ifs.is_open())
        {
            return false;
        }

        nlohmann::json j = nlohmann::json::parse(ifs);
        if (j.contains("translation") && j["translation"].is_array() && j["translation"].size() == 3)
        {
            translation.x = j["translation"][0].get<float>();
            translation.y = j["translation"][1].get<float>();
            translation.z = j["translation"][2].get<float>();
        }
        if (j.contains("rotationDeg") && j["rotationDeg"].is_array() && j["rotationDeg"].size() == 3)
        {
            rotationDeg.x = j["rotationDeg"][0].get<float>();
            rotationDeg.y = j["rotationDeg"][1].get<float>();
            rotationDeg.z = j["rotationDeg"][2].get<float>();
        }
        if (j.contains("scale") && j["scale"].is_number())
        {
            scale = std::clamp(j["scale"].get<float>(), 0.05f, 20.0f);
        }
        return true;
    }
    catch (const std::exception& e)
    {
        Log::W("XtionTransformConfig::LoadJson(\"%s\") failed: %s\n", filename.c_str(), e.what());
        return false;
    }
}
