//
// Created by jliu3103 on 11/16/25.
//



#include <filesystem>
#include <grstapse/core.hpp>
#include <pybind11/embed.h>

namespace py = pybind11;

std::filesystem::path get_model_root()
{

    const char* env = std::getenv("MODEL_ROOT_DIR");
    return std::filesystem::path(env);
}

int main(int argc, char** argv)
{
    static py::scoped_interpreter guard{};

    // std::filesystem::path models_root = get_model_root();

    std::filesystem::path model_path = "/tmp/quality-optimized-mrta/models/model_(30,4)_box.joblib";

    std::cout << "Resolved model path: " << model_path << std::endl;

    grstapse::GPRegressor gp(model_path.string());

    std::vector<double> feat = {1.0, 0.5, 2.0, 0, 0.0, 1.0};
    std::vector<double> scores = gp.predict(feat);

    for (auto e: scores)
    {
        std::cout << e << std::endl;
    }

    return 0;
}