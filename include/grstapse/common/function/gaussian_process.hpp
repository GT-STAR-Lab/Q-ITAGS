
#pragma once

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <pybind11/eigen.h>
#include <eigen3/Eigen/Dense>

namespace py = pybind11;

namespace grstapse
{
    class GPRegressor
    {
    public:
        GPRegressor(const std::string& model_path);

        std::vector<float> predict(Eigen::Ref<const Eigen::VectorXf> Y) const;

    private:
        py::object model_;
        py::module_ np_;
    };


}

