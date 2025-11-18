
#pragma once

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

namespace py = pybind11;

namespace grstapse
{
    class GPRegressor
    {
    public:
        GPRegressor(const std::string& model_path);

        std::vector<double> predict(const std::vector<double>& Y);

    private:
        py::object model_;
        py::module_ np_;
    };


}

