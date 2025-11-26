//
// Created by jliu3103 on 11/18/25.
//
#include <iostream>
#include "grstapse/common/function/gaussian_process.hpp"


namespace grstapse
{
    GPRegressor::GPRegressor(const std::string& model_path)
    {
        // Load model with joblib
        py::gil_scoped_acquire gil;  // <-- add this
        py::object joblib = py::module_::import("joblib");
        model_ = joblib.attr("load")(py::str(model_path));
        np_ = py::module_::import("numpy");
    }

    std::vector<float> GPRegressor::predict(Eigen::Ref<const Eigen::VectorXf> Y) const
    {
        // acquire the lock on interpreter
        py::gil_scoped_acquire acquire;

        py::object Y_np = np_.attr("array")(Y);
        py::object Y_reshaped = Y_np.attr("reshape")(1, -1);
        py::object result_tuple = model_.attr("predict")(Y_reshaped, py::arg("return_std") = true);
        py::tuple result = result_tuple.cast<py::tuple>();
        py::object mu = result[0];
        py::object sigma = result[1];
        py::array pred = np_.attr("ravel")(mu).cast<py::array>();
        // copy back to C++ memory
        std::vector<float> out(pred.size());
        std::memcpy(out.data(), pred.data(), pred.size() * sizeof(double));
        // FOR DEBUG ONLY
        for (auto e: out)
        {
            std::cout << "Quality score: " << e << std::endl;
        }

        return out;
    }
}
