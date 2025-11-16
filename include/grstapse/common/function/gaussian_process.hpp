
#ifndef GRSTAPSE_GAUSSIAN_PROCESS_HPP
#define GRSTAPSE_GAUSSIAN_PROCESS_HPP

#endif  // GRSTAPSE_GAUSSIAN_PROCESS_HPP

#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>

namespace py = pybind11;

class GPRegressor
{
public:
    GPRegressor(const std::string& model_path)
    {
        // Load model with joblib
        py::object joblib = py::module_::import("joblib");
        model_ = joblib.attr("load")(py::str(model_path));
        np_ = py::module_::import("numpy");
    }

    std::vector<double> predict(const std::vector<double>& Y)
    {
        // acquire the lock on interpreter
        py::gil_scoped_acquire acquire;

        py::object s_pred = model_.attr("predict")(Y, py::arg("return_std") = false);
        // y_pred is shape (n_samples,) or (n_samples, 1). Flatten robustly:
        py::array s_arr = np_.attr("ravel")(s_pred).cast<py::array>();

        std::vector<double> out(s_arr.size());
        std::memcpy(out.data(), s_arr.data(), s_arr.size() * sizeof(double));
        return out;
    }

private:
    py::object model_;
    py::module_ np_;
};

