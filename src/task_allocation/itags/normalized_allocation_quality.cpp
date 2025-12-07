/*
 * Graphically Recursive Simultaneous Task Allocation, Planning,
 * Scheduling, and Execution
 *
 * Copyright (C) 2020-2022
 *
 * Author: Andrew Messing
 * Author: Glen Neville
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */
#include "grstapse/task_allocation/itags/normalized_allocation_quality.hpp"

// Local
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/src/Core/Matrix.h>

#include "grstapse/problem_inputs/itags_problem_inputs.hpp"
#include "grstapse/task_allocation/itags/task_allocation_math.hpp"

namespace grstapse
{
    NormalizedAllocationQuality::NormalizedAllocationQuality(
        const std::shared_ptr<const ItagsProblemInputs>& problem_inputs)
        : m_problem_inputs(problem_inputs)
        , m_quality_model_dir(problem_inputs->qualityModelDir())
        , m_quality_model_type(problem_inputs->qualityModelType())
    {
        m_model_index = m_problem_inputs->qualityModelIndex();
        loadQualityModel();
        setMaxAndMinQuality(problem_inputs);
    }

    void NormalizedAllocationQuality::loadQualityModel()
    {
        std::filesystem::path model_path;
        model_path = m_quality_model_dir + "/model_(20, 2)_" + m_quality_model_type + "_" +
                     std::to_string(m_model_index) + ".joblib";
        std::shared_ptr<GPRegressor> model_task1 = std::make_shared<GPRegressor>(model_path.string());
        m_gp_models.push_back(model_task1);

        model_path = m_quality_model_dir + "/model_(20, 4)_" + m_quality_model_type + "_" +
                     std::to_string(m_model_index) + ".joblib";
        std::shared_ptr<GPRegressor> model_task2 = std::make_shared<GPRegressor>(model_path.string());
        m_gp_models.push_back(model_task2);

        model_path = m_quality_model_dir + "/model_(30, 2)_" + m_quality_model_type + "_" +
                     std::to_string(m_model_index) + ".joblib";
        std::shared_ptr<GPRegressor> model_task3 = std::make_shared<GPRegressor>(model_path.string());
        m_gp_models.push_back(model_task3);

        model_path = m_quality_model_dir + "/model_(30, 4)_" + m_quality_model_type + "_" +
                     std::to_string(m_model_index) + ".joblib";
        std::shared_ptr<GPRegressor> model_task4 = std::make_shared<GPRegressor>(model_path.string());
        m_gp_models.push_back(model_task4);
    }

    float NormalizedAllocationQuality::predict_per_task(int task_id, Eigen::VectorXf traits)
    {
        float score = m_gp_models[task_id]->predict(traits)[0];
        return score;
    }

    float NormalizedAllocationQuality::predict(const Eigen::MatrixXf& total_traits) const
    {
        float total_allocation_quality = 0;

        for(int i = 0; i < m_gp_models.size(); i++)
        {
            Eigen::RowVectorXf traits_i = total_traits.row(i);
            // std::cout << "task " << i << ", trait vec: " << traits_i << std::endl;
            auto score = m_gp_models[i]->predict(traits_i);
            // std::cout << "task " << i << ", score: " << score[0] << std::endl;
            total_allocation_quality += score[0];
        }
        return total_allocation_quality;
    }

    float NormalizedAllocationQuality::operator()(const std::shared_ptr<IncrementalTaskAllocationNode>& node) const
    {
        // const Eigen::MatrixXf& allocation = node->allocation();
        // const float traits_linear_quality =
        //     traitsLinearQualityCalculator(*m_problem_inputs->robotTraitsMatrixReduction(),
        //                                   allocation,
        //                                   m_problem_inputs->linearCoefficientMatrix(),
        //                                   m_problem_inputs->teamTraitsMatrix());
        //
        // // ||max(E(A), 0)||_{1, 1} / ||Y||_{1,1}
        // return (m_max_quality - traits_linear_quality) / (m_max_quality - m_min_quality);

        const Eigen::MatrixXf& allocation = node->allocation();
        Eigen::MatrixXf traits_matrix     = allocatedTraitsMatrix(*m_problem_inputs->robotTraitsMatrixReduction(),
                                                              allocation,
                                                              m_problem_inputs->teamTraitsMatrix());
        float total_allocation_quality    = predict(traits_matrix);
        node->setTotalAllocationQuality(total_allocation_quality);

        return (m_max_quality - total_allocation_quality) / (m_max_quality - m_min_quality);
    }

    void NormalizedAllocationQuality::setMaxAndMinQuality(
        const std::shared_ptr<const ItagsProblemInputs>& problem_inputs)
    {
        // const Eigen::MatrixXf& allocation_max =
        // Eigen::MatrixXf::Ones(problem_inputs->linearCoefficientMatrix().rows(),
        //                                                               problem_inputs->linearCoefficientMatrix().cols());
        //
        // m_max_quality = traitsLinearQualityCalculator(*m_problem_inputs->robotTraitsMatrixReduction(),
        //                                               allocation_max,
        //                                               m_problem_inputs->linearCoefficientMatrix(),
        //                                               m_problem_inputs->teamTraitsMatrix());
        //
        //
        // const Eigen::MatrixXf& allocation_min =
        // Eigen::MatrixXf::Zero(problem_inputs->linearCoefficientMatrix().rows(),
        //                                                               problem_inputs->linearCoefficientMatrix().cols());
        // m_min_quality = traitsLinearQualityCalculator(*m_problem_inputs->robotTraitsMatrixReduction(),
        //                                               allocation_min,
        //                                               m_problem_inputs->linearCoefficientMatrix(),
        //                                               m_problem_inputs->teamTraitsMatrix());

        // const Eigen::MatrixXf& allocation_max = Eigen::MatrixXf::Ones(problem_inputs->numberOfPlanTasks(),
        //                                                              problem_inputs->numberOfRobots());
        //
        // Eigen::MatrixXf max_traits_matrix =
        //     allocatedTraitsMatrix(*problem_inputs->robotTraitsMatrixReduction(),
        //         allocation_max, m_problem_inputs->teamTraitsMatrix());
        //
        // m_max_quality = predict(max_traits_matrix);

        int num_tasks = problem_inputs->numberOfPlanTasks();
        int num_robots = problem_inputs->numberOfRobots();
        int num_combs = 1u << num_robots;

        Eigen::MatrixXf all_patterns(num_combs, num_robots);

        for (int i = 0; i < num_combs; ++i) {
            for (int bit = 0; bit < num_robots; ++bit) {
                // Fill from most significant bit (left) to least (right)
                int value = (i >> (num_robots - 1 - bit)) & 1;
                all_patterns(i, bit) = static_cast<float>(value);
            }
        }
        m_max_quality = 0.0;
        for (int j = 0; j < num_tasks; ++j)
        {
            float task_max_quality = 0.0;
            for (int i = 0; i < num_combs; ++i)
            {
                Eigen::RowVectorXf alloc = all_patterns.row(i);
                Eigen::MatrixXf traits = allocatedTraitsMatrix(*problem_inputs->robotTraitsMatrixReduction(),
                  alloc, m_problem_inputs->teamTraitsMatrix());
                float q = predict_per_task(j, traits.transpose());
                if (q > task_max_quality)
                    task_max_quality = q;
            }
            m_max_quality += task_max_quality;
        }


        std::cout << "max quality: " << m_max_quality << std::endl;

        // const Eigen::MatrixXf& allocation_min = Eigen::MatrixXf::Zero(problem_inputs->numberOfPlanTasks(),
        // problem_inputs->numberOfRobots()); Eigen::MatrixXf min_traits_matrix =
        //     allocatedTraitsMatrix(*problem_inputs->robotTraitsMatrixReduction(),
        //         allocation_min, m_problem_inputs->teamTraitsMatrix());
        //
        // m_min_quality = predict(min_traits_matrix);
        // std::cout << "min quality: " << m_min_quality << std::endl;
        m_min_quality = 0.1;
    }
}  // namespace grstapse
