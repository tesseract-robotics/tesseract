/**
 * @file interpolators.h
 * @brief Common Tesseract Utilities for Interpolating
 *
 * @date January 7, 2020
 * @version TODO
 * @bug No known bugs
 *
 * @copyright Copyright (c) 2019, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef TESSERACT_COMMON_INTERPOLATORS_H
#define TESSERACT_COMMON_INTERPOLATORS_H

#include <tesseract/common/macros.h>
#include <tesseract/common/eigen_types.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <stdexcept>
#include <string>
#include <Eigen/Core>
#include <unsupported/Eigen/Splines>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

// Eigen < 3.4 gives wrong results for InterpolateWithDerivatives (https://gitlab.com/libeigen/eigen/merge_requests/41)
static_assert(EIGEN_VERSION_AT_LEAST(3, 4, 0), "tesseract::common::SplineFunction requires Eigen >= 3.4");

namespace tesseract::common
{
/** @brief Thrown when the inputs to SplineFunction cannot define a spline */
class SplineInputError : public std::invalid_argument
{
public:
  using std::invalid_argument::invalid_argument;
};

/** @brief Uses Eigen/Splines to fit a 3rd order B-Spline to the input data and provides an operator for retrieving
 * intermediate points
 *
 * Note: B-Spline may be lower order than requested for short input vectors */
class SplineFunction
{
public:
  /**
   * @brief SplineFunction Constructor for interpolating while applying restrictions on the derivatives of some points
   *
   * Example: Start/end with 0 velocity,
   * Derivatives is a VectorXd of length 2 filled with zeros;
   * Indices is then a VectorXi of length 2 filled with 0 and x_vec.size()-1
   *
   * @param x_vec Independent variable, strictly increasing, at least two values. Probably time for most motion planning
   * problems
   * @param y_vec Dependent variable, same size as x_vec. Probably joint values for most motion planning problems.
   * @param derivatives dy/dx values to impose, in the units of x_vec and y_vec
   * @param indices Indices into x_vec at which each entry of derivatives applies, same size as derivatives
   * @throws SplineInputError if the inputs are inconsistent, non-finite or x_vec is not strictly increasing
   */
  SplineFunction(const Eigen::Ref<Eigen::VectorXd>& x_vec,
                 const Eigen::Ref<Eigen::VectorXd>& y_vec,
                 const Eigen::Ref<Eigen::VectorXd>& derivatives,
                 const Eigen::Ref<Eigen::VectorXi>& indices)
  {
    validate(x_vec, y_vec);
    if (derivatives.size() != indices.size())
      throw SplineInputError("SplineFunction: derivatives has " + std::to_string(derivatives.size()) +
                             " entries but indices has " + std::to_string(indices.size()));
    if (!derivatives.allFinite())
      throw SplineInputError("SplineFunction: derivatives contains NaN or Inf");
    if (indices.size() > 0 && (indices.minCoeff() < 0 || indices.maxCoeff() >= x_vec.size()))
      throw SplineInputError("SplineFunction: derivative index out of range [0, " + std::to_string(x_vec.size()) + ")");

    x_min_ = x_vec[0];
    x_max_ = x_vec[x_vec.size() - 1];
    // Scale x values to [0:1] and curve fit with a 3rd order B-Spline. Derivatives scale by dx/du = x_max - x_min.
    spline_ = Eigen::SplineFitting<Eigen::Spline<double, 1>>::InterpolateWithDerivatives(
        Eigen::RowVectorXd(y_vec.transpose()),
        Eigen::RowVectorXd(derivatives.transpose() * (x_max_ - x_min_)),
        indices,
        std::min<unsigned>(static_cast<unsigned>(x_vec.rows()) - 1, 3),
        scaledValues(x_vec));
  }

  /**
   * @brief Constructor for interpolating with no restrictions on derivatives
   * @param x_vec Independent variable, strictly increasing, at least two values. Probably time for most motion planning
   * problems
   * @param y_vec Dependent variable, same size as x_vec. Probably joint values for most motion planning problems.
   * @throws SplineInputError if the inputs are inconsistent, non-finite or x_vec is not strictly increasing
   */
  SplineFunction(const Eigen::Ref<Eigen::VectorXd>& x_vec, const Eigen::Ref<Eigen::VectorXd>& y_vec)
  {
    validate(x_vec, y_vec);
    x_min_ = x_vec[0];
    x_max_ = x_vec[x_vec.size() - 1];
    // Scale x values to [0:1] and curve fit with a 3rd order B-Spline.
    spline_ = Eigen::SplineFitting<Eigen::Spline<double, 1>>::Interpolate(
        y_vec.transpose(), std::min<long>(x_vec.rows() - 1, 3), scaledValues(x_vec));
  }

  /** @brief Returns the y value at point x in the spline */
  double operator()(double x) const
  {
    // x values need to be scaled to [0:1] in extraction as well.
    return spline_(scaledValue(x))(0);
  }

  /** @brief Returns a vector of interpolated y values for each x in the input vector */
  Eigen::VectorXd operator()(const Eigen::Ref<Eigen::VectorXd>& x_vec) const
  {
    return x_vec.unaryExpr([this](double x) { return spline_(scaledValue(x))(0); });
  }

private:
  /** @brief Throws SplineInputError unless x_vec and y_vec define a spline: equal sizes, at least two points, all
   * values finite and x_vec strictly increasing (which also rules out a zero-width x range) */
  static void validate(const Eigen::Ref<Eigen::VectorXd>& x_vec, const Eigen::Ref<Eigen::VectorXd>& y_vec)
  {
    if (x_vec.size() != y_vec.size())
      throw SplineInputError("SplineFunction: x_vec has " + std::to_string(x_vec.size()) + " entries but y_vec has " +
                             std::to_string(y_vec.size()));
    if (x_vec.size() < 2)
      throw SplineInputError("SplineFunction: need at least 2 points, got " + std::to_string(x_vec.size()));
    if (!x_vec.allFinite() || !y_vec.allFinite())
      throw SplineInputError("SplineFunction: x_vec or y_vec contains NaN or Inf");
    for (Eigen::Index i = 1; i < x_vec.size(); ++i)
    {
      if (!(x_vec[i] > x_vec[i - 1]))
        throw SplineInputError("SplineFunction: x_vec must be strictly increasing, but x_vec[" + std::to_string(i) +
                               "] <= x_vec[" + std::to_string(i - 1) + "]");
    }
  }

  /** @brief Scales value to [0:1] based on x_min and x_max */
  double scaledValue(double x) const { return (x - x_min_) / (x_max_ - x_min_); }

  /** @brief Scales vector such that each value is [0:1] based on x_min and x_max
   *
   * It is a requirement for Interpolate that x be on the interval [0:1] */
  Eigen::RowVectorXd scaledValues(const Eigen::Ref<Eigen::VectorXd>& x_vec) const
  {
    return x_vec.unaryExpr([this](double x) { return scaledValue(x); }).transpose();
  }

  /** @brief Minimum value in x_vec. Used to scale inputs to [0:1] */
  double x_min_;
  /** @brief Maximum value in x_vec. Used to scale inputs to [0:1] */
  double x_max_;

  /** @brief One dimensional Spline that is used to interpolate the data
   *
   * Note: operator(double) returns an array of points. In this case the 0th element is the y value*/
  Eigen::Spline<double, 1> spline_;
};

/**
 * @brief Interpolates each column in a TrajArray using a cubic spline. The resuls are an evenly spaced trajectory with
 * result_length size.
 *
 * Note: While the spline will hit these points, the resulting TrajArray is not guaranteed to include the original
 * points unless result_length is of size n * (input_traj.rows() - 1) + 1
 * @param input_traj Input TrajArray. Each column will be interpolated with a cubic spline.
 * @param result_length Number of rows in the resulting TrajArray. For best results this should be size n *
 * (input_traj.rows() - 1) + 1
 * @return Resulting TrajArray of size results_length x input_traj.cols()
 */
inline TrajArray interpolateCubicSpline(const Eigen::Ref<TrajArray>& input_traj, const int& result_length)
{
  TrajArray results(result_length, input_traj.cols());
  for (long ind = 0; ind < input_traj.cols(); ind++)
  {
    // Fit the spline to the input data
    Eigen::VectorXd t_in =
        Eigen::VectorXd::LinSpaced(input_traj.rows(), 0.0, static_cast<double>(input_traj.rows() - 1));
    Eigen::VectorXd y_in = input_traj.col(ind);
    SplineFunction spline(t_in, y_in);

    // Extract evenly spaced points from spline
    Eigen::VectorXd t_out = Eigen::VectorXd::LinSpaced(result_length, 0.0, static_cast<double>(input_traj.rows() - 1));
    Eigen::VectorXd y_out = spline(t_out);
    results.col(ind) = y_out;
  }

  return results;
}

}  // namespace tesseract::common

#endif
