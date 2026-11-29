#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <iostream>
#include <limits>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/interpolators.h>

TEST(TesseractCommonUnit, splineFunctionNoDerivatives)  // NOLINT
{
  Eigen::VectorXd xvals(10);
  Eigen::VectorXd yvals(xvals.rows());

  xvals << 0, 1, 2, 3, 4, 5, 6, 7, 8, 9;
  yvals = xvals.array().square();

  // Fit the spline
  tesseract::common::SplineFunction spline(xvals, yvals);

  // Check that input knots are hit exactly
  for (long ind = 0; ind < xvals.size(); ind++)
    EXPECT_NEAR(spline(xvals[ind]), yvals[ind], 1e-8);

  Eigen::VectorXd xvals_interp(8);
  xvals_interp << 1.5, 2.5, 3.5, 4.5, 5.5, 6.5, 7.5, 8.5;
  // Check that the intermediate points are within 1% for a quadratic (they should be really close)
  for (long ind = 0; ind < xvals_interp.size(); ind++)
  {
    double gt = xvals_interp[ind] * xvals_interp[ind];
    EXPECT_NEAR(spline(xvals_interp[ind]), gt, gt * 0.01 + 1e-8);
  }
}

TEST(TesseractCommonUnit, splineFunctionWithDerivatives)  // NOLINT
{
  Eigen::VectorXd xvals(10);
  Eigen::VectorXd yvals(xvals.rows());

  xvals << 0, 1, 2, 3, 4, 5, 6, 7, 8, 9;
  yvals = xvals.array().cube();

  Eigen::VectorXd derivatives(2);
  derivatives << 0., 0.;
  Eigen::VectorXi indices(2);
  indices << 0, static_cast<int>(xvals.size() - 1);

  // Fit the spline
  tesseract::common::SplineFunction spline(xvals, yvals, derivatives, indices);

  // Check that input knots are hit exactly
  for (long ind = 0; ind < xvals.size(); ind++)
    EXPECT_NEAR(spline(xvals[ind]), yvals[ind], 1e-8);
}

TEST(TesseractCommonUnit, splineFunctionDerivativesMatchConstraints)  // NOLINT
{
  // Constrain the end slopes of y = x^3 to their true values on an x range wider than [0, 1]. The slopes must hold in
  // the caller's x coordinates, not the normalized ones.
  Eigen::VectorXd xvals = Eigen::VectorXd::LinSpaced(10, 0.0, 9.0);
  Eigen::VectorXd yvals = xvals.array().cube();

  Eigen::VectorXd derivatives(2);
  derivatives << 0., 3. * 9. * 9.;
  Eigen::VectorXi indices(2);
  indices << 0, static_cast<int>(xvals.size() - 1);

  tesseract::common::SplineFunction spline(xvals, yvals, derivatives, indices);

  for (long ind = 0; ind < xvals.size(); ind++)
    EXPECT_NEAR(spline(xvals[ind]), yvals[ind], 1e-8);

  // One-sided finite differences at the ends; the step is small relative to the 9-unit range
  const double h = 1e-6;
  EXPECT_NEAR((spline(xvals[0] + h) - spline(xvals[0])) / h, derivatives[0], 1e-3);
  EXPECT_NEAR((spline(xvals[9]) - spline(xvals[9] - h)) / h, derivatives[1], 1e-3);
}

TEST(TesseractCommonUnit, splineFunctionRejectsInvalidInput)  // NOLINT
{
  using tesseract::common::SplineFunction;
  using tesseract::common::SplineInputError;

  Eigen::VectorXd x3(3);
  x3 << 0, 1, 2;
  Eigen::VectorXd y3(3);
  y3 << 0, 1, 4;

  // Fewer than two points: x range has zero width
  Eigen::VectorXd x1(1);
  x1 << 0;
  Eigen::VectorXd y1(1);
  y1 << 1;
  EXPECT_THROW(SplineFunction(x1, y1), SplineInputError);  // NOLINT

  // Mismatched sizes
  Eigen::VectorXd y2(2);
  y2 << 0, 1;
  EXPECT_THROW(SplineFunction(x3, y2), SplineInputError);  // NOLINT

  // Duplicate and decreasing x
  Eigen::VectorXd x_dup(3);
  x_dup << 0, 1, 1;
  EXPECT_THROW(SplineFunction(x_dup, y3), SplineInputError);  // NOLINT
  Eigen::VectorXd x_dec(3);
  x_dec << 0, 2, 1;
  EXPECT_THROW(SplineFunction(x_dec, y3), SplineInputError);  // NOLINT

  // All x equal: zero-width range
  Eigen::VectorXd x_same = Eigen::VectorXd::Constant(3, 1.0);
  EXPECT_THROW(SplineFunction(x_same, y3), SplineInputError);  // NOLINT

  // Non-finite values
  Eigen::VectorXd x_nan = x3;
  x_nan[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(SplineFunction(x_nan, y3), SplineInputError);  // NOLINT
  Eigen::VectorXd y_inf = y3;
  y_inf[2] = std::numeric_limits<double>::infinity();
  EXPECT_THROW(SplineFunction(x3, y_inf), SplineInputError);  // NOLINT

  // Derivative constraints: size mismatch, index out of range, non-finite value
  Eigen::VectorXd d1(1);
  d1 << 0;
  Eigen::VectorXi i2(2);
  i2 << 0, 2;
  EXPECT_THROW(SplineFunction(x3, y3, d1, i2), SplineInputError);  // NOLINT
  Eigen::VectorXi i_out(1);
  i_out << 3;
  EXPECT_THROW(SplineFunction(x3, y3, d1, i_out), SplineInputError);  // NOLINT
  Eigen::VectorXi i_neg(1);
  i_neg << -1;
  EXPECT_THROW(SplineFunction(x3, y3, d1, i_neg), SplineInputError);  // NOLINT
  Eigen::VectorXd d_nan(1);
  d_nan << std::numeric_limits<double>::quiet_NaN();
  Eigen::VectorXi i0(1);
  i0 << 0;
  EXPECT_THROW(SplineFunction(x3, y3, d_nan, i0), SplineInputError);  // NOLINT
}

TEST(TesseractCommonUnit, interpolateCubicSplineRejectsSingleWaypoint)  // NOLINT
{
  tesseract::common::TrajArray input_traj(1, 3);
  input_traj << 1, 2, 3;
  EXPECT_THROW(tesseract::common::interpolateCubicSpline(input_traj, 5),  // NOLINT
               tesseract::common::SplineInputError);
}

TEST(TesseractCommonUnit, interpolateCubicSpline)  // NOLINT
{
  tesseract::common::TrajArray input_traj(10, 5);
  Eigen::VectorXd t_in = Eigen::VectorXd::LinSpaced(input_traj.rows(), 0.0, static_cast<double>(input_traj.rows() - 1));
  input_traj.col(0) = t_in.array().square();
  input_traj.col(1) = t_in.array().cube();
  input_traj.col(2) = t_in.array().sin();
  input_traj.col(3) = t_in.array().cos();
  input_traj.col(4) = t_in.array().exp();
  std::cout << "Input Trajectory: \n" << input_traj << std::endl;

  const int result_length = 46;
  tesseract::common::TrajArray results = tesseract::common::interpolateCubicSpline(input_traj, result_length);
  std::cout << "Spline Results: \n" << results << std::endl;

  EXPECT_EQ(results.rows(), result_length);
  EXPECT_EQ(results.cols(), input_traj.cols());

  // Check that all of the knots are hit exactly
  for (long ind = 0; ind < input_traj.rows(); ind++)
  {
    EXPECT_NEAR(input_traj.col(0)[ind], results.col(0)[ind * 5], 1e-8);
    EXPECT_NEAR(input_traj.col(1)[ind], results.col(1)[ind * 5], 1e-8);
    EXPECT_NEAR(input_traj.col(2)[ind], results.col(2)[ind * 5], 1e-8);
    EXPECT_NEAR(input_traj.col(3)[ind], results.col(3)[ind * 5], 1e-8);
    EXPECT_NEAR(input_traj.col(4)[ind], results.col(4)[ind * 5], 1e-8);
  }

  // Check that the intermediate points are within a small percentage. The polynomials should be really close
  Eigen::VectorXd t_interp =
      Eigen::VectorXd::LinSpaced(results.rows(), 0.0, static_cast<double>(input_traj.rows() - 1));
  for (long ind = 0; ind < results.rows(); ind++)
  {
    EXPECT_NEAR(t_interp.array().square()[ind], results.col(0)[ind], t_interp.array().square()[ind] * 0.01 + 1e-8);
    EXPECT_NEAR(t_interp.array().cube()[ind], results.col(1)[ind], t_interp.array().cube()[ind] * 0.01 + 1e-8);
    EXPECT_NEAR(t_interp.array().sin()[ind], results.col(2)[ind], 1.0 * 0.05 + 1e-8);
    EXPECT_NEAR(t_interp.array().cos()[ind], results.col(3)[ind], 1.0 * 0.05 + 1e-8);
    EXPECT_NEAR(t_interp.array().exp()[ind], results.col(4)[ind], t_interp.array().exp()[ind] * 0.10 + 1e-8);
  }
}
