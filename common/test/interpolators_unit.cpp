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

TEST(TesseractCommonUnit, splineFunctionDerivativesOfPolynomial)  // NOLINT
{
  // A spline of degree n reproduces a polynomial of degree n exactly, so its derivatives have closed forms. The x range
  // is neither [0, 1] nor unit length, so a missing or wrong chain-rule factor shows up in every order.
  const Eigen::VectorXd xvals = Eigen::VectorXd::LinSpaced(12, 2.0, 9.5);

  {  // y = x^3 with the default degree 3
    Eigen::VectorXd x = xvals;
    Eigen::VectorXd y = xvals.array().cube();
    const tesseract::common::SplineFunction spline(x, y);
    EXPECT_EQ(spline.degree(), 3);
    for (const double xq : { 2.0, 3.3, 5.75, 9.5 })
    {
      EXPECT_NEAR(spline.derivative(xq, 0), xq * xq * xq, 1e-8);
      EXPECT_NEAR(spline.derivative(xq, 0), spline(xq), 1e-12);
      EXPECT_NEAR(spline.derivative(xq, 1), 3.0 * xq * xq, 1e-8);
      EXPECT_NEAR(spline.derivative(xq, 2), 6.0 * xq, 1e-7);
      EXPECT_NEAR(spline.derivative(xq, 3), 6.0, 1e-6);
      EXPECT_DOUBLE_EQ(spline.derivative(xq, 4), 0.0);
    }
  }

  {  // y = x^5 with degree 5
    Eigen::VectorXd x = xvals;
    Eigen::VectorXd y = xvals.array().pow(5);
    const tesseract::common::SplineFunction spline(x, y, 5);
    EXPECT_EQ(spline.degree(), 5);
    for (const double xq : { 2.0, 3.3, 5.75, 9.5 })
    {
      EXPECT_NEAR(spline.derivative(xq, 1), 5.0 * std::pow(xq, 4), 1e-6 * std::pow(xq, 4));
      EXPECT_NEAR(spline.derivative(xq, 2), 20.0 * std::pow(xq, 3), 1e-6 * std::pow(xq, 3));
      EXPECT_NEAR(spline.derivative(xq, 3), 60.0 * xq * xq, 1e-5 * xq * xq);
    }
  }
}

TEST(TesseractCommonUnit, splineFunctionDerivativesMatchFiniteDifferences)  // NOLINT
{
  // Data that no polynomial reproduces, on unevenly spaced x
  Eigen::VectorXd xvals(11);
  xvals << -3.0, -2.4, -1.1, -0.5, 0.2, 1.0, 1.3, 2.6, 3.1, 4.4, 5.0;
  Eigen::VectorXd yvals = (0.7 * xvals.array()).sin();

  const double h = 1e-4;
  for (const unsigned degree : { 3U, 5U })
  {
    const tesseract::common::SplineFunction spline(xvals, yvals, degree);

    // Check that input knots are hit exactly for every degree
    for (long ind = 0; ind < xvals.size(); ind++)
      EXPECT_NEAR(spline(xvals[ind]), yvals[ind], 1e-10);

    for (const double xq : { -2.0, 0.6, 3.7 })
    {
      const double d1 = (spline(xq + h) - spline(xq - h)) / (2.0 * h);
      const double d2 = (spline.derivative(xq + h, 1) - spline.derivative(xq - h, 1)) / (2.0 * h);
      EXPECT_NEAR(spline.derivative(xq, 1), d1, 1e-6);
      EXPECT_NEAR(spline.derivative(xq, 2), d2, 1e-6);
      if (degree > 3)  // the third derivative of a cubic spline is piecewise constant, so only test it where smooth
      {
        const double d3 = (spline.derivative(xq + h, 2) - spline.derivative(xq - h, 2)) / (2.0 * h);
        EXPECT_NEAR(spline.derivative(xq, 3), d3, 1e-5);
      }
    }
  }

  // The vector overload agrees with the scalar one
  const tesseract::common::SplineFunction spline(xvals, yvals);
  Eigen::VectorXd xq(3);
  xq << -2.0, 0.6, 3.7;
  const Eigen::VectorXd d1 = spline.derivative(xq, 1);
  for (long ind = 0; ind < xq.size(); ind++)
    EXPECT_DOUBLE_EQ(d1[ind], spline.derivative(xq[ind], 1));
}

TEST(TesseractCommonUnit, splineFunctionMatchesEigenInterpolate)  // NOLINT
{
  // The fit is the one of Eigen::SplineFitting::Interpolate, for every degree and on unevenly spaced points
  for (const unsigned degree : { 1U, 2U, 3U, 4U, 5U })
  {
    for (const Eigen::Index n : { 2, 3, 4, 7, 50, 300 })
    {
      Eigen::VectorXd xvals(n);
      Eigen::VectorXd yvals(n);
      for (Eigen::Index i = 0; i < n; ++i)
      {
        const double u = static_cast<double>(i) / static_cast<double>(n - 1);
        xvals[i] = -2.0 + (7.0 * (u + (0.3 * u * (1.0 - u) * std::sin(11.0 * u))));
        yvals[i] = std::sin(3.0 * xvals[i]) + (0.1 * xvals[i] * xvals[i]);
      }

      const tesseract::common::SplineFunction spline(xvals, yvals, degree);

      const Eigen::RowVectorXd parameters = ((xvals.array() - xvals[0]) / (xvals[n - 1] - xvals[0])).transpose();
      const auto reference = Eigen::SplineFitting<Eigen::Spline<double, 1>>::Interpolate(
          Eigen::RowVectorXd(yvals.transpose()),
          std::min<Eigen::Index>(n - 1, static_cast<Eigen::Index>(degree)),
          parameters);

      for (int k = 0; k <= 200; ++k)
      {
        const double u = static_cast<double>(k) / 200.0;
        EXPECT_NEAR(spline(xvals[0] + (u * (xvals[n - 1] - xvals[0]))), reference(u)(0), 1e-9);
      }
    }
  }
}

TEST(TesseractCommonUnit, splineFunctionManyPoints)  // NOLINT
{
  // The cost of the fit grows linearly with the number of points: a dense factorization of this many points would
  // need gigabytes of memory
  const Eigen::Index n = 50000;
  Eigen::VectorXd xvals = Eigen::VectorXd::LinSpaced(n, 0.0, 100.0);
  Eigen::VectorXd yvals = xvals.array().sin();

  const tesseract::common::SplineFunction spline(xvals, yvals);

  for (Eigen::Index i = 0; i + 1 < n; i += 97)
  {
    EXPECT_NEAR(spline(xvals[i]), yvals[i], 1e-9);
    const double mid = 0.5 * (xvals[i] + xvals[i + 1]);
    EXPECT_NEAR(spline(mid), std::sin(mid), 1e-9);
    EXPECT_NEAR(spline.derivative(mid, 1), std::cos(mid), 1e-6);
  }
}

TEST(TesseractCommonUnit, splineFunctionDegree)  // NOLINT
{
  using tesseract::common::SplineFunction;
  using tesseract::common::SplineInputError;

  Eigen::VectorXd x3(3);
  x3 << 0.0, 1.0, 3.0;
  Eigen::VectorXd y3(3);
  y3 << 1.0, -1.0, 2.0;

  // The degree is lowered for short inputs, and the spline still hits the points
  const SplineFunction lowered(x3, y3, 5);
  EXPECT_EQ(lowered.degree(), 2);
  for (long ind = 0; ind < x3.size(); ind++)
    EXPECT_NEAR(lowered(x3[ind]), y3[ind], 1e-10);
  EXPECT_DOUBLE_EQ(lowered.derivative(1.5, 3), 0.0);

  // Degree 1 is piecewise linear
  const SplineFunction linear(x3, y3, 1);
  EXPECT_EQ(linear.degree(), 1);
  EXPECT_NEAR(linear(0.5), 0.0, 1e-10);
  EXPECT_NEAR(linear.derivative(0.5, 1), -2.0, 1e-10);
  EXPECT_NEAR(linear.derivative(2.0, 1), 1.5, 1e-10);

  EXPECT_THROW(SplineFunction(x3, y3, 0), SplineInputError);    // NOLINT
  EXPECT_THROW(lowered.derivative(1.0, -1), SplineInputError);  // NOLINT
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
