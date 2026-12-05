/**
 * @file implicit_sdf_collision_solver.cpp
 * @brief Backend-neutral collision queries between implicit signed-distance shapes.
 *
 * The multi-start optimization strategy is adapted from MuJoCo's SDF collision implementation:
 * https://github.com/google-deepmind/mujoco/blob/main/src/engine/engine_collision_sdf.c
 * MuJoCo is licensed under the Apache License, Version 2.0.
 *
 * @copyright Copyright (c) 2026, Tesseract Robotics
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 */

#include <tesseract/collision/implicit_sdf_collision_solver.h>

#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace tesseract::collision
{
namespace
{
constexpr double GRADIENT_TOLERANCE = 1e-12;
constexpr double ARMIJO_FACTOR = 0.1;
constexpr double STEP_REDUCTION = 0.5;

struct ObjectiveValue
{
  double value;
  Eigen::Vector3d gradient;
};

void validateConfig(const ImplicitSDFCollisionConfig& config)
{
  if (config.initial_sample_count <= 0)
    throw std::invalid_argument("ImplicitSDFCollisionConfig: initial_sample_count must be positive");
  if (config.max_iterations <= 0)
    throw std::invalid_argument("ImplicitSDFCollisionConfig: max_iterations must be positive");
  if (config.max_contacts <= 0)
    throw std::invalid_argument("ImplicitSDFCollisionConfig: max_contacts must be positive");
  if (!std::isfinite(config.contact_margin) || config.contact_margin < 0.0)
    throw std::invalid_argument("ImplicitSDFCollisionConfig: contact_margin must be finite and nonnegative");
  if (!std::isfinite(config.minimum_step) || config.minimum_step <= 0.0)
    throw std::invalid_argument("ImplicitSDFCollisionConfig: minimum_step must be finite and positive");
  if (!std::isfinite(config.duplicate_tolerance) || config.duplicate_tolerance < 0.0)
    throw std::invalid_argument("ImplicitSDFCollisionConfig: duplicate_tolerance must be finite and nonnegative");
}

double halton(int index, int base)
{
  double result = 0.0;
  double fraction = 1.0;
  while (index > 0)
  {
    fraction /= static_cast<double>(base);
    result += fraction * static_cast<double>(index % base);
    index /= base;
  }
  return result;
}

Eigen::AlignedBox3d expandAABB(const Eigen::AlignedBox3d& aabb, double expansion)
{
  const Eigen::Vector3d offset = Eigen::Vector3d::Constant(std::max(0.0, expansion));
  return { aabb.min() - offset, aabb.max() + offset };
}

Eigen::AlignedBox3d intersectAABBs(const Eigen::AlignedBox3d& aabb0, const Eigen::AlignedBox3d& aabb1)
{
  return { aabb0.min().cwiseMax(aabb1.min()), aabb0.max().cwiseMin(aabb1.max()) };
}

Eigen::AlignedBox3d transformAABB(const Eigen::AlignedBox3d& aabb, const Eigen::Isometry3d& pose)
{
  Eigen::AlignedBox3d transformed;
  transformed.setEmpty();
  for (int index = 0; index < 8; ++index)
  {
    Eigen::Vector3d corner;
    corner.x() = ((index & 1) != 0) ? aabb.max().x() : aabb.min().x();
    corner.y() = ((index & 2) != 0) ? aabb.max().y() : aabb.min().y();
    corner.z() = ((index & 4) != 0) ? aabb.max().z() : aabb.min().z();
    transformed.extend(pose * corner);
  }
  return transformed;
}

Eigen::Vector3d safeGradient(const ImplicitSDFShape& shape, const Eigen::Vector3d& point)
{
  Eigen::Vector3d gradient = shape.gradient(point);
  if (!gradient.allFinite() || gradient.squaredNorm() <= GRADIENT_TOLERANCE)
  {
    const double distance = shape.distance(point);
    const double step = std::max(1e-7, shape.aabb.diagonal().minCoeff() * 1e-6);
    if (!std::isfinite(distance) || !std::isfinite(step) || step <= 0.0)
      return Eigen::Vector3d::Zero();

    for (Eigen::Index axis = 0; axis < 3; ++axis)
    {
      Eigen::Vector3d offset = Eigen::Vector3d::Zero();
      offset[axis] = step;
      gradient[axis] = (shape.distance(point + offset) - distance) / step;
    }
    if (!gradient.allFinite() || gradient.squaredNorm() <= GRADIENT_TOLERANCE)
      return Eigen::Vector3d::Zero();
  }
  return gradient.normalized();
}

ObjectiveValue evaluateCollisionObjective(const ImplicitSDFShape& shape0,
                                          const ImplicitSDFShape& shape1,
                                          const Eigen::Vector3d& point)
{
  const double distance0 = shape0.distance(point);
  const double distance1 = shape1.distance(point);
  const Eigen::Vector3d gradient0 = safeGradient(shape0, point);
  const Eigen::Vector3d gradient1 = safeGradient(shape1, point);

  const bool use_shape0 = distance0 > distance1;
  const double maximum_distance = use_shape0 ? distance0 : distance1;
  const Eigen::Vector3d& maximum_gradient = use_shape0 ? gradient0 : gradient1;
  const double maximum_sign = (maximum_distance > 0.0) ? 1.0 : -1.0;

  return { distance0 + distance1 + std::abs(maximum_distance),
           gradient0 + gradient1 + (maximum_sign * maximum_gradient) };
}

ObjectiveValue evaluateIntersectionObjective(const ImplicitSDFShape& shape0,
                                             const ImplicitSDFShape& shape1,
                                             const Eigen::Vector3d& point)
{
  const double distance0 = shape0.distance(point);
  const double distance1 = shape1.distance(point);
  if (distance0 > distance1)
    return { distance0, safeGradient(shape0, point) };
  return { distance1, safeGradient(shape1, point) };
}

template <typename ObjectiveFunction>
double minimizeObjective(Eigen::Vector3d& point,
                         const Eigen::AlignedBox3d& bounds,
                         int iterations,
                         double minimum_step,
                         const ObjectiveFunction& objective)
{
  double value = std::numeric_limits<double>::infinity();
  for (int iteration = 0; iteration < iterations; ++iteration)
  {
    const ObjectiveValue current = objective(point);
    if (!std::isfinite(current.value) || !current.gradient.allFinite())
      return std::numeric_limits<double>::infinity();

    const double gradient_squared_norm = current.gradient.squaredNorm();
    if (gradient_squared_norm <= GRADIENT_TOLERANCE)
      return current.value;

    double step = 2.0;
    Eigen::Vector3d candidate = point;
    double candidate_value = current.value;
    while (true)
    {
      step *= STEP_REDUCTION;
      candidate = point - (step * current.gradient);
      candidate = candidate.cwiseMax(bounds.min()).cwiseMin(bounds.max());
      candidate_value = objective(candidate).value;
      if (step <= minimum_step || (std::isfinite(candidate_value) &&
                                   candidate_value - current.value <= -ARMIJO_FACTOR * step * gradient_squared_norm))
        break;
    }

    if (!std::isfinite(candidate_value) || candidate_value >= current.value)
      return current.value;

    point = candidate;
    value = candidate_value;
  }
  return value;
}

bool makeContact(ImplicitSDFContact& contact,
                 const ImplicitSDFShape& shape0,
                 const ImplicitSDFShape& shape1,
                 const Eigen::Vector3d& point,
                 double margin)
{
  const double distance0 = shape0.distance(point);
  const double distance1 = shape1.distance(point);
  const Eigen::Vector3d gradient0 = safeGradient(shape0, point);
  const Eigen::Vector3d gradient1 = safeGradient(shape1, point);
  if (!std::isfinite(distance0) || !std::isfinite(distance1) || gradient0.isZero() || gradient1.isZero())
    return false;

  Eigen::Vector3d normal = gradient0 - gradient1;
  if (normal.squaredNorm() <= GRADIENT_TOLERANCE)
    normal = gradient0;
  if (normal.squaredNorm() <= GRADIENT_TOLERANCE)
    return false;
  normal.normalize();

  const Eigen::Vector3d nearest0 = point - (distance0 * gradient0);
  const Eigen::Vector3d nearest1 = point - (distance1 * gradient1);
  const double signed_distance = (nearest1 - nearest0).dot(normal);
  if (!std::isfinite(signed_distance) || signed_distance > margin)
    return false;

  contact.distance = signed_distance;
  contact.normal = normal;
  contact.nearest_points = { nearest0, nearest1 };
  contact.point = (nearest0 + nearest1) / 2.0;
  return true;
}

void appendUniqueContact(std::vector<ImplicitSDFContact>& contacts,
                         ImplicitSDFContact contact,
                         double duplicate_tolerance)
{
  const double tolerance_squared = duplicate_tolerance * duplicate_tolerance;
  for (auto& existing : contacts)
  {
    if ((existing.point - contact.point).squaredNorm() <= tolerance_squared)
    {
      if (contact.distance < existing.distance)
        existing = std::move(contact);
      return;
    }
  }
  contacts.push_back(std::move(contact));
}

std::vector<ImplicitSDFContact> selectContacts(std::vector<ImplicitSDFContact> candidates, int maximum_count)
{
  if (maximum_count <= 0 || candidates.empty())
    return {};

  std::sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
    return lhs.distance < rhs.distance;
  });
  if (static_cast<int>(candidates.size()) <= maximum_count)
    return candidates;

  std::vector<ImplicitSDFContact> selected;
  selected.reserve(static_cast<std::size_t>(maximum_count));
  selected.push_back(candidates.front());
  std::vector<double> minimum_distance_squared(candidates.size(), std::numeric_limits<double>::infinity());
  std::vector<bool> used(candidates.size(), false);
  used.front() = true;

  while (static_cast<int>(selected.size()) < maximum_count)
  {
    std::size_t best_index = 0;
    double best_distance_squared = -1.0;
    for (std::size_t index = 0; index < candidates.size(); ++index)
    {
      if (used[index])
        continue;

      const double distance_squared = (candidates[index].point - selected.back().point).squaredNorm();
      minimum_distance_squared[index] = std::min(minimum_distance_squared[index], distance_squared);
      if (minimum_distance_squared[index] > best_distance_squared)
      {
        best_distance_squared = minimum_distance_squared[index];
        best_index = index;
      }
    }

    used[best_index] = true;
    selected.push_back(candidates[best_index]);
  }
  return selected;
}

ImplicitSDFShape makeWorldShape(ImplicitSDFShape::DistanceFunction local_distance,
                                ImplicitSDFShape::GradientFunction local_gradient,
                                const Eigen::AlignedBox3d& local_aabb,
                                const Eigen::Isometry3d& pose)
{
  const Eigen::Isometry3d inverse_pose = pose.inverse();
  ImplicitSDFShape shape;
  shape.distance = [distance = std::move(local_distance), inverse_pose](const Eigen::Vector3d& point) {
    return distance(inverse_pose * point);
  };
  shape.gradient = [gradient = std::move(local_gradient), inverse_pose, pose](const Eigen::Vector3d& point) {
    const Eigen::Vector3d local_result = gradient(inverse_pose * point);
    return Eigen::Vector3d(pose.linear() * local_result);
  };
  shape.aabb = transformAABB(local_aabb, pose);
  return shape;
}

ImplicitSDFShape::GradientFunction makeNumericalGradient(const ImplicitSDFShape::DistanceFunction& distance,
                                                         double step)
{
  return [distance, step](const Eigen::Vector3d& point) {
    Eigen::Vector3d gradient;
    for (Eigen::Index axis = 0; axis < 3; ++axis)
    {
      Eigen::Vector3d offset = Eigen::Vector3d::Zero();
      offset[axis] = step;
      gradient[axis] = (distance(point + offset) - distance(point - offset)) / (2.0 * step);
    }
    return gradient;
  };
}

double cappedConeDistance(const Eigen::Vector3d& point, double radius, double half_height)
{
  const Eigen::Vector2d q(point.head<2>().norm(), point.z());
  const Eigen::Vector2d k1(0.0, half_height);
  const Eigen::Vector2d k2(-radius, 2.0 * half_height);
  const double cap_radius = (q.y() < 0.0) ? radius : 0.0;
  const Eigen::Vector2d cap(q.x() - std::min(q.x(), cap_radius), std::abs(q.y()) - half_height);
  const double denominator = k2.squaredNorm();
  const double projection = std::clamp((k1 - q).dot(k2) / denominator, 0.0, 1.0);
  const Eigen::Vector2d side = q - k1 + (projection * k2);
  const double sign = (side.x() < 0.0 && cap.y() < 0.0) ? -1.0 : 1.0;
  return sign * std::sqrt(std::min(cap.squaredNorm(), side.squaredNorm()));
}
}  // namespace

bool ImplicitSDFShape::isValid() const
{
  return static_cast<bool>(distance) && static_cast<bool>(gradient) && !aabb.isEmpty() && aabb.min().allFinite() &&
         aabb.max().allFinite();
}

std::vector<ImplicitSDFContact> collideImplicitSDF(const ImplicitSDFShape& shape0,
                                                   const ImplicitSDFShape& shape1,
                                                   const ImplicitSDFCollisionConfig& config)
{
  validateConfig(config);
  if (!shape0.isValid())
    throw std::invalid_argument("collideImplicitSDF: shape0 is invalid");
  if (!shape1.isValid())
    throw std::invalid_argument("collideImplicitSDF: shape1 is invalid");

  const double half_margin = std::max(0.0, config.contact_margin) / 2.0;
  const Eigen::AlignedBox3d bounds =
      intersectAABBs(expandAABB(shape0.aabb, half_margin), expandAABB(shape1.aabb, half_margin));
  if (bounds.isEmpty())
    return {};

  std::vector<ImplicitSDFContact> candidates;
  candidates.reserve(static_cast<std::size_t>(config.initial_sample_count));
  for (int sample = 0; sample < config.initial_sample_count; ++sample)
  {
    Eigen::Vector3d point;
    if (sample == 0)
    {
      point = bounds.center();
    }
    else
    {
      point.x() = bounds.min().x() + (bounds.sizes().x() * halton(sample, 2));
      point.y() = bounds.min().y() + (bounds.sizes().y() * halton(sample, 3));
      point.z() = bounds.min().z() + (bounds.sizes().z() * halton(sample, 5));
    }

    const auto collision_objective = [&shape0, &shape1](const Eigen::Vector3d& candidate) {
      return evaluateCollisionObjective(shape0, shape1, candidate);
    };
    const double objective =
        minimizeObjective(point, bounds, config.max_iterations, config.minimum_step, collision_objective);
    if (!std::isfinite(objective))
      continue;

    const auto intersection_objective = [&shape0, &shape1](const Eigen::Vector3d& candidate) {
      return evaluateIntersectionObjective(shape0, shape1, candidate);
    };
    minimizeObjective(point, bounds, 1, config.minimum_step, intersection_objective);

    ImplicitSDFContact contact;
    if (makeContact(contact, shape0, shape1, point, config.contact_margin))
      appendUniqueContact(candidates, std::move(contact), config.duplicate_tolerance);
  }

  return selectContacts(std::move(candidates), config.max_contacts);
}

ImplicitSDFShape makeImplicitSDFShape(const tesseract::geometry::Geometry& geometry, const Eigen::Isometry3d& pose)
{
  if (!pose.matrix().allFinite())
    throw std::invalid_argument("makeImplicitSDFShape: pose must be finite");

  using tesseract::geometry::GeometryType;
  switch (geometry.getType())
  {
    case GeometryType::BOX:
    {
      const auto& box = static_cast<const tesseract::geometry::Box&>(geometry);
      const Eigen::Vector3d half_extents(box.getX() / 2.0, box.getY() / 2.0, box.getZ() / 2.0);
      const auto distance = [half_extents](const Eigen::Vector3d& point) {
        const Eigen::Vector3d q = point.cwiseAbs() - half_extents;
        return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
      };
      return makeWorldShape(
          distance, makeNumericalGradient(distance, 1e-6), Eigen::AlignedBox3d(-half_extents, half_extents), pose);
    }
    case GeometryType::SPHERE:
    {
      const auto& sphere = static_cast<const tesseract::geometry::Sphere&>(geometry);
      const double radius = sphere.getRadius();
      return makeWorldShape([radius](const Eigen::Vector3d& point) { return point.norm() - radius; },
                            [](const Eigen::Vector3d& point) {
                              const double norm = point.norm();
                              return (norm > GRADIENT_TOLERANCE) ? Eigen::Vector3d(point / norm) :
                                                                   Eigen::Vector3d::Zero();
                            },
                            Eigen::AlignedBox3d(Eigen::Vector3d::Constant(-radius), Eigen::Vector3d::Constant(radius)),
                            pose);
    }
    case GeometryType::CYLINDER:
    {
      const auto& cylinder = static_cast<const tesseract::geometry::Cylinder&>(geometry);
      const double radius = cylinder.getRadius();
      const double half_height = cylinder.getLength() / 2.0;
      const auto distance = [radius, half_height](const Eigen::Vector3d& point) {
        const Eigen::Vector2d q(point.head<2>().norm() - radius, std::abs(point.z()) - half_height);
        return std::min(q.maxCoeff(), 0.0) + q.cwiseMax(0.0).norm();
      };
      return makeWorldShape(distance,
                            makeNumericalGradient(distance, 1e-6),
                            Eigen::AlignedBox3d(Eigen::Vector3d(-radius, -radius, -half_height),
                                                Eigen::Vector3d(radius, radius, half_height)),
                            pose);
    }
    case GeometryType::CONE:
    {
      const auto& cone = static_cast<const tesseract::geometry::Cone&>(geometry);
      const double radius = cone.getRadius();
      const double half_height = cone.getLength() / 2.0;
      const auto distance = [radius, half_height](const Eigen::Vector3d& point) {
        return cappedConeDistance(point, radius, half_height);
      };
      return makeWorldShape(distance,
                            makeNumericalGradient(distance, 1e-6),
                            Eigen::AlignedBox3d(Eigen::Vector3d(-radius, -radius, -half_height),
                                                Eigen::Vector3d(radius, radius, half_height)),
                            pose);
    }
    case GeometryType::CAPSULE:
    {
      const auto& capsule = static_cast<const tesseract::geometry::Capsule&>(geometry);
      const double radius = capsule.getRadius();
      const double half_height = capsule.getLength() / 2.0;
      const auto distance = [radius, half_height](const Eigen::Vector3d& point) {
        Eigen::Vector3d axis_point(0.0, 0.0, std::clamp(point.z(), -half_height, half_height));
        return (point - axis_point).norm() - radius;
      };
      return makeWorldShape(distance,
                            makeNumericalGradient(distance, 1e-6),
                            Eigen::AlignedBox3d(Eigen::Vector3d(-radius, -radius, -half_height - radius),
                                                Eigen::Vector3d(radius, radius, half_height + radius)),
                            pose);
    }
    case GeometryType::SIGNED_DISTANCE_FIELD:
    {
      const auto& sdf = static_cast<const tesseract::geometry::SignedDistanceField&>(geometry);
      const Eigen::Vector3d scale = sdf.getScale();
      if (!scale.allFinite() || (scale.array() <= 0.0).any())
        throw std::invalid_argument("makeImplicitSDFShape: signed distance field scale must be finite and positive");
      if (!scale.isApprox(Eigen::Vector3d::Constant(scale.x())))
        throw std::invalid_argument("makeImplicitSDFShape: nonuniform signed distance field scaling is unsupported");
      if (sdf.getDimensions().minCoeff() < 2 || sdf.getDomain().isEmpty() || !sdf.getDomain().min().allFinite() ||
          !sdf.getDomain().max().allFinite())
        throw std::invalid_argument("makeImplicitSDFShape: signed distance field domain is invalid");

      const double distance_scale = scale.x();
      const Eigen::AlignedBox3d domain = sdf.getDomain();
      const auto distance = [&sdf, domain, scale, distance_scale](const Eigen::Vector3d& point) {
        const Eigen::Vector3d local_point = point.cwiseQuotient(scale);
        if (!domain.contains(local_point))
          return std::numeric_limits<double>::infinity();
        return sdf.getDistance(local_point) * distance_scale;
      };
      // The field supplies its own gradient: exact for grid-backed and sparse fields, one batched
      // sampler call for a function-backed one. Under a uniform scale s the scaled distance is
      // s * d(p / s), whose gradient is the local gradient unchanged.
      const auto gradient = [&sdf, domain, scale](const Eigen::Vector3d& point) {
        const Eigen::Vector3d local_point = point.cwiseQuotient(scale);
        if (!domain.contains(local_point))
          return Eigen::Vector3d::Zero().eval();
        return sdf.getGradient(local_point);
      };
      Eigen::AlignedBox3d scaled_domain(sdf.getDomain().min().cwiseProduct(scale),
                                        sdf.getDomain().max().cwiseProduct(scale));
      return makeWorldShape(distance, gradient, scaled_domain, pose);
    }
    default:
      return {};
  }
}

namespace
{
/** @brief Largest piece read as one point near contact: a thin wall between two reads 1 mm apart could hide. */
constexpr double MAX_LEAF_RADIUS = 0.0005;
/** @brief Nor larger than this many voxels: finer than the field resolves is wasted. */
constexpr double LEAF_VOXELS = 0.5;
/**
 * @brief Answered field reads per check after which the tolerance doubles, and again after as many more. A
 * large face lying flat against a surface needs about its area / leaf^2 reads to settle; this keeps such a
 * check to a few milliseconds, at a coarser (never too far) distance. Reads where the field has no answer do
 * not count: work near a gap must not coarsen the answer elsewhere.
 */
constexpr std::size_t READS_PER_DOUBLING = 10000;
/** @brief The tolerance never doubles past this: the worst a reported distance can be off (m). */
constexpr double MAX_TOLERANCE = 0.004;
/**
 * @brief A triangle whose longest edge^2 exceeds this many times twice its area (an equilateral one: 1.15)
 * is a sliver, and is cut across that edge.
 */
constexpr double SLIVER_ASPECT = 3.0;
/** @brief A piece at most this many leaves across is split straight into leaf-sized pieces, not halved. */
constexpr double DIRECT_SPLIT_LEAVES = 4.0;

/** @brief A region of the mesh (a tree node, or a piece of a triangle) in the field's scaled frame. */
struct Region
{
  int node{ -1 };                    ///< Tree node, or -1 for a piece of a triangle
  std::array<Eigen::Vector3d, 3> v;  ///< A piece's corners
  Eigen::Vector3d centre;
  double radius{ 0 };  ///< Largest distance from the centre to any of its points
  Eigen::AlignedBox3d box;
  bool answered{ false };  ///< Whether the field answered at the centre
  double lower{ 0 };       ///< No point of the region is nearer than this
};

struct HeldContact
{
  double distance;
  double radius;
  Eigen::Vector3d point;  ///< Centre of the piece it came from, in the field's frame
};
}  // namespace

std::vector<std::array<int, 3>> triangulateFaces(const Eigen::VectorXi& faces)
{
  std::vector<std::array<int, 3>> triangles;
  for (Eigen::Index i = 0; i < faces.size();)
  {
    const int n = faces[i];
    if (n < 3 || i + n >= faces.size())
      throw std::invalid_argument("triangulateFaces: malformed face");
    for (int k = 1; k + 1 < n; ++k)
      triangles.push_back({ faces[i + 1], faces[i + 1 + k], faces[i + 2 + k] });
    i += n + 1;
  }
  return triangles;
}

SDFTriangleTree makeSDFTriangleTree(std::shared_ptr<const tesseract::common::VectorVector3d> vertices,
                                    std::vector<std::array<int, 3>> triangles)
{
  if (vertices == nullptr)
    throw std::invalid_argument("makeSDFTriangleTree: vertices must not be null");
  for (const auto& t : triangles)
    for (const int i : t)
      if (i < 0 || static_cast<std::size_t>(i) >= vertices->size())
        throw std::invalid_argument("makeSDFTriangleTree: triangle index out of range");

  SDFTriangleTree tree;
  tree.vertices = std::move(vertices);
  tree.triangles = std::move(triangles);
  const auto& v = *tree.vertices;
  const auto centroid = [&v](const std::array<int, 3>& t) {
    return ((v[static_cast<std::size_t>(t[0])] + v[static_cast<std::size_t>(t[1])] +
             v[static_cast<std::size_t>(t[2])]) /
            3.0)
        .eval();
  };

  // Median split along the longest axis of the triangles' centroids, down to a few triangles per leaf.
  const std::function<int(int, int)> build = [&](int first, int last) {
    const int index = static_cast<int>(tree.nodes.size());
    tree.nodes.emplace_back();
    Eigen::AlignedBox3d box;
    Eigen::AlignedBox3d centres;
    for (int i = first; i < last; ++i)
    {
      const auto& t = tree.triangles[static_cast<std::size_t>(i)];
      for (const int k : t)
        box.extend(v[static_cast<std::size_t>(k)]);
      centres.extend(centroid(t));
    }
    tree.nodes[static_cast<std::size_t>(index)].box = box;
    if (last - first <= 4)
    {
      tree.nodes[static_cast<std::size_t>(index)].first = first;
      tree.nodes[static_cast<std::size_t>(index)].count = last - first;
      return index;
    }
    Eigen::Index axis{ 0 };
    centres.sizes().maxCoeff(&axis);
    const int middle = first + ((last - first) / 2);
    std::nth_element(tree.triangles.begin() + first,
                     tree.triangles.begin() + middle,
                     tree.triangles.begin() + last,
                     [&](const std::array<int, 3>& x, const std::array<int, 3>& y) {
                       return centroid(x)[axis] < centroid(y)[axis];
                     });
    const int left = build(first, middle);
    const int right = build(middle, last);
    tree.nodes[static_cast<std::size_t>(index)].left = left;
    tree.nodes[static_cast<std::size_t>(index)].right = right;
    return index;
  };
  if (!tree.triangles.empty())
    build(0, static_cast<int>(tree.triangles.size()));
  return tree;
}

LazySDFTriangleTree::LazySDFTriangleTree(std::shared_ptr<const tesseract::geometry::PolygonMesh> mesh)
  : mesh_(std::move(mesh))
{
  if (mesh_ == nullptr)
    throw std::invalid_argument("LazySDFTriangleTree: the mesh is null");
}

const SDFTriangleTree& LazySDFTriangleTree::get() const
{
  std::call_once(built_, [this] {
    tree_ = std::make_unique<const SDFTriangleTree>(
        makeSDFTriangleTree(mesh_->getVertices(), triangulateFaces(*mesh_->getFaces())));
  });
  return *tree_;
}

std::shared_ptr<const LazySDFTriangleTree>
SDFTriangleTreeCache::get(const std::shared_ptr<const tesseract::geometry::PolygonMesh>& mesh)
{
  if (mesh == nullptr)
    throw std::invalid_argument("SDFTriangleTreeCache: the mesh is null");
  // Keyed on content: every mesh with the same vertices and faces shares one tree, whichever instance it is.
  const tesseract::geometry::ContentHash hash = mesh->getContentHash();
  static std::mutex mutex;
  static std::map<tesseract::geometry::ContentHash, std::weak_ptr<const LazySDFTriangleTree>> cache;
  const std::scoped_lock lock(mutex);
  std::weak_ptr<const LazySDFTriangleTree>& entry = cache[hash];
  std::shared_ptr<const LazySDFTriangleTree> tree = entry.lock();
  if (tree != nullptr)
    return tree;

  tree = std::make_shared<const LazySDFTriangleTree>(mesh);
  entry = tree;
  // Drop entries whose meshes are gone, so the map tracks the live meshes rather than every one seen.
  for (auto it = cache.begin(); it != cache.end();)
    it = it->second.expired() ? cache.erase(it) : std::next(it);
  return tree;
}

std::vector<ImplicitSDFContact> collideTrianglesSDF(const SDFTriangleTree& tree,
                                                    const Eigen::Isometry3d& mesh_pose,
                                                    const tesseract::geometry::SignedDistanceField& field,
                                                    const Eigen::Isometry3d& field_pose,
                                                    const ImplicitSDFCollisionConfig& config)
{
  if (config.max_contacts <= 0)
    throw std::invalid_argument("collideTrianglesSDF: max_contacts must be positive");
  if (!std::isfinite(config.contact_margin) || config.contact_margin < 0.0)
    throw std::invalid_argument("collideTrianglesSDF: contact_margin must be finite and nonnegative");
  if (!mesh_pose.matrix().allFinite() || !field_pose.matrix().allFinite())
    throw std::invalid_argument("collideTrianglesSDF: poses must be finite");
  const Eigen::Vector3d& scale = field.getScale();
  if (!scale.allFinite() || (scale.array() <= 0.0).any() || !scale.isApprox(Eigen::Vector3d::Constant(scale.x())))
    throw std::invalid_argument("collideTrianglesSDF: the field's scale must be uniform, finite and positive");
  if (tree.nodes.empty())
    return {};

  // Work in the field's frame, scaled: distances there are world distances.
  const double s = scale.x();
  const Eigen::AlignedBox3d domain(field.getDomain().min() * s, field.getDomain().max() * s);
  const Eigen::Vector3d voxel =
      field.getDomain().sizes().cwiseQuotient((field.getDimensions().array() - 1).cast<double>().max(1.0).matrix()) * s;
  const double base_leaf = std::min(MAX_LEAF_RADIUS, LEAF_VOXELS * voxel.minCoeff());
  // A piece whose centre the field cannot answer may still hold points it answers for, a contact among them.
  // Past a narrow band the field still bounds the distance, so such a piece is done at the tolerance once that
  // bound keeps it off the surface; beside a gap or at the domain's edge nothing bounds it, so it is split
  // down to half a voxel, the field's own resolution.
  const double unanswered_leaf = std::min(base_leaf, 0.5 * voxel.minCoeff());

  std::size_t answered_reads{ 0 };
  // The field's distance at q; where it has none, how near the surface may be (-inf: unknown).
  const auto read = [&](const Eigen::Vector3d& q, bool& answered) {
    answered = false;
    if (!domain.contains(q))
      return -std::numeric_limits<double>::infinity();
    const double d = field.getDistanceLowerBound(q / s, &answered) * s;
    if (answered)
      ++answered_reads;
    return d;
  };
  const auto may_answer = [&](const Eigen::AlignedBox3d& box) {
    return field.mayAnswerIn(Eigen::AlignedBox3d(box.min() / s, box.max() / s));
  };
  // The tolerance: the leaf size, doubling as answered reads pass each READS_PER_DOUBLING, up to MAX_TOLERANCE.
  const auto leaf = [&] {
    const int doublings = static_cast<int>(std::min<std::size_t>(answered_reads / READS_PER_DOUBLING, 30));
    return std::min(std::ldexp(base_leaf, doublings), std::max(base_leaf, MAX_TOLERANCE));
  };

  // The nearest contacts so far, each from a separate place. A region is worth searching only if it
  // could come within the margin, or, once there are enough contacts, nearer than the farthest of them
  // by more than the tolerance.
  const auto max_contacts = static_cast<std::size_t>(config.max_contacts);
  std::vector<HeldContact> held;
  const auto bound = [&] {
    if (held.size() < max_contacts)
      return config.contact_margin;
    double worst = -std::numeric_limits<double>::infinity();
    for (const auto& h : held)
      worst = std::max(worst, h.distance);
    // The base tolerance, not the grown one: growing it would let a region beat the held contacts by more.
    return std::min(worst - base_leaf, config.contact_margin);
  };
  const auto hold = [&](const HeldContact& contact) {
    // Overlapping pieces are the same place: keep the nearer.
    auto same = std::find_if(held.begin(), held.end(), [&contact](const HeldContact& h) {
      return (h.point - contact.point).norm() <= h.radius + contact.radius;
    });
    if (same == held.end() && held.size() >= max_contacts)
      same = std::max_element(
          held.begin(), held.end(), [](const HeldContact& x, const HeldContact& y) { return x.distance < y.distance; });
    if (same == held.end())
      held.push_back(contact);
    else if (contact.distance < same->distance)
      *same = contact;
  };

  // Where the centre has no answer the field may still bound it (past a narrow band: at least the clamp
  // away); a gap in the data bounds nothing. Either way the region is searched only where the field could
  // answer in it.
  const auto settle = [&](Region& r) { r.lower = read(r.centre, r.answered) - r.radius; };
  const Eigen::Isometry3d mesh_in_field = field_pose.inverse() * mesh_pose;
  const auto node_region = [&](int index) {
    const Eigen::AlignedBox3d& box = tree.nodes[static_cast<std::size_t>(index)].box;
    Region r;
    r.node = index;
    r.centre = mesh_in_field * box.center();
    const Eigen::Vector3d half = mesh_in_field.linear().cwiseAbs() * (box.sizes() / 2.0);
    r.box = Eigen::AlignedBox3d(r.centre - half, r.centre + half);
    r.radius = box.sizes().norm() / 2.0;
    if (r.box.intersects(domain))
      settle(r);
    else
      r.lower = std::numeric_limits<double>::infinity();
    return r;
  };
  const auto piece_region = [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c) {
    Region r;
    r.v = { a, b, c };
    r.centre = (a + b + c) / 3.0;
    r.radius = std::sqrt(
        std::max({ (a - r.centre).squaredNorm(), (b - r.centre).squaredNorm(), (c - r.centre).squaredNorm() }));
    r.box = Eigen::AlignedBox3d(a);
    r.box.extend(b).extend(c);
    if (r.box.intersects(domain))
      settle(r);
    else
      r.lower = std::numeric_limits<double>::infinity();
    return r;
  };
  const auto worth = [&](const Region& r, double current_bound) {
    return r.lower <= current_bound && (r.answered || may_answer(r.box));
  };

  std::vector<Region> stack;
  std::vector<Region> children;
  {
    Region root = node_region(0);
    if (worth(root, bound()))
      stack.push_back(std::move(root));
  }
  while (!stack.empty() && (!config.stop_at_first_contact || held.empty()))
  {
    const Region r = std::move(stack.back());
    stack.pop_back();
    if (r.lower > bound())
      continue;

    children.clear();
    if (r.node >= 0)
    {
      const SDFTriangleTree::Node& node = tree.nodes[static_cast<std::size_t>(r.node)];
      if (node.count == 0)
      {
        children.push_back(node_region(node.left));
        children.push_back(node_region(node.right));
      }
      else
      {
        for (int i = node.first; i < node.first + node.count; ++i)
        {
          const auto& t = tree.triangles[static_cast<std::size_t>(i)];
          const auto& v = *tree.vertices;
          children.push_back(piece_region(mesh_in_field * v[static_cast<std::size_t>(t[0])],
                                          mesh_in_field * v[static_cast<std::size_t>(t[1])],
                                          mesh_in_field * v[static_cast<std::size_t>(t[2])]));
        }
      }
    }
    else if (r.answered && r.radius <= leaf())
    {
      hold({ r.lower, r.radius, r.centre });
      continue;
    }
    else if (!r.answered && ((r.radius <= leaf() && r.lower > 0.0) || r.radius <= unanswered_leaf))
    {
      // Past the band and off the surface, the field places nothing here within the tolerance; within half
      // a voxel of where it has no data, no read here can place it.
      continue;
    }
    else
    {
      // Halve while large; then split straight into pieces of the leaf size, which halving overshoots.
      const double size = leaf();
      const Eigen::Vector3d& a = r.v[0];
      const Eigen::Vector3d& b = r.v[1];
      const Eigen::Vector3d& c = r.v[2];
      // A sliver (a faceted cylinder's long, thin triangles) is cut across its longest edge: splitting it
      // into four copies of itself would keep it a sliver, and cost reads in its length^2, not its area.
      const std::array<double, 3> edge{ (b - a).squaredNorm(), (c - b).squaredNorm(), (a - c).squaredNorm() };
      const auto longest = static_cast<std::size_t>(std::max_element(edge.begin(), edge.end()) - edge.begin());
      const double twice_area = (b - a).cross(c - a).norm();
      if (edge[longest] > SLIVER_ASPECT * twice_area)
      {
        const Eigen::Vector3d& p = r.v[longest];
        const Eigen::Vector3d& q = r.v[(longest + 1) % 3];
        const Eigen::Vector3d& o = r.v[(longest + 2) % 3];
        const Eigen::Vector3d mid = (p + q) / 2.0;
        children.push_back(piece_region(p, mid, o));
        children.push_back(piece_region(mid, q, o));
      }
      else
      {
        const int n =
            (r.radius > DIRECT_SPLIT_LEAVES * size) ? 2 : std::max(2, static_cast<int>(std::ceil(r.radius / size)));
        const auto at = [&, n](int i, int j) {
          return (a + ((b - a) * (static_cast<double>(i) / n)) + ((c - a) * (static_cast<double>(j) / n))).eval();
        };
        for (int i = 0; i < n; ++i)
          for (int j = 0; i + j < n; ++j)
          {
            children.push_back(piece_region(at(i, j), at(i + 1, j), at(i, j + 1)));
            if (i + j < n - 1)
              children.push_back(piece_region(at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)));
          }
      }
    }

    const double current_bound = bound();
    children.erase(std::remove_if(children.begin(),
                                  children.end(),
                                  [&](const Region& child) { return !worth(child, current_bound); }),
                   children.end());
    // Nearest last, so it is searched first.
    std::sort(children.begin(), children.end(), [](const Region& x, const Region& y) { return x.lower > y.lower; });
    for (auto& child : children)
      stack.push_back(std::move(child));
  }

  std::sort(
      held.begin(), held.end(), [](const HeldContact& x, const HeldContact& y) { return x.distance < y.distance; });
  std::vector<ImplicitSDFContact> contacts;
  contacts.reserve(held.size());
  for (const auto& h : held)
  {
    // The direction is read only for the contacts kept.
    Eigen::Vector3d gradient = field.getGradient(h.point / s);
    if (gradient.squaredNorm() > 0.0)
      gradient.normalize();
    const Eigen::Vector3d outward = field_pose.linear() * gradient;  // from the field toward the mesh
    ImplicitSDFContact contact;
    contact.distance = h.distance;
    contact.normal = -outward;
    contact.nearest_points[0] = field_pose * h.point;
    contact.nearest_points[1] = contact.nearest_points[0] - (outward * h.distance);
    contact.point = contact.nearest_points[0];
    contacts.push_back(contact);
  }
  return contacts;
}

}  // namespace tesseract::collision
