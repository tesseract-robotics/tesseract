#ifndef TESSERACT_COLLISION_COLLISION_STATE_HISTORY_UNIT_HPP
#define TESSERACT_COLLISION_COLLISION_STATE_HISTORY_UNIT_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <cstdint>
#include <map>
#include <random>
#include <string>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/common.h>
#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/geometry/geometries.h>

namespace tesseract::collision::test_suite
{
/// The order of ContactResult::link_ids when one state is checked twice, with other states checked in between.
enum class ReportedLinkOrder : std::uint8_t
{
  FIXED,       // A pair's links come in the same order each time.
  BROAD_PHASE  // In the order of the broad phase, which depends on the states checked before.
};

/// How far a contact may move when one state is checked twice, with other states checked in between. The tolerances are
/// zero, so the same bits, unless a backend keeps solver state of a pair from one check to the next.
struct StateHistoryExpectation
{
  ReportedLinkOrder link_order{ ReportedLinkOrder::FIXED };
  double distance_tolerance{ 0 };       // [m]
  double normal_tolerance{ 0 };         // [-] Per component.
  double nearest_point_tolerance{ 0 };  // [m] Per coordinate.
};

namespace detail
{
constexpr int STATE_HISTORY_NUM_LINKS = 8;
constexpr int STATE_HISTORY_NUM_STATES = 200;
constexpr unsigned STATE_HISTORY_SEED = 1;
constexpr double STATE_HISTORY_WORKSPACE = 1.0;  // [m] Half edge of the cube the links move in.

using StateHistoryAnswer = std::map<tesseract::common::LinkIdPair, ContactResult>;

inline std::vector<tesseract::common::LinkId> stateHistoryLinks()
{
  std::vector<tesseract::common::LinkId> ids;
  ids.reserve(STATE_HISTORY_NUM_LINKS);
  for (int i = 0; i < STATE_HISTORY_NUM_LINKS; ++i)
    ids.emplace_back("link_" + std::to_string(i));
  return ids;
}

inline void addStateHistoryLinks(DiscreteContactManager& checker)
{
  const auto ids = stateHistoryLinks();
  for (std::size_t i = 0; i < ids.size(); ++i)
  {
    CollisionShapePtr shape;
    if (i % 2 == 0)
      shape = std::make_shared<tesseract::geometry::Cylinder>(0.15, 0.4);
    else
      shape = std::make_shared<tesseract::geometry::Box>(0.2, 0.3, 0.4);
    ASSERT_TRUE(checker.addCollisionObject(ids[i], 0, { shape }, { Eigen::Isometry3d::Identity() }));
  }
}

inline std::vector<tesseract::common::LinkIdTransformMap> randomStateHistory()
{
  std::mt19937 rng(STATE_HISTORY_SEED);
  std::uniform_real_distribution<double> position(-STATE_HISTORY_WORKSPACE, STATE_HISTORY_WORKSPACE);
  std::normal_distribution<double> quaternion;
  std::vector<tesseract::common::LinkIdTransformMap> states(STATE_HISTORY_NUM_STATES);
  for (auto& state : states)
  {
    for (const auto& id : stateHistoryLinks())
    {
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      for (int axis = 0; axis < 3; ++axis)
        pose.translation()[axis] = position(rng);
      Eigen::Vector4d coeffs;
      for (int k = 0; k < 4; ++k)
        coeffs[k] = quaternion(rng);
      pose.linear() = Eigen::Quaterniond(coeffs).normalized().toRotationMatrix();
      state[id] = pose;
    }
  }
  return states;
}

/// The closest contact of every pair. Links that come in the order of the broad phase are put in the order of the pair.
inline StateHistoryAnswer checkState(DiscreteContactManager& checker,
                                     const tesseract::common::LinkIdTransformMap& state,
                                     ReportedLinkOrder link_order)
{
  checker.setCollisionObjectsTransform(state);
  ContactResultMap contacts;
  checker.contactTest(contacts, ContactRequest(ContactTestType::CLOSEST));
  StateHistoryAnswer answer;
  for (const auto& [pair, results] : contacts)
  {
    if (results.empty())
      continue;
    ContactResult contact = results.front();
    if (link_order == ReportedLinkOrder::BROAD_PHASE && contact.link_ids[0] != pair.first())
    {
      std::swap(contact.link_ids[0], contact.link_ids[1]);
      std::swap(contact.nearest_points[0], contact.nearest_points[1]);
      contact.normal = -contact.normal;
    }
    answer.emplace(pair, contact);
  }
  return answer;
}
}  // namespace detail

/// Check the same states forwards and backwards at `margin`: one state has one answer, whatever was checked before it.
inline void runStateHistoryTest(DiscreteContactManager& checker,
                                double margin,
                                const StateHistoryExpectation& expectation)
{
  detail::addStateHistoryLinks(checker);
  checker.setActiveCollisionObjects(detail::stateHistoryLinks());
  checker.setDefaultCollisionMargin(margin);

  const auto states = detail::randomStateHistory();
  std::vector<detail::StateHistoryAnswer> forwards;
  forwards.reserve(states.size());
  for (const auto& state : states)
    forwards.push_back(detail::checkState(checker, state, expectation.link_order));

  std::size_t compared = 0;
  for (std::size_t i = states.size(); i-- > 0;)
  {
    const auto backwards = detail::checkState(checker, states[i], expectation.link_order);
    EXPECT_EQ(backwards.size(), forwards[i].size()) << "state " << i;
    for (const auto& [pair, contact] : backwards)
    {
      const auto it = forwards[i].find(pair);
      if (it == forwards[i].end())
      {
        ADD_FAILURE() << "state " << i << ": " << pair.first().name() << ", " << pair.second().name();
        continue;
      }
      const ContactResult& other = it->second;
      ++compared;
      EXPECT_EQ(contact.link_ids[0], other.link_ids[0]);
      EXPECT_EQ(contact.link_ids[1], other.link_ids[1]);
      EXPECT_NEAR(contact.distance, other.distance, expectation.distance_tolerance);
      for (int axis = 0; axis < 3; ++axis)
      {
        EXPECT_NEAR(contact.normal[axis], other.normal[axis], expectation.normal_tolerance);
        for (std::size_t k = 0; k < 2; ++k)
          EXPECT_NEAR(
              contact.nearest_points[k][axis], other.nearest_points[k][axis], expectation.nearest_point_tolerance);
      }
    }
  }
  EXPECT_GT(compared, 0U);
}
}  // namespace tesseract::collision::test_suite
#endif  // TESSERACT_COLLISION_COLLISION_STATE_HISTORY_UNIT_HPP
