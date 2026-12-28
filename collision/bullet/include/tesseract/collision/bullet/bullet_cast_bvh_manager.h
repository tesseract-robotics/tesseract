/**
 * @file bullet_cast_bvh_manager.h
 * @brief Tesseract ROS Bullet cast(continuous) BVH collision manager.
 *
 * @author Levi Armstrong
 * @date Dec 18, 2017
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (BSD-2-Clause)
 * @par
 * All rights reserved.
 * @par
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * @par
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above
 *    copyright notice, this list of conditions and the following
 *    disclaimer in the documentation and/or other materials provided
 *    with the distribution.
 * @par
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef TESSERACT_COLLISION_BULLET_CAST_BVH_MANAGERS_H
#define TESSERACT_COLLISION_BULLET_CAST_BVH_MANAGERS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <unordered_set>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/bullet/tesseract_collision_configuration.h>

namespace tesseract::collision
{
/** @brief A BVH implementation of a tesseract contact manager */
class BulletCastBVHManager : public ContinuousContactManager
{
public:
  using Ptr = std::shared_ptr<BulletCastBVHManager>;
  using ConstPtr = std::shared_ptr<const BulletCastBVHManager>;
  using UPtr = std::unique_ptr<BulletCastBVHManager>;
  using ConstUPtr = std::unique_ptr<const BulletCastBVHManager>;

  BulletCastBVHManager(std::string name = "BulletCastBVHManager",
                       TesseractCollisionConfigurationInfo config_info = TesseractCollisionConfigurationInfo());
  ~BulletCastBVHManager() override;
  BulletCastBVHManager(const BulletCastBVHManager&) = delete;
  BulletCastBVHManager& operator=(const BulletCastBVHManager&) = delete;
  BulletCastBVHManager(BulletCastBVHManager&&) = delete;
  BulletCastBVHManager& operator=(BulletCastBVHManager&&) = delete;

  // Bring base class overloads into scope (prevents name hiding by the derived overrides)
  using ContinuousContactManager::addCollisionObject;
  using ContinuousContactManager::disableCollisionObject;
  using ContinuousContactManager::enableCollisionObject;
  using ContinuousContactManager::getCollisionObjectGeometries;
  using ContinuousContactManager::getCollisionObjectGeometriesTransforms;
  using ContinuousContactManager::hasCollisionObject;
  using ContinuousContactManager::isCollisionObjectEnabled;
  using ContinuousContactManager::removeCollisionObject;
  using ContinuousContactManager::setActiveCollisionObjects;
  using ContinuousContactManager::setCollisionObjectsEnabled;
  using ContinuousContactManager::setCollisionObjectsTransform;

  std::string getName() const override final;

  ContinuousContactManager::UPtr clone() const override final;

  bool addCollisionObject(const tesseract::common::LinkId& id,
                          const int& mask_id,
                          const CollisionShapesConst& shapes,
                          const tesseract::common::VectorIsometry3d& shape_poses,
                          bool enabled = true) override final;

  const CollisionShapesConst& getCollisionObjectGeometries(const tesseract::common::LinkId& id) const override final;

  const tesseract::common::VectorIsometry3d&
  getCollisionObjectGeometriesTransforms(const tesseract::common::LinkId& id) const override final;

  bool hasCollisionObject(const tesseract::common::LinkId& id) const override final;

  bool removeCollisionObject(const tesseract::common::LinkId& id) override final;

  bool removeCollisionObjects(const std::vector<tesseract::common::LinkId>& ids) override final;

  bool enableCollisionObject(const tesseract::common::LinkId& id) override final;

  bool disableCollisionObject(const tesseract::common::LinkId& id) override final;

  bool isCollisionObjectEnabled(const tesseract::common::LinkId& id) const override final;

  bool setCollisionObjectsEnabled(const std::unordered_map<tesseract::common::LinkId, bool>& enabled) override final;

  void setCollisionObjectsTransform(const tesseract::common::LinkId& id, const Eigen::Isometry3d& pose) override final;

  Eigen::Isometry3d getCollisionObjectsTransform(const tesseract::common::LinkId& id) const override final;

  void setCollisionObjectsTransform(const tesseract::common::LinkIdTransformMap& transforms) override final;

  void setCollisionObjectsTransform(const tesseract::common::LinkId& id,
                                    const Eigen::Isometry3d& pose1,
                                    const Eigen::Isometry3d& pose2) override final;

  void setCollisionObjectsTransform(const tesseract::common::LinkIdTransformMap& pose1,
                                    const tesseract::common::LinkIdTransformMap& pose2) override final;

  const std::vector<tesseract::common::LinkId>& getCollisionObjects() const override final;

  void setActiveCollisionObjects(const std::unordered_set<tesseract::common::LinkId>& ids) override final;

  const std::unordered_set<tesseract::common::LinkId>& getActiveCollisionObjects() const override final;

  void setCollisionMarginData(CollisionMarginData collision_margin_data) override final;

  const CollisionMarginData& getCollisionMarginData() const override final;

  void setCollisionMarginPairData(
      const CollisionMarginPairData& pair_margin_data,
      CollisionMarginPairOverrideType override_type = CollisionMarginPairOverrideType::REPLACE) override final;

  void setDefaultCollisionMargin(double default_collision_margin) override final;

  void incrementCollisionMargin(double increment) override final;

  void setCollisionMarginPair(const tesseract::common::LinkId& id1,
                              const tesseract::common::LinkId& id2,
                              double collision_margin) override final;

  void setContactAllowedValidator(
      std::shared_ptr<const tesseract::common::ContactAllowedValidator> validator) override final;

  std::shared_ptr<const tesseract::common::ContactAllowedValidator> getContactAllowedValidator() const override final;

  void contactTest(ContactResultMap& collisions, const ContactRequest& request) override final;

  /**
   * @brief A a bullet collision object to the manager
   * @param cow The tesseract bullet collision object
   */
  void addCollisionObject(const bullet_internal::COW::Ptr& cow);

private:
  /** @brief Unregister geometry, retaining its ID and wrapper for callers borrowing them during replacement. */
  bullet_internal::Link2Cow::node_type extractCollisionObject(const tesseract::common::LinkId& id);

  std::string name_;
  /** @brief A list of the active collision objects */
  std::unordered_set<tesseract::common::LinkId> active_;
  /** @brief A list of the collision objects */
  std::vector<tesseract::common::LinkId> collision_objects_;
  /** @brief The bullet collision dispatcher used for getting object to object collison algorithm */
  std::unique_ptr<btCollisionDispatcher> dispatcher_;
  /** @brief The bullet collision dispatcher configuration information */
  btDispatcherInfo dispatch_info_;
  /** @brief The bullet collision configuration information */
  TesseractCollisionConfigurationInfo config_info_;
  /** @brief The bullet collision configuration */
  TesseractCollisionConfiguration coll_config_;
  /** @brief The bullet broadphase interface */
  std::unique_ptr<btBroadphaseInterface> broadphase_;
  /** @brief A map of collision objects being managed */
  bullet_internal::Link2Cow link2cow_;
  /** @brief A map of cast collision objects being managed. */
  bullet_internal::Link2Cow link2castcow_;

  /**
   * @brief This is used when contactTest is called. It is also added as a user point to the collsion objects
   * so it can be used to exit collision checking for compound shapes.
   */
  ContactTestData contact_test_data_;

  /** @brief Filter collision objects before broadphase check */
  bullet_internal::TesseractOverlapFilterCallback broadphase_overlap_cb_;

  /** @brief This function will update internal data when margin data has changed */
  void onCollisionMarginDataChanged();
};
}  // namespace tesseract::collision

#endif  // TESSERACT_COLLISION_BULLET_CAST_BVH_MANAGERS_H
