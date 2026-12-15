#include <benchmark/benchmark.h>

#include <tesseract/common/resource_locator.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/state_solver/kdl/kdl_state_solver.h>
#include <tesseract/urdf/urdf_parser.h>

#include <cstdint>
#include <memory>
#include <vector>

using tesseract::scene_graph::KDLStateSolver;
using tesseract::scene_graph::SceneGraph;

// Concurrent jacobians: one KDLStateSolver shared by every benchmark thread, against one solver
// per thread. Each thread gets its own KDL jacobian solver either way (KDL memoises joint poses);
// the difference is only how a thread finds it. With equal per-thread throughput the two scale
// alike; a lookup that serializes threads shows as the shared case falling behind.

namespace
{
const SceneGraph& sceneGraph()
{
  static const std::unique_ptr<SceneGraph> scene_graph = [] {
    const tesseract::common::GeneralResourceLocator locator;
    const std::string path =
        locator.locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath();
    return tesseract::urdf::parseURDFFile(path, locator);
  }();
  return *scene_graph;
}

const KDLStateSolver& sharedSolver()
{
  static const KDLStateSolver solver(sceneGraph());
  return solver;
}

// rad: a configuration away from the arm's singularities, so every jacobian is full rank.
Eigen::VectorXd configuration(Eigen::Index dof)
{
  Eigen::VectorXd q(dof);
  for (Eigen::Index j = 0; j < dof; ++j)
    q[j] = 0.3 + 0.1 * static_cast<double>(j);
  return q;
}

void jacobianLoop(benchmark::State& state, const KDLStateSolver& solver)
{
  const std::vector<tesseract::common::JointId> joint_ids = solver.getActiveJointIds();
  const tesseract::common::LinkId link_id("tool0");
  const Eigen::VectorXd q = configuration(static_cast<Eigen::Index>(joint_ids.size()));
  for (auto _ : state)  // NOLINT
    benchmark::DoNotOptimize(solver.getJacobian(joint_ids, q, link_id));
  state.SetItemsProcessed(static_cast<int64_t>(state.iterations()));
}
}  // namespace

// Every thread asks the same state solver.
static void BM_KDLJacobianSharedStateSolver(benchmark::State& state) { jacobianLoop(state, sharedSolver()); }

// Every thread asks its own state solver: the ceiling a shared solver can reach.
static void BM_KDLJacobianStateSolverPerThread(benchmark::State& state)
{
  const KDLStateSolver solver(sceneGraph());
  jacobianLoop(state, solver);
}

BENCHMARK(BM_KDLJacobianSharedStateSolver)->ThreadRange(1, 8)->UseRealTime();
BENCHMARK(BM_KDLJacobianStateSolverPerThread)->ThreadRange(1, 8)->UseRealTime();

BENCHMARK_MAIN();
