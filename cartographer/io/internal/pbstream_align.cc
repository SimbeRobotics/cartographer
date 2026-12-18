/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_align.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "Eigen/Geometry"
#include "absl/memory/memory.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/str_join.h"
#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/math.h"
#include "cartographer/io/file_writer.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/id.h"
#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/fast_correlative_scan_matcher_2d.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/mapping/pose_graph.h"
#include "cartographer/mapping/proto/serialization.pb.h"
#include "cartographer/transform/transform.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

// Align configuration.
DEFINE_string(align_configuration_directory, "",
              "Directory searched first for -align_configuration_basename "
              "and the files it includes.");
DEFINE_string(align_configuration_basename, "",
              "Lua file returning cartographer_ros style node options; its "
              "'map_builder' table gives the pose graph options (optimization "
              "weights, constraint builder scan matchers, loop closure "
              "weights). Without it, the stock map_builder.lua is used.");

// Round 1 sampling and matching. Score and edge tests apply to both rounds.
DEFINE_int32(align_node_stride, 10, "Match every n-th patch node.");
DEFINE_int32(align_submaps_per_node, 2,
             "Match each sampled node against at most this many base "
             "submaps, those with the most of its points on known cells.");
DEFINE_double(align_min_overlap, 0.5,
              "Fraction of a node's points that must fall on known cells of "
              "a base submap for the pair to be matched.");
DEFINE_double(align_linear_search_window, 2.0,
              "Fast correlative search window around the input pose, m.");
DEFINE_double(align_angular_search_window, 5.,
              "Fast correlative search window around the input pose, deg.");
DEFINE_double(align_min_score, 0.45,
              "Matches with a fast correlative score at or below this are not "
              "added as constraints.");
DEFINE_bool(align_keep_window_edge, false,
            "Keep matches whose fast correlative optimum lies on the edge of "
            "the search window, where the true optimum may lie outside.");

// Round 2 rematch around optimized poses.
DEFINE_double(
    align_rematch_linear_search_window, 0.5,
    "If positive (default), a second round: the nodes are matched again with "
    "this window (m) around their poses optimized with the first "
    "round's matches, and only the second round's matches are used "
    "to optimize the patch from its input poses.");
DEFINE_double(align_rematch_angular_search_window, 2.,
              "Angular window of the second round, deg.");

// Constraints and threading.
DEFINE_bool(align_add_constraints, true,
            "With false, the patch is optimized without the matches, as a "
            "control.");
DEFINE_int32(align_num_threads, 8, "Threads used for scan matching.");

// Align outputs.
DEFINE_string(align_constraints_csv, "",
              "Writes one row per matched node/submap pair (requires -debug).");
DEFINE_string(align_summary, "", "Writes a 'key=value' summary.");

namespace cartographer {
namespace io {
namespace {

using Clock = std::chrono::steady_clock;

double SecondsSince(const Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

mapping::proto::MapBuilderOptions LoadMapBuilderOptions() {
  if (FLAGS_align_configuration_basename.empty()) {
    const std::string code = R"text(
      include "map_builder.lua"
      MAP_BUILDER.use_trajectory_builder_2d = true
      return MAP_BUILDER)text";
    common::LuaParameterDictionary parameter_dictionary(
        code, absl::make_unique<common::ConfigurationFileResolver>(
                  std::vector<std::string>{}));
    return mapping::CreateMapBuilderOptions(&parameter_dictionary);
  }
  auto file_resolver = absl::make_unique<common::ConfigurationFileResolver>(
      std::vector<std::string>{FLAGS_align_configuration_directory});
  const std::string code =
      file_resolver->GetFileContentOrDie(FLAGS_align_configuration_basename);
  auto parameter_dictionary = common::LuaParameterDictionary::NonReferenceCounted(
      code, std::move(file_resolver));
  return mapping::CreateMapBuilderOptions(
      parameter_dictionary->GetDictionary("map_builder").get());
}

// Gravity-aligned 2D pose of a node, as the 2D pose graph optimizes it.
transform::Rigid2d NodePose2D(const transform::Rigid3d& global_pose,
                              const Eigen::Quaterniond& gravity_alignment) {
  return transform::Project2D(
      global_pose *
      transform::Rigid3d::Rotation(gravity_alignment.inverse()));
}

bool BitIdentical(const transform::Rigid3d& a, const transform::Rigid3d& b) {
  return a.translation() == b.translation() &&
         a.rotation().coeffs() == b.rotation().coeffs();
}

double Quantile(std::vector<double> values, const double q) {
  if (values.empty()) return std::nan("");
  std::sort(values.begin(), values.end());
  return values[std::min(values.size() - 1,
                         static_cast<size_t>(q * (values.size() - 1) + 0.5))];
}

struct TargetSubmap {
  mapping::SubmapId id{0, 0};
  std::shared_ptr<const mapping::Submap2D> submap;
  transform::Rigid2d global_pose;
  transform::Rigid2d local_pose;
  // Submap local map frame (the grid's frame) from the map frame.
  transform::Rigid2d local_from_global;
  // Map frame bounding box of the known cells.
  Eigen::AlignedBox2d global_box;
};

struct SampledNode {
  mapping::NodeId id;
  std::shared_ptr<const mapping::TrajectoryNode::Data> data;
  // Gravity-aligned 2D poses: as loaded, and where matching starts.
  transform::Rigid2d input_pose;
  transform::Rigid2d global_pose;
};

struct Pair {
  int node;
  int target;
  double overlap;
  bool matched = false;
  float score = 0.f;
  // Node in the submap local map frame: input, fast correlative, Ceres.
  transform::Rigid2d initial;
  transform::Rigid2d fast;
  transform::Rigid2d refined;
  bool at_window_edge = false;
  bool kept = false;
};

double Overlap(const TargetSubmap& target, const SampledNode& node) {
  const mapping::Grid2D& grid = *target.submap->grid();
  const transform::Rigid2f local_from_node =
      (target.local_from_global * node.global_pose).cast<float>();
  const sensor::PointCloud& points =
      node.data->filtered_gravity_aligned_point_cloud;
  if (points.empty()) return 0.;
  int num_known = 0;
  for (const sensor::RangefinderPoint& point : points) {
    if (grid.IsKnown(grid.limits().GetCellIndex(
            local_from_node * Eigen::Vector2f(point.position.head<2>())))) {
      ++num_known;
    }
  }
  return static_cast<double>(num_known) / points.size();
}

Eigen::AlignedBox2d KnownBox(const mapping::Grid2D& grid,
                             const transform::Rigid2d& global_from_local) {
  Eigen::Array2i offset;
  mapping::CellLimits cell_limits;
  grid.ComputeCroppedLimits(&offset, &cell_limits);
  Eigen::AlignedBox2d box;
  if (cell_limits.num_x_cells == 0 || cell_limits.num_y_cells == 0) return box;
  for (const Eigen::Array2i& corner :
       {Eigen::Array2i(0, 0), Eigen::Array2i(cell_limits.num_x_cells - 1, 0),
        Eigen::Array2i(0, cell_limits.num_y_cells - 1),
        Eigen::Array2i(cell_limits.num_x_cells - 1,
                       cell_limits.num_y_cells - 1)}) {
    box.extend(global_from_local *
               grid.limits().GetCellCenter(offset + corner).cast<double>());
  }
  return box;
}

// Translation and absolute angle of 'constraint^-1 * submap^-1 * node'.
std::pair<double, double> Residual(const transform::Rigid2d& submap_pose,
                                   const transform::Rigid2d& node_pose,
                                   const transform::Rigid2d& constraint) {
  const transform::Rigid2d error =
      constraint.inverse() * (submap_pose.inverse() * node_pose);
  return {error.translation().norm(), std::abs(error.normalized_angle())};
}

void MatchPairs(const std::vector<TargetSubmap>& targets,
                const std::vector<SampledNode>& nodes,
                const mapping::proto::MapBuilderOptions& options,
                const double linear_search_window,
                const double angular_search_window_deg,
                std::vector<Pair>* pairs) {
  const auto& constraint_builder_options =
      options.pose_graph_options().constraint_builder_options();
  mapping::scan_matching::proto::FastCorrelativeScanMatcherOptions2D
      fast_options =
          constraint_builder_options.fast_correlative_scan_matcher_options();
  fast_options.set_linear_search_window(linear_search_window);
  fast_options.set_angular_search_window(
      common::DegToRad(angular_search_window_deg));
  const auto& ceres_options =
      constraint_builder_options.ceres_scan_matcher_options();

  std::map<int, std::vector<int>> pairs_per_target;
  for (size_t i = 0; i < pairs->size(); ++i) {
    pairs_per_target[(*pairs)[i].target].push_back(i);
  }
  const std::vector<std::pair<int, std::vector<int>>> work(
      pairs_per_target.begin(), pairs_per_target.end());
  std::atomic<size_t> next{0};
  auto worker = [&]() {
    const mapping::scan_matching::CeresScanMatcher2D ceres_matcher(
        ceres_options);
    for (size_t w = next++; w < work.size(); w = next++) {
      const TargetSubmap& target = targets[work[w].first];
      const mapping::Grid2D& grid = *target.submap->grid();
      const mapping::scan_matching::FastCorrelativeScanMatcher2D fast_matcher(
          grid, fast_options);
      for (const int i : work[w].second) {
        Pair& pair = (*pairs)[i];
        const SampledNode& node = nodes[pair.node];
        const sensor::PointCloud& points =
            node.data->filtered_gravity_aligned_point_cloud;
        pair.initial = target.local_from_global * node.global_pose;
        pair.matched = fast_matcher.Match(pair.initial, points, 0.f,
                                          &pair.score, &pair.fast);
        if (!pair.matched) continue;
        ceres::Solver::Summary unused_summary;
        ceres_matcher.Match(pair.fast.translation(), pair.fast, points, grid,
                            &pair.refined, &unused_summary);
        const Eigen::Vector2d shift =
            pair.fast.translation() - pair.initial.translation();
        const double edge =
            linear_search_window - 1.5 * grid.limits().resolution();
        pair.at_window_edge =
            std::abs(shift.x()) >= edge || std::abs(shift.y()) >= edge ||
            std::abs(common::NormalizeAngleDifference(
                pair.fast.rotation().angle() -
                pair.initial.rotation().angle())) >=
                0.98 * common::DegToRad(angular_search_window_deg);
      }
    }
  };
  std::vector<std::thread> threads;
  for (int i = 0; i < std::max(1, FLAGS_align_num_threads); ++i) {
    threads.emplace_back(worker);
  }
  for (std::thread& thread : threads) thread.join();
}

// A base loaded frozen and a patch loaded unfrozen into one pose graph.
struct Session {
  std::unique_ptr<mapping::MapBuilder> map_builder;
  mapping::PoseGraph* pose_graph = nullptr;
  std::set<int> base_trajectory_ids;
  int patch_trajectory_id = -1;
  int input_trajectory_id = -1;
  double load_base_seconds = 0.;
  double load_patch_seconds = 0.;
};

Session Load(const mapping::proto::MapBuilderOptions& options,
             const std::string& base_filename,
             const std::string& patch_filename) {
  Session session;
  session.map_builder = absl::make_unique<mapping::MapBuilder>(options);
  session.pose_graph =
      dynamic_cast<mapping::PoseGraph*>(session.map_builder->pose_graph());
  CHECK(session.pose_graph != nullptr);
  auto start = Clock::now();
  {
    ProtoStreamReader reader(base_filename);
    for (const auto& entry : session.map_builder->LoadState(
             &reader, /*load_frozen_state=*/true)) {
      session.base_trajectory_ids.insert(entry.second);
    }
  }
  session.load_base_seconds = SecondsSince(start);
  start = Clock::now();
  {
    ProtoStreamReader reader(patch_filename);
    const std::map<int, int> remapping =
        session.map_builder->LoadState(&reader, /*load_frozen_state=*/false);
    CHECK_EQ(remapping.size(), 1) << "Expected one trajectory in the patch.";
    session.input_trajectory_id = remapping.begin()->first;
    session.patch_trajectory_id = remapping.begin()->second;
  }
  session.load_patch_seconds = SecondsSince(start);
  LOG(INFO) << "Loaded base trajectories "
            << absl::StrJoin(session.base_trajectory_ids, ",") << " frozen ("
            << session.load_base_seconds << " s) and patch trajectory "
            << session.patch_trajectory_id << " unfrozen ("
            << session.load_patch_seconds << " s).";
  return session;
}

// The base submaps of 'session'. They point into its pose graph (value
// conversion tables), so they must not outlive it.
std::vector<TargetSubmap> BaseTargets(const Session& session) {
  std::vector<TargetSubmap> targets;
  for (const auto& submap_id_data : session.pose_graph->GetAllSubmapData()) {
    if (session.base_trajectory_ids.count(submap_id_data.id.trajectory_id) ==
        0) {
      continue;
    }
    TargetSubmap target;
    target.id = submap_id_data.id;
    target.submap = std::dynamic_pointer_cast<const mapping::Submap2D>(
        submap_id_data.data.submap);
    CHECK(target.submap != nullptr);
    target.global_pose = transform::Project2D(submap_id_data.data.pose);
    target.local_pose = transform::Project2D(target.submap->local_pose());
    target.local_from_global = target.local_pose * target.global_pose.inverse();
    target.global_box = KnownBox(*target.submap->grid(),
                                 target.local_from_global.inverse());
    if (!target.global_box.isEmpty()) targets.push_back(target);
  }
  return targets;
}

// One round of matching: pairs of sampled nodes and the base submaps
// covering most of their points, matched around 'SampledNode::global_pose'.
struct Round {
  std::vector<Pair> pairs;
  std::vector<mapping::PoseGraphInterface::Constraint> constraints;
  std::vector<double> scores;
  std::set<int> constrained_nodes;
  int num_nodes_without_submap = 0;
  int num_matched = 0;
  int num_at_window_edge = 0;
  int num_above_min_score_at_window_edge = 0;
  double match_seconds = 0.;
};

Round MatchRound(const std::vector<TargetSubmap>& targets,
                 const std::vector<SampledNode>& nodes,
                 const mapping::proto::MapBuilderOptions& options,
                 const double linear_search_window,
                 const double angular_search_window_deg) {
  const auto& constraint_builder_options =
      options.pose_graph_options().constraint_builder_options();
  const auto start = Clock::now();
  constexpr double kBoxMargin = 15.;
  Round round;
  for (size_t n = 0; n < nodes.size(); ++n) {
    std::vector<std::pair<double, int>> candidates;
    for (size_t t = 0; t < targets.size(); ++t) {
      Eigen::AlignedBox2d box = targets[t].global_box;
      box.min().array() -= kBoxMargin;
      box.max().array() += kBoxMargin;
      if (!box.contains(nodes[n].global_pose.translation())) continue;
      const double overlap = Overlap(targets[t], nodes[n]);
      if (overlap >= FLAGS_align_min_overlap) {
        candidates.emplace_back(overlap, t);
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const std::pair<double, int>& a,
                 const std::pair<double, int>& b) {
                return a.first > b.first ||
                       (a.first == b.first && a.second < b.second);
              });
    if (candidates.empty()) ++round.num_nodes_without_submap;
    for (int k = 0; k < std::min<int>(FLAGS_align_submaps_per_node,
                                      candidates.size());
         ++k) {
      Pair pair;
      pair.node = n;
      pair.target = candidates[k].second;
      pair.overlap = candidates[k].first;
      round.pairs.push_back(pair);
    }
  }
  MatchPairs(targets, nodes, options, linear_search_window,
             angular_search_window_deg, &round.pairs);
  round.match_seconds = SecondsSince(start);

  for (Pair& pair : round.pairs) {
    if (!pair.matched) continue;
    ++round.num_matched;
    round.scores.push_back(pair.score);
    if (pair.at_window_edge) ++round.num_at_window_edge;
    const bool above_min_score = pair.score > FLAGS_align_min_score;
    if (above_min_score && pair.at_window_edge) {
      ++round.num_above_min_score_at_window_edge;
    }
    pair.kept = above_min_score &&
                (FLAGS_align_keep_window_edge || !pair.at_window_edge);
    if (!pair.kept) continue;
    const TargetSubmap& target = targets[pair.target];
    const SampledNode& node = nodes[pair.node];
    round.constrained_nodes.insert(pair.node);
    // Serialized constraints relate the submap to the node's tracking frame,
    // see 'PoseGraph2D::AddSerializedConstraints'.
    round.constraints.push_back(mapping::PoseGraphInterface::Constraint{
        target.id, node.id,
        {transform::Embed3D(target.local_pose.inverse() * pair.refined) *
             transform::Rigid3d::Rotation(node.data->gravity_alignment),
         constraint_builder_options.loop_closure_translation_weight(),
         constraint_builder_options.loop_closure_rotation_weight()},
        mapping::PoseGraphInterface::Constraint::INTER_SUBMAP});
  }
  LOG(INFO) << "Matched " << round.num_matched << " of " << round.pairs.size()
            << " pairs from " << nodes.size() << " sampled nodes ("
            << round.num_nodes_without_submap
            << " without an overlapping submap) with window "
            << linear_search_window << " m, " << angular_search_window_deg
            << " deg; " << round.constraints.size() << " above score "
            << FLAGS_align_min_score << " on " << round.constrained_nodes.size()
            << " nodes, in " << round.match_seconds << " s.";
  return round;
}

double Optimize(const Round& round, mapping::PoseGraph* pose_graph) {
  const auto start = Clock::now();
  if (FLAGS_align_add_constraints && !round.constraints.empty()) {
    pose_graph->AddSerializedConstraints(round.constraints);
  }
  pose_graph->RunFinalOptimization();
  const double seconds = SecondsSince(start);
  LOG(INFO) << "Optimized in " << seconds << " s.";
  return seconds;
}

void WriteAligned(
    const std::string& input_filename, const std::string& output_filename,
    const int input_trajectory_id,
    const std::map<int, transform::Rigid3d>& node_poses,
    const std::map<int, transform::Rigid3d>& submap_poses) {
  ProtoStreamReader reader(input_filename);
  ProtoStreamDeserializer deserializer(&reader);
  ProtoStreamWriter writer(output_filename);
  writer.WriteProto(deserializer.header());

  mapping::proto::SerializedData pose_graph;
  *pose_graph.mutable_pose_graph() = deserializer.pose_graph();
  for (auto& trajectory :
       *pose_graph.mutable_pose_graph()->mutable_trajectory()) {
    CHECK_EQ(trajectory.trajectory_id(), input_trajectory_id);
    for (auto& node : *trajectory.mutable_node()) {
      *node.mutable_pose() = transform::ToProto(node_poses.at(node.node_index()));
    }
    for (auto& submap : *trajectory.mutable_submap()) {
      *submap.mutable_pose() =
          transform::ToProto(submap_poses.at(submap.submap_index()));
    }
  }
  writer.WriteProto(pose_graph);

  mapping::proto::SerializedData options;
  *options.mutable_all_trajectory_builder_options() =
      deserializer.all_trajectory_builder_options();
  writer.WriteProto(options);

  mapping::proto::SerializedData proto;
  while (deserializer.ReadNextSerializedData(&proto)) {
    writer.WriteProto(proto);
  }
  CHECK(reader.eof());
  CHECK(writer.Close()) << "Could not write pbstream file to: "
                        << output_filename;
}

struct Poses {
  mapping::MapById<mapping::NodeId, mapping::TrajectoryNodePose> nodes;
  mapping::MapById<mapping::SubmapId, mapping::PoseGraphInterface::SubmapPose>
      submaps;
};

struct BaseComparison {
  int nodes = 0, nodes_exact = 0;
  int submaps = 0, submaps_exact = 0;
  double max_translation = 0., max_rotation = 0.;
};

BaseComparison CheckBaseUnchanged(const std::set<int>& base_trajectory_ids,
                                  const Poses& before, const Poses& optimized) {
  BaseComparison base;
  for (const auto& node : before.nodes) {
    if (base_trajectory_ids.count(node.id.trajectory_id) == 0) continue;
    ++base.nodes;
    const transform::Rigid3d& after = optimized.nodes.at(node.id).global_pose;
    if (BitIdentical(node.data.global_pose, after)) ++base.nodes_exact;
    const transform::Rigid3d difference =
        node.data.global_pose.inverse() * after;
    base.max_translation =
        std::max(base.max_translation, difference.translation().norm());
    base.max_rotation =
        std::max(base.max_rotation, transform::GetAngle(difference));
  }
  for (const auto& submap : before.submaps) {
    if (base_trajectory_ids.count(submap.id.trajectory_id) == 0) continue;
    ++base.submaps;
    const transform::Rigid3d& after = optimized.submaps.at(submap.id).pose;
    if (BitIdentical(submap.data.pose, after)) ++base.submaps_exact;
    const transform::Rigid3d difference = submap.data.pose.inverse() * after;
    base.max_translation =
        std::max(base.max_translation, difference.translation().norm());
    base.max_rotation =
        std::max(base.max_rotation, transform::GetAngle(difference));
  }
  return base;
}

struct MatchStats {
  int num_patch_nodes = 0;
  int num_rounds = 1;
  double first_round_kept;
  double first_round_optimize_seconds;
  double first_round_match_seconds;
  double optimize_seconds;
};

void WriteConstraintsAndSummary(const Session& session, const Round& round,
                                const MatchStats& stats,
                                const std::vector<TargetSubmap>& targets,
                                const std::vector<SampledNode>& nodes,
                                const Poses& input, const Poses& optimized,
                                const BaseComparison& base,
                                const std::string& patch_filename,
                                const std::string& output_filename) {
  const int patch_trajectory_id = session.patch_trajectory_id;
  const std::vector<Pair>& pairs = round.pairs;
  const std::vector<double>& scores = round.scores;

  // How far the optimization moved the patch away from its input poses.
  std::vector<double> displacements, rotations;
  std::map<int, transform::Rigid3d> patch_node_poses, patch_submap_poses;
  for (const auto& node : optimized.nodes.trajectory(patch_trajectory_id)) {
    const transform::Rigid3d& before = input.nodes.at(node.id).global_pose;
    displacements.push_back(
        (node.data.global_pose.translation() - before.translation()).norm());
    rotations.push_back(
        transform::GetAngle(before.inverse() * node.data.global_pose));
    patch_node_poses[node.id.node_index] = node.data.global_pose;
  }
  for (const auto& submap : optimized.submaps.trajectory(patch_trajectory_id)) {
    patch_submap_poses[submap.id.submap_index] = submap.data.pose;
  }

  const bool write_csv = !FLAGS_align_constraints_csv.empty();
  std::map<mapping::NodeId, std::vector<int>> node_to_patch_submaps;
  std::string csv;
  if (write_csv) {
    for (const auto& constraint : session.pose_graph->constraints()) {
      if (constraint.tag ==
              mapping::PoseGraphInterface::Constraint::INTRA_SUBMAP &&
          constraint.node_id.trajectory_id == patch_trajectory_id) {
        node_to_patch_submaps[constraint.node_id].push_back(
            constraint.submap_id.submap_index);
      }
    }
    csv = "patch_node,patch_submaps,base_trajectory,base_submap,overlap,matched,"
          "score,kept,fast_dx,fast_dy,fast_dtheta,refined_dt,refined_dtheta,"
          "at_window_edge,res_rigid_t,res_rigid_r,res_refined_t,res_refined_r\n";
  }

  // Only kept pairs contribute to the summary residuals.
  std::vector<double> residual_t_before, residual_r_before;
  std::vector<double> residual_t_after, residual_r_after;
  for (const Pair& pair : pairs) {
    if (!write_csv && !pair.kept) continue;
    const TargetSubmap& target = targets[pair.target];
    const SampledNode& node = nodes[pair.node];
    std::pair<double, double> before{std::nan(""), std::nan("")};
    std::pair<double, double> after = before;
    if (pair.matched) {
      const transform::Rigid2d constraint =
          target.local_pose.inverse() * pair.refined;
      before = Residual(target.global_pose, node.input_pose, constraint);
      after = Residual(target.global_pose,
                       NodePose2D(optimized.nodes.at(node.id).global_pose,
                                  node.data->gravity_alignment),
                       constraint);
      if (pair.kept) {
        residual_t_before.push_back(before.first);
        residual_r_before.push_back(before.second);
        residual_t_after.push_back(after.first);
        residual_r_after.push_back(after.second);
      }
    }
    if (!write_csv) continue;
    const transform::Rigid2d fast = pair.initial.inverse() * pair.fast;
    const transform::Rigid2d refined = pair.initial.inverse() * pair.refined;
    csv += absl::StrFormat(
        "%d,%s,%d,%d,%.3f,%d,%.4f,%d,%.4f,%.4f,%.5f,%.4f,%.5f,%d,%.5f,%.6f,"
        "%.5f,%.6f\n",
        node.id.node_index, absl::StrJoin(node_to_patch_submaps[node.id], ";"),
        target.id.trajectory_id, target.id.submap_index, pair.overlap,
        static_cast<int>(pair.matched), pair.score, static_cast<int>(pair.kept),
        fast.translation().x(), fast.translation().y(), fast.normalized_angle(),
        refined.translation().norm(), refined.normalized_angle(),
        static_cast<int>(pair.at_window_edge), before.first, before.second,
        after.first, after.second);
  }
  if (write_csv) {
    StreamFileWriter writer(FLAGS_align_constraints_csv);
    writer.Write(csv.data(), csv.size());
    CHECK(writer.Close()) << "Could not write " << FLAGS_align_constraints_csv;
  }

  const auto start = Clock::now();
  WriteAligned(patch_filename, output_filename, session.input_trajectory_id,
               patch_node_poses, patch_submap_poses);
  const double write_seconds = SecondsSince(start);

  const std::vector<std::pair<std::string, double>> summary = {
      {"patch_nodes", static_cast<double>(stats.num_patch_nodes)},
      {"patch_submaps", static_cast<double>(patch_submap_poses.size())},
      {"sampled_nodes", static_cast<double>(nodes.size())},
      {"nodes_without_submap",
       static_cast<double>(round.num_nodes_without_submap)},
      {"pairs", static_cast<double>(pairs.size())},
      {"matched", static_cast<double>(round.num_matched)},
      {"kept", static_cast<double>(round.constraints.size())},
      {"constrained_nodes",
       static_cast<double>(round.constrained_nodes.size())},
      {"constraints_added", static_cast<double>(FLAGS_align_add_constraints
                                                    ? round.constraints.size()
                                                    : 0)},
      {"at_window_edge", static_cast<double>(round.num_at_window_edge)},
      {"above_min_score_at_window_edge",
       static_cast<double>(round.num_above_min_score_at_window_edge)},
      {"score_p05", static_cast<double>(Quantile(scores, 0.05))},
      {"score_p25", static_cast<double>(Quantile(scores, 0.25))},
      {"score_p50", static_cast<double>(Quantile(scores, 0.5))},
      {"score_p75", static_cast<double>(Quantile(scores, 0.75))},
      {"score_p95", static_cast<double>(Quantile(scores, 0.95))},
      {"res_rigid_t_p50",
       static_cast<double>(Quantile(residual_t_before, 0.5))},
      {"res_rigid_t_p95",
       static_cast<double>(Quantile(residual_t_before, 0.95))},
      {"res_rigid_r_p50",
       static_cast<double>(Quantile(residual_r_before, 0.5))},
      {"res_rigid_r_p95",
       static_cast<double>(Quantile(residual_r_before, 0.95))},
      {"res_refined_t_p50",
       static_cast<double>(Quantile(residual_t_after, 0.5))},
      {"res_refined_t_p95",
       static_cast<double>(Quantile(residual_t_after, 0.95))},
      {"res_refined_r_p50",
       static_cast<double>(Quantile(residual_r_after, 0.5))},
      {"res_refined_r_p95",
       static_cast<double>(Quantile(residual_r_after, 0.95))},
      {"disp_p50", static_cast<double>(Quantile(displacements, 0.5))},
      {"disp_p95", static_cast<double>(Quantile(displacements, 0.95))},
      {"disp_max", static_cast<double>(Quantile(displacements, 1.))},
      {"rot_disp_max", static_cast<double>(Quantile(rotations, 1.))},
      {"base_nodes", static_cast<double>(base.nodes)},
      {"base_nodes_bit_exact", static_cast<double>(base.nodes_exact)},
      {"base_submaps", static_cast<double>(base.submaps)},
      {"base_submaps_bit_exact", static_cast<double>(base.submaps_exact)},
      {"base_max_translation", static_cast<double>(base.max_translation)},
      {"base_max_rotation", static_cast<double>(base.max_rotation)},
      {"rounds", static_cast<double>(stats.num_rounds)},
      {"round1_kept", static_cast<double>(stats.first_round_kept)},
      {"round1_match_s", static_cast<double>(stats.first_round_match_seconds)},
      {"round1_optimize_s",
       static_cast<double>(stats.first_round_optimize_seconds)},
      {"load_base_s", static_cast<double>(session.load_base_seconds)},
      {"load_patch_s", static_cast<double>(session.load_patch_seconds)},
      {"match_s", static_cast<double>(round.match_seconds)},
      {"optimize_s", static_cast<double>(stats.optimize_seconds)},
      {"write_s", static_cast<double>(write_seconds)},
  };
  std::string text;
  for (const auto& entry : summary) {
    text += absl::StrFormat("%s=%.10g\n", entry.first, entry.second);
  }
  LOG(INFO) << "Summary:\n" << text;
  if (!FLAGS_align_summary.empty()) {
    StreamFileWriter writer(FLAGS_align_summary);
    writer.Write(text.data(), text.size());
    CHECK(writer.Close()) << "Could not write " << FLAGS_align_summary;
  }
}

}  // namespace

int pbstream_align(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nRefines a patch pbstream (one trajectory, already roughly in the "
        "base's frame) against a base pbstream loaded frozen. Every n-th "
        "patch node is scan matched (fast correlative, then Ceres) against "
        "the base submaps covering it; matches above -align_min_score become "
        "INTER_SUBMAP constraints. The patch is loaded unfrozen with its own "
        "constraints and odometry, the pose graph runs its final "
        "optimization, and the patch is written alone with the optimized "
        "node and submap poses (its constraints and sensor data unchanged)."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " <base_filename> <patch_filename> <output_filename> "
        "[-align_configuration_directory <dir> "
        "-align_configuration_basename <lua>] [-align_node_stride 10] "
        "[-align_linear_search_window 2] [-align_angular_search_window 5] "
        "[-align_rematch_linear_search_window 0.5] "
        "[-align_rematch_angular_search_window 2] "
        "[-align_min_score 0.45] [-debug -align_constraints_csv <file>] "
        "[-align_summary <file>]";
  google::SetUsageMessage(ss.str());
  if (argc != 5) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_align");
    return EXIT_FAILURE;
  }
  const std::string base_filename = argv[2];
  const std::string patch_filename = argv[3];
  const std::string output_filename = argv[4];
  CHECK_GT(FLAGS_align_node_stride, 0);

  mapping::proto::MapBuilderOptions options = LoadMapBuilderOptions();
  CHECK(options.use_trajectory_builder_2d());
  options.mutable_pose_graph_options()
      ->mutable_optimization_problem_options()
      ->set_log_solver_summary(true);
  Session session = Load(options, base_filename, patch_filename);

  // Poses as loaded: the base as in its file, the patch at its input pose.
  const Poses input{session.pose_graph->GetTrajectoryNodePoses(),
                    session.pose_graph->GetAllSubmapPoses()};
  const auto trajectory_nodes = session.pose_graph->GetTrajectoryNodes();

  std::vector<TargetSubmap> targets = BaseTargets(session);

  std::vector<SampledNode> nodes;
  MatchStats stats;
  for (const auto& node_id_data :
       trajectory_nodes.trajectory(session.patch_trajectory_id)) {
    ++stats.num_patch_nodes;
    if (node_id_data.id.node_index % FLAGS_align_node_stride != 0) continue;
    const auto& data = node_id_data.data.constant_data;
    if (data->filtered_gravity_aligned_point_cloud.empty()) continue;
    const transform::Rigid2d pose =
        NodePose2D(node_id_data.data.global_pose, data->gravity_alignment);
    nodes.push_back(SampledNode{node_id_data.id, data, pose, pose});
  }

  Round round =
      MatchRound(targets, nodes, options, FLAGS_align_linear_search_window,
                 FLAGS_align_angular_search_window);
  stats.optimize_seconds = Optimize(round, session.pose_graph);
  stats.first_round_kept = round.constraints.size();
  stats.first_round_optimize_seconds = stats.optimize_seconds;
  stats.first_round_match_seconds = round.match_seconds;
  if (FLAGS_align_rematch_linear_search_window > 0.) {
    // Match again around the first round's result, then optimize from the
    // input poses with these matches only, so that first round matches far
    // from the final pose do not stay in the graph.
    const auto optimized = session.pose_graph->GetTrajectoryNodePoses();
    for (SampledNode& node : nodes) {
      node.global_pose = NodePose2D(optimized.at(node.id).global_pose,
                                    node.data->gravity_alignment);
    }
    targets.clear();
    session = Session();
    session = Load(options, base_filename, patch_filename);
    targets = BaseTargets(session);
    const auto reloaded_nodes = session.pose_graph->GetTrajectoryNodes();
    for (SampledNode& node : nodes) {
      node.data = reloaded_nodes.at(node.id).constant_data;
    }
    round = MatchRound(targets, nodes, options,
                       FLAGS_align_rematch_linear_search_window,
                       FLAGS_align_rematch_angular_search_window);
    stats.optimize_seconds = Optimize(round, session.pose_graph);
    stats.num_rounds = 2;
  }
  const Poses optimized{session.pose_graph->GetTrajectoryNodePoses(),
                        session.pose_graph->GetAllSubmapPoses()};
  const BaseComparison base =
      CheckBaseUnchanged(session.base_trajectory_ids, input, optimized);
  WriteConstraintsAndSummary(session, round, stats, targets, nodes, input,
                             optimized, base, patch_filename, output_filename);
  return EXIT_SUCCESS;
}

}  // namespace io
}  // namespace cartographer
