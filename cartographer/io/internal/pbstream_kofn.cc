/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_kofn.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <sstream>

#include "absl/strings/str_cat.h"
#include "absl/strings/str_split.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/probability_values.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer/sensor/compressed_point_cloud.h"
#include "cartographer/transform/transform.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

DEFINE_bool(debug, false, "Write optional debug CSV outputs (disabled by default).");

DECLARE_string(origin);
DECLARE_string(size);
DECLARE_double(resolution);
DECLARE_int32(window_n);
DECLARE_int32(window_k);
DECLARE_bool(include_unfinished_submaps);
DECLARE_int32(retire_c);
DECLARE_int32(keep_live);
DECLARE_bool(blocked_votes);
DECLARE_double(blocked_max_depth);
DECLARE_bool(pooled_fill);
DECLARE_bool(obs_rule);
DECLARE_int32(obs_blocked_min);

namespace cartographer {
namespace io {
namespace {

std::pair<double, double> ParsePair(const std::string& flag,
                                    const std::string& value) {
  const std::vector<std::string> parts = absl::StrSplit(value, ',');
  CHECK_EQ(parts.size(), 2) << "-" << flag << " must be 'a,b', got: " << value;
  return {std::stod(parts[0]), std::stod(parts[1])};
}

}  // namespace

RenderGrid ParseGridFlags() {
  const auto origin = ParsePair("origin", FLAGS_origin);
  const auto size = ParsePair("size", FLAGS_size);
  return RenderGrid{Eigen::Vector2d(origin.first, origin.second),
                    static_cast<int>(size.first), static_cast<int>(size.second),
                    FLAGS_resolution};
}

KofNOptions BuildKofNOptionsFromFlags(const RenderGrid& grid,
                                      const bool use_observation_flags) {
  KofNOptions options;
  options.grid = grid;
  options.window_n = FLAGS_window_n;
  options.window_k = FLAGS_window_k;
  options.include_unfinished_submaps = FLAGS_include_unfinished_submaps;
  options.retire_c = FLAGS_retire_c;
  options.keep_live = FLAGS_keep_live;
  options.blocked_votes = FLAGS_blocked_votes;
  options.blocked_max_depth = FLAGS_blocked_max_depth;
  options.pooled_fill = FLAGS_pooled_fill;
  if (use_observation_flags) {
    options.obs_rule = FLAGS_obs_rule;
    options.obs_blocked_min = FLAGS_obs_blocked_min;
  }
  return options;
}

TexturePixel ToTexturePixel(const float probability) {
  const int delta = 128 - mapping::ProbabilityToLogOddsInteger(probability);
  const int value = delta > 0 ? delta : 0;
  const int alpha = delta > 0 ? 0 : -delta;
  return {value, (value || alpha) ? alpha : 1};
}

uint8_t PaintOver(const TexturePixel& pixel, const uint8_t gray) {
  int scaled = gray * (255 - pixel.alpha) + 128;
  scaled = (scaled + (scaled >> 8)) >> 8;
  return std::min(255, pixel.value + scaled);
}

uint8_t KnownGray(const uint8_t gray) {
  return gray == kUnknownGray ? kUnknownGray - 1 : gray;
}

CellClass ClassifyGray(const uint8_t gray) {
  if (gray == kUnknownGray) return CellClass::kUnknown;
  const double occupancy = (255. - gray) / 255.;
  if (occupancy > 0.65) return CellClass::kOccupied;
  if (occupancy < 0.196) return CellClass::kFree;
  return CellClass::kUnconfident;
}

namespace {

// Log-odds per gray for 'GrayToLogOdds': log-odds integers 1..255 painted
// alone over the background; a gray takes the mean log-odds of the integers
// painting nearest to it.
struct GrayLogOddsTable {
  float log_odds[256];
  GrayLogOddsTable() {
    int gray_of[256];
    float log_odds_of[256];
    for (int v = 1; v <= 255; ++v) {
      const int delta = 128 - v;
      TexturePixel pixel{delta > 0 ? delta : 0, delta > 0 ? 0 : -delta};
      if (pixel.value == 0 && pixel.alpha == 0) pixel.alpha = 1;
      gray_of[v] = KnownGray(PaintOver(pixel, kBackgroundGray));
      log_odds_of[v] = mapping::kMinLogOdds +
                       (v - 1) * (mapping::kMaxLogOdds - mapping::kMinLogOdds) /
                           254.f;
    }
    for (int g = 0; g < 256; ++g) {
      int best = std::numeric_limits<int>::max();
      double sum = 0.;
      int count = 0;
      for (int v = 1; v <= 255; ++v) {
        const int d = std::abs(gray_of[v] - g);
        if (d < best) {
          best = d;
          sum = 0.;
          count = 0;
        }
        if (d == best) {
          sum += log_odds_of[v];
          ++count;
        }
      }
      log_odds[g] = static_cast<float>(sum / count);
    }
  }
};

}  // namespace

float GrayToLogOdds(const uint8_t gray) {
  static const GrayLogOddsTable* const table = new GrayLogOddsTable();
  return table->log_odds[gray];
}

CellClass PooledClass(const float log_odds) {
  const float probability =
      mapping::ClampProbability(1.f / (1.f + std::exp(-log_odds)));
  return ClassifyGray(
      KnownGray(PaintOver(ToTexturePixel(probability), kBackgroundGray)));
}

MergeMetadata::Grid RenderGrid::ToProto() const {
  MergeMetadata::Grid proto;
  proto.set_origin_x(origin.x());
  proto.set_origin_y(origin.y());
  proto.set_width(width);
  proto.set_height(height);
  proto.set_resolution(resolution);
  return proto;
}

bool RenderGrid::Equals(const MergeMetadata::Grid& proto) const {
  return proto.origin_x() == origin.x() && proto.origin_y() == origin.y() &&
         proto.width() == width && proto.height() == height &&
         proto.resolution() == resolution;
}

std::string RoleName(const MergeMetadata::Role role) {
  switch (role) {
    case MergeMetadata::BASE:
      return "base";
    case MergeMetadata::PATCH:
      return "patch";
    case MergeMetadata::SETTLED:
      return "settled";
    default:
      return "unspecified";
  }
}

std::vector<MergeMetadata> GetMergeMetadata(
    const mapping::proto::PoseGraph& pose_graph,
    const mapping::proto::AllTrajectoryBuilderOptions& options) {
  CHECK_EQ(pose_graph.trajectory_size(), options.options_with_sensor_ids_size());
  std::vector<MergeMetadata> result;
  for (int i = 0; i < pose_graph.trajectory_size(); ++i) {
    const auto& trajectory = pose_graph.trajectory(i);
    MergeMetadata metadata =
        options.options_with_sensor_ids(i).map_merge_metadata();
    if (metadata.role() == MergeMetadata::ROLE_UNSPECIFIED) {
      metadata.set_role(i == 0 ? MergeMetadata::BASE : MergeMetadata::PATCH);
      metadata.set_sequence(i);
    }
    if (trajectory.node_size() > 0 && metadata.last_node_timestamp() == 0) {
      int64_t first = std::numeric_limits<int64_t>::max();
      int64_t last = std::numeric_limits<int64_t>::min();
      for (const auto& node : trajectory.node()) {
        first = std::min<int64_t>(first, node.timestamp());
        last = std::max<int64_t>(last, node.timestamp());
      }
      metadata.set_first_node_timestamp(first);
      metadata.set_last_node_timestamp(last);
    }
    result.push_back(metadata);
  }
  return result;
}

namespace {

// Newest node time per submap from INTRA_SUBMAP membership; submaps without
// members get the newest node of their trajectory, or -1.
std::map<mapping::SubmapId, int64_t> ComputeSubmapNodeTimes(
    const mapping::proto::PoseGraph& pose_graph) {
  std::map<mapping::NodeId, int64_t> node_times;
  std::map<int, int64_t> trajectory_end_times;
  std::map<mapping::SubmapId, int64_t> times;
  for (const auto& trajectory : pose_graph.trajectory()) {
    int64_t& end_time = trajectory_end_times[trajectory.trajectory_id()];
    end_time = -1;
    for (const auto& node : trajectory.node()) {
      node_times[mapping::NodeId{trajectory.trajectory_id(),
                                 node.node_index()}] = node.timestamp();
      end_time = std::max<int64_t>(end_time, node.timestamp());
    }
    for (const auto& submap : trajectory.submap()) {
      times[mapping::SubmapId{trajectory.trajectory_id(),
                              submap.submap_index()}] = -1;
    }
  }
  for (const auto& constraint : pose_graph.constraint()) {
    if (constraint.tag() !=
        mapping::proto::PoseGraph::Constraint::INTRA_SUBMAP) {
      continue;
    }
    const auto it = times.find(
        mapping::SubmapId{constraint.submap_id().trajectory_id(),
                          constraint.submap_id().submap_index()});
    if (it == times.end()) continue;
    it->second = std::max(
        it->second, node_times.at(mapping::NodeId{
                        constraint.node_id().trajectory_id(),
                        constraint.node_id().node_index()}));
  }
  for (auto& entry : times) {
    if (entry.second < 0) {
      entry.second = trajectory_end_times.at(entry.first.trajectory_id);
    }
  }
  return times;
}

std::vector<bool> DecodeSuppressed(const MergeMetadata& metadata,
                                   const int num_cells) {
  std::vector<bool> suppressed(num_cells, false);
  int64_t cell = 0;
  for (int i = 0; i < metadata.suppressed_cell_delta_size(); ++i) {
    cell = (i == 0 ? 0 : cell) + metadata.suppressed_cell_delta(i);
    CHECK_LT(cell, num_cells);
    suppressed[cell] = true;
  }
  return suppressed;
}

std::vector<uint8_t> DecodeCells(
    const google::protobuf::RepeatedField<uint32_t>& deltas,
    const int num_cells) {
  std::vector<uint8_t> cells(num_cells, 0);
  int64_t cell = 0;
  for (int i = 0; i < deltas.size(); ++i) {
    cell = (i == 0 ? 0 : cell) + deltas.Get(i);
    CHECK_LT(cell, num_cells);
    cells[cell] = 1;
  }
  return cells;
}

constexpr int kDirectionBins = 256;

}  // namespace

KofNRender::KofNRender(const KofNOptions& options,
                       ProtoStreamReaderInterface* const reader)
    : options_(options) {
  CHECK_GT(options_.grid.width, 0);
  CHECK_GT(options_.grid.height, 0);
  CHECK_GT(options_.grid.resolution, 0.);
  CHECK_GE(options_.window_n, 1);
  CHECK_GE(options_.window_k, 1);
  CHECK_LE(options_.window_k, options_.window_n);
  // With K > N / 2 at most one class reaches K in a window, which makes the
  // render invariant under compaction.
  CHECK_GT(2 * options_.window_k, options_.window_n)
      << "K-of-N needs K > N / 2.";

  ProtoStreamDeserializer deserializer(reader);
  const mapping::proto::PoseGraph& pose_graph = deserializer.pose_graph();
  const std::vector<MergeMetadata> metadata = GetMergeMetadata(
      pose_graph, deserializer.all_trajectory_builder_options());
  const int num_cells = options_.grid.num_cells();
  for (int i = 0; i < pose_graph.trajectory_size(); ++i) {
    Trajectory trajectory;
    trajectory.trajectory_id = pose_graph.trajectory(i).trajectory_id();
    trajectory.metadata = metadata[i];
    trajectory.older = metadata[i].role() != MergeMetadata::PATCH;
    // Patches carry suppressed cells only after a trim ('pbstream_trim').
    if (metadata[i].suppressed_cell_delta_size() > 0) {
      if (options_.grid.Equals(metadata[i].compaction_grid())) {
        trajectory.suppressed = DecodeSuppressed(metadata[i], num_cells);
      } else {
        LOG(WARNING) << "Trajectory " << trajectory.trajectory_id
                     << " was compacted on another grid; its "
                     << metadata[i].suppressed_cell_delta_size()
                     << " suppressed cells are not applied.";
      }
    }
    trajectory_index_[trajectory.trajectory_id] = trajectories_.size();
    trajectories_.push_back(std::move(trajectory));
  }
  // Older map: the base first, then settled trajectories by sequence; a
  // later one overrides an earlier one where both know a cell.
  for (size_t i = 0; i < trajectories_.size(); ++i) {
    if (trajectories_[i].older) {
      older_.push_back(i);
    } else {
      live_.push_back(i);
    }
  }
  const auto older_rank = [this](const int i) {
    const MergeMetadata& m = trajectories_[i].metadata;
    return std::make_pair(m.role() == MergeMetadata::BASE ? 0 : 1,
                          m.sequence());
  };
  std::stable_sort(older_.begin(), older_.end(), [&](int a, int b) {
    return older_rank(a) < older_rank(b);
  });
  std::stable_sort(live_.begin(), live_.end(), [this](int a, int b) {
    const MergeMetadata& ma = trajectories_[a].metadata;
    const MergeMetadata& mb = trajectories_[b].metadata;
    return std::make_pair(ma.last_node_timestamp(), ma.sequence()) <
           std::make_pair(mb.last_node_timestamp(), mb.sequence());
  });
  for (size_t j = 0; j < live_.size(); ++j) {
    trajectories_[live_[j]].live_index = j;
  }
  const int m = live_.size();
  blocked_stored_.assign(m, false);
  ray_keys_.assign(m, {});
  blocked_.assign(m, {});
  for (int j = 0; j < m; ++j) {
    const MergeMetadata& patch = trajectories_[live_[j]].metadata;
    if (!patch.blocked_stored()) continue;
    if (options_.grid.Equals(patch.compaction_grid())) {
      blocked_stored_[j] = true;
      blocked_[j] = DecodeCells(patch.blocked_cell_delta(), num_cells);
    } else {
      LOG(WARNING) << "Blocked cells of trajectory "
                   << trajectories_[live_[j]].trajectory_id
                   << " were stored on another grid; recomputing them.";
    }
  }

  ReadSubmaps(pose_graph, &deserializer);
  CHECK(reader->eof());
  LoadOlderBlocked();
  Decide();
  ComputeAge();
}

std::pair<int64_t, int> KofNRender::LiveKey(const int live_index) const {
  const MergeMetadata& m = trajectories_[live_[live_index]].metadata;
  return {m.last_node_timestamp(), m.sequence()};
}

std::pair<int64_t, int> KofNRender::BlockedKey(const int key) const {
  const int m = live_.size();
  return key < m ? LiveKey(key) : older_blocked_keys_.at(key - m);
}

void KofNRender::LoadOlderBlocked() {
  if (!options_.blocked_votes) return;
  const int num_cells = options_.grid.num_cells();
  const int m = live_.size();
  for (const Trajectory& trajectory : trajectories_) {
    const MergeMetadata& metadata = trajectory.metadata;
    if (metadata.role() != MergeMetadata::BASE ||
        metadata.older_blocked_size() == 0) {
      continue;
    }
    if (!options_.grid.Equals(metadata.compaction_grid())) {
      LOG(WARNING) << "Blocked cells of the older map were recorded on another "
                      "grid; they are not applied.";
      continue;
    }
    older_blocked_from_.assign(num_cells, -1);
    older_blocked_group_.assign(num_cells, -1);
    for (const auto& group : metadata.older_blocked()) {
      const std::pair<int64_t, int> key{group.until_last_node_timestamp(),
                                        group.until_sequence()};
      int from = 0;
      while (from < m && !(key < LiveKey(from))) ++from;
      const int g = older_blocked_keys_.size();
      older_blocked_keys_.push_back(key);
      const std::vector<uint8_t> cells =
          DecodeCells(group.cell_delta(), num_cells);
      for (int cell = 0; cell < num_cells; ++cell) {
        if (!cells[cell]) continue;
        CHECK_LT(older_blocked_from_[cell], 0) << "Cell blocked twice.";
        older_blocked_from_[cell] = from;
        older_blocked_group_[cell] = g;
      }
    }
  }
}

void KofNRender::ReadSubmaps(const mapping::proto::PoseGraph& pose_graph,
                             ProtoStreamDeserializer* const deserializer) {
  std::map<mapping::SubmapId, int64_t> times =
      ComputeSubmapNodeTimes(pose_graph);
  std::map<mapping::SubmapId, transform::Rigid3d> global_submap_poses;
  for (const auto& trajectory : pose_graph.trajectory()) {
    for (const auto& submap : trajectory.submap()) {
      global_submap_poses[mapping::SubmapId{trajectory.trajectory_id(),
                                            submap.submap_index()}] =
          transform::ToRigid3(submap.pose());
    }
  }
  std::set<mapping::SubmapId> skip = options_.skip_submaps;
  for (const Trajectory& trajectory : trajectories_) {
    for (const auto& entry : trajectory.metadata.submap_last_confirmed()) {
      const mapping::SubmapId id{trajectory.trajectory_id,
                                 entry.submap_index()};
      if (times.count(id) != 0) times[id] = entry.timestamp();
    }
    for (const int index : trajectory.metadata.gated_submap_index()) {
      skip.insert(mapping::SubmapId{trajectory.trajectory_id, index});
    }
  }

  const RenderGrid& grid = options_.grid;

  // Patches whose blocked cells are computed here: their nodes give rays.
  std::map<int, int> ray_live;  // Trajectory id to live index.
  for (size_t j = 0; j < live_.size(); ++j) {
    if (!blocked_stored_[j]) ray_live[trajectories_[live_[j]].trajectory_id] = j;
  }
  std::map<mapping::NodeId, transform::Rigid3d> node_poses;
  for (const auto& trajectory : pose_graph.trajectory()) {
    if (ray_live.count(trajectory.trajectory_id()) == 0) continue;
    for (const auto& node : trajectory.node()) {
      node_poses[mapping::NodeId{trajectory.trajectory_id(),
                                 node.node_index()}] =
          transform::ToRigid3(node.pose());
    }
  }
  std::map<mapping::NodeId, std::vector<mapping::SubmapId>> node_submaps;
  for (const auto& constraint : pose_graph.constraint()) {
    if (constraint.tag() !=
            mapping::proto::PoseGraph::Constraint::INTRA_SUBMAP ||
        ray_live.count(constraint.node_id().trajectory_id()) == 0) {
      continue;
    }
    node_submaps[mapping::NodeId{constraint.node_id().trajectory_id(),
                                 constraint.node_id().node_index()}]
        .push_back(mapping::SubmapId{constraint.submap_id().trajectory_id(),
                                     constraint.submap_id().submap_index()});
  }
  std::set<mapping::SubmapId> rendered;
  bool seen_node = false;
  const auto dedupe = [](std::vector<uint32_t>* keys) {
    std::sort(keys->begin(), keys->end());
    keys->erase(std::unique(keys->begin(), keys->end()), keys->end());
  };
  // Rays of one node: end cell of every point and its direction bin. Nodes
  // whose submaps are all left out (gated, skipped) cast no rays, since the
  // patch's own data there is left out too.
  const auto add_rays = [&](const mapping::proto::Node& node) {
    const auto live_it = ray_live.find(node.node_id().trajectory_id());
    if (live_it == ray_live.end()) return;
    const mapping::NodeId id{node.node_id().trajectory_id(),
                             node.node_id().node_index()};
    const auto submaps_it = node_submaps.find(id);
    bool any_rendered = false;
    if (submaps_it != node_submaps.end()) {
      for (const mapping::SubmapId& submap_id : submaps_it->second) {
        any_rendered |= rendered.count(submap_id) != 0;
      }
    }
    if (!any_rendered) {
      ++num_ray_nodes_gated_;
      return;
    }
    ++num_ray_nodes_;
    const transform::Rigid2d pose = transform::Project2D(
        node_poses.at(id) *
        transform::Rigid3d::Rotation(
            transform::ToEigen(node.node_data().gravity_alignment())
                .inverse()));
    const Eigen::Vector2d origin = pose.translation();
    std::vector<uint32_t>& keys = ray_keys_[live_it->second];
    const sensor::CompressedPointCloud points(
        node.node_data().filtered_gravity_aligned_point_cloud());
    for (const sensor::RangefinderPoint& point : points) {
      const Eigen::Vector2d end =
          pose * point.position.head<2>().cast<double>();
      const int col = static_cast<int>(
          std::floor((end.x() - grid.origin.x()) / grid.resolution));
      const int row_up = static_cast<int>(
          std::floor((end.y() - grid.origin.y()) / grid.resolution));
      if (col < 0 || row_up < 0 || col >= grid.width || row_up >= grid.height) {
        continue;
      }
      ++num_ray_points_;
      const Eigen::Vector2d direction = end - origin;
      const double angle = std::atan2(direction.y(), direction.x());
      const int bin = std::min(
          kDirectionBins - 1,
          std::max(0, static_cast<int>(std::floor((angle + M_PI) /
                                                  (2. * M_PI) *
                                                  kDirectionBins))));
      const uint32_t cell = (grid.height - 1 - row_up) * grid.width + col;
      keys.push_back(cell * kDirectionBins + bin);
    }
    if (keys.size() > (1u << 23)) dedupe(&keys);
  };

  mapping::ValueConversionTables conversion_tables;
  mapping::proto::SerializedData proto;
  while (deserializer->ReadNextSerializedData(&proto)) {
    if (proto.has_node()) {
      seen_node = true;
      add_rays(proto.node());
      continue;
    }
    if (!proto.has_submap()) continue;
    CHECK(!seen_node) << "Submaps after nodes in the stream.";
    const mapping::proto::Submap& submap_proto = proto.submap();
    if (!submap_proto.has_submap_2d() || !submap_proto.submap_2d().has_grid()) {
      continue;
    }
    if (!options_.include_unfinished_submaps &&
        !submap_proto.submap_2d().finished()) {
      continue;
    }
    const mapping::SubmapId submap_id{
        submap_proto.submap_id().trajectory_id(),
        submap_proto.submap_id().submap_index()};
    if (skip.count(submap_id) != 0) continue;
    rendered.insert(submap_id);
    const int trajectory_index = trajectory_index_.at(submap_id.trajectory_id);
    ++trajectories_[trajectory_index].num_submaps_rendered;

    SubmapSamples samples;
    samples.submap_id = submap_id;
    samples.trajectory_index = trajectory_index;
    samples.time = times.at(submap_id);

    const mapping::Submap2D submap(submap_proto.submap_2d(),
                                   &conversion_tables);
    const auto& probability_grid =
        static_cast<const mapping::ProbabilityGrid&>(*submap.grid());
    const transform::Rigid2d global_from_local = transform::Project2D(
        global_submap_poses.at(submap_id) * submap.local_pose().inverse());
    const transform::Rigid2d local_from_global = global_from_local.inverse();

    // Output cells covered by the known part of the submap.
    Eigen::Array2i offset;
    mapping::CellLimits cell_limits;
    probability_grid.ComputeCroppedLimits(&offset, &cell_limits);
    if (cell_limits.num_x_cells == 0 || cell_limits.num_y_cells == 0) {
      submaps_.push_back(std::move(samples));
      continue;
    }
    const mapping::MapLimits& limits = probability_grid.limits();
    double min_x = std::numeric_limits<double>::max(), max_x = -min_x;
    double min_y = min_x, max_y = -min_x;
    for (const Eigen::Array2i& corner :
         {Eigen::Array2i(0, 0), Eigen::Array2i(cell_limits.num_x_cells - 1, 0),
          Eigen::Array2i(0, cell_limits.num_y_cells - 1),
          Eigen::Array2i(cell_limits.num_x_cells - 1,
                         cell_limits.num_y_cells - 1)}) {
      const Eigen::Vector2d global =
          global_from_local *
          limits.GetCellCenter(offset + corner).cast<double>();
      min_x = std::min(min_x, global.x());
      max_x = std::max(max_x, global.x());
      min_y = std::min(min_y, global.y());
      max_y = std::max(max_y, global.y());
    }
    const double margin = limits.resolution();
    const int col_begin = std::max(
        0, static_cast<int>(std::floor((min_x - margin - grid.origin.x()) /
                                       grid.resolution)));
    const int col_end = std::min(
        grid.width, static_cast<int>(std::ceil(
                        (max_x + margin - grid.origin.x()) / grid.resolution)));
    const int row_begin = std::max(
        0, grid.height - static_cast<int>(std::ceil(
                             (max_y + margin - grid.origin.y()) /
                             grid.resolution)));
    const int row_end = std::min(
        grid.height,
        grid.height - static_cast<int>(std::floor(
                          (min_y - margin - grid.origin.y()) /
                          grid.resolution)));
    const int num_x_cells = limits.cell_limits().num_x_cells;
    for (int row = row_begin; row < row_end; ++row) {
      for (int col = col_begin; col < col_end; ++col) {
        const Eigen::Vector2d global(
            grid.origin.x() + (col + 0.5) * grid.resolution,
            grid.origin.y() + (grid.height - row - 0.5) * grid.resolution);
        const Eigen::Array2i cell_index =
            limits.GetCellIndex((local_from_global * global).cast<float>());
        if (!probability_grid.IsKnown(cell_index)) continue;
        samples.cell.push_back(row * grid.width + col);
        samples.local_index.push_back(cell_index.y() * num_x_cells +
                                      cell_index.x());
        samples.pixel.push_back(
            ToTexturePixel(probability_grid.GetProbability(cell_index)));
      }
    }
    submaps_.push_back(std::move(samples));
  }
  CHECK_LT(static_cast<int64_t>(grid.num_cells()) * kDirectionBins,
           int64_t{1} << 32);
  for (auto& keys : ray_keys_) dedupe(&keys);
}

void KofNRender::Decide() {
  const int num_cells = options_.grid.num_cells();
  const int n = options_.window_n;
  const int k = options_.window_k;

  // Composite each trajectory as the stock painter does, in stream order.
  std::vector<std::vector<int>> submaps_of(trajectories_.size());
  for (size_t s = 0; s < submaps_.size(); ++s) {
    submaps_of[submaps_[s].trajectory_index].push_back(s);
  }
  std::vector<uint8_t> paint(num_cells);
  std::vector<int64_t> paint_time(num_cells);
  std::vector<bool> painted(num_cells);
  const auto composite = [&](const int t) {
    std::fill(paint.begin(), paint.end(), kBackgroundGray);
    std::fill(paint_time.begin(), paint_time.end(), -1);
    std::fill(painted.begin(), painted.end(), false);
    const std::vector<bool>& suppressed = trajectories_[t].suppressed;
    for (const int s : submaps_of[t]) {
      const SubmapSamples& samples = submaps_[s];
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (!suppressed.empty() && suppressed[cell]) continue;
        paint[cell] = PaintOver(samples.pixel[i], paint[cell]);
        paint_time[cell] = std::max(paint_time[cell], samples.time);
        painted[cell] = true;
      }
    }
    for (int cell = 0; cell < num_cells; ++cell) {
      paint[cell] = painted[cell] ? KnownGray(paint[cell]) : kUnknownGray;
    }
  };

  older_gray_.assign(num_cells, kUnknownGray);
  older_layer_.assign(num_cells, -1);
  for (const int t : older_) {
    composite(t);
    for (int cell = 0; cell < num_cells; ++cell) {
      if (!painted[cell]) continue;
      older_gray_[cell] = paint[cell];
      older_layer_[cell] = t;
    }
  }
  live_gray_.clear();
  live_time_.clear();
  for (const int t : live_) {
    composite(t);
    live_gray_.push_back(paint);
    live_time_.push_back(paint_time);
  }

  const int m = live_.size();
  votes_.resize(static_cast<size_t>(num_cells) * m);
  for (int j = 0; j < m; ++j) {
    for (int cell = 0; cell < num_cells; ++cell) {
      votes_[static_cast<size_t>(cell) * m + j] =
          ClassifyGray(live_gray_[j][cell]);
    }
  }
  // Blocked cells in patch order: patch j's are found on the render of the
  // patches before it, which with blocked votes includes their blocked cells.
  for (int j = 0; j < m; ++j) {
    if (!blocked_stored_[j]) ComputeBlocked(j);
    if (!options_.blocked_votes) continue;
    for (int cell = 0; cell < num_cells; ++cell) {
      if (!blocked_[j][cell]) continue;
      CellClass& vote = votes_[static_cast<size_t>(cell) * m + j];
      CHECK(vote == CellClass::kUnknown) << "Blocked where the patch has data.";
      vote = CellClass::kBlocked;
    }
  }

  gray_.assign(num_cells, kUnknownGray);
  time_.assign(num_cells, -1);
  winner_.assign(num_cells, -1);
  rule_.assign(num_cells, CellRule::kUnknown);
  pending_.assign(num_cells, 0);
  confirmation_.assign(num_cells, -1);
  observed_.assign(num_cells, 0);
  confirmed_.assign(num_cells, 0);
  blocked_count_.assign(num_cells, 0);
  blocked_until_.assign(num_cells, -1);
  const int keep_live = std::min(m, options_.EffectiveKeepLive());
  for (int cell = 0; cell < num_cells; ++cell) {
    const CellClass* const votes = &votes_[static_cast<size_t>(cell) * m];
    Decision decision = DecideCell(cell, m);
    if (options_.retire_c > 0 && IsConfidentClass(decision.cls)) {
      int count = 0;
      int newest = -1;
      for (int j = m - keep_live; j < m; ++j) {
        if (votes[j] != decision.cls) continue;
        ++count;
        newest = j;
      }
      if (count >= options_.retire_c) {
        decision.source = newest;
        decision.rule = CellRule::kRetired;
      }
    }
    int observed = 0, confirmed = 0, blocked = 0;
    for (int j = 0; j < m; ++j) {
      observed += live_gray_[j][cell] != kUnknownGray;
      confirmed += IsConfidentClass(decision.cls) && votes[j] == decision.cls;
      blocked += blocked_[j][cell];
    }
    observed_[cell] = std::min(observed, 255);
    confirmed_[cell] = std::min(confirmed, 255);
    blocked_count_[cell] = std::min(blocked, 255);
    blocked_until_[cell] = decision.blocked_key;
    rule_[cell] = decision.rule;

    const int winner = decision.source == -1  ? older_layer_[cell]
                       : decision.source >= 0 ? live_[decision.source]
                                              : -1;
    if (winner < 0) continue;
    winner_[cell] = winner;
    const int winner_live = trajectories_[winner].live_index;
    gray_[cell] = winner_live < 0 ? older_gray_[cell]
                                  : live_gray_[winner_live][cell];
    const CellClass result = ClassifyGray(gray_[cell]);

    // Later patches that agree with the result confirm it.
    if (IsConfidentClass(result)) {
      for (int j = winner_live + 1; j < m; ++j) {
        if (votes[j] == result) {
          confirmation_[cell] =
              std::max(confirmation_[cell], live_time_[j][cell]);
        }
      }
    }
    // Pending: seen by 1..K-1 of the last N patches, not rendered.
    int pending_occupied = 0;
    int pending_free = 0;
    for (int j = std::max(0, m - n); j < m; ++j) {
      pending_occupied += votes[j] == CellClass::kOccupied;
      pending_free += votes[j] == CellClass::kFree;
    }
    if (result != CellClass::kOccupied && pending_occupied >= 1 &&
        pending_occupied < k) {
      pending_[cell] |= 1;
    }
    if (result != CellClass::kFree && pending_free >= 1 && pending_free < k) {
      pending_[cell] |= 2;
    }
  }
}

KofNRender::Decision KofNRender::DecideCell(const int cell,
                                            const int num_patches,
                                            const int first,
                                            const bool ignore_older) const {
  if (options_.obs_rule && first == 0 && !ignore_older) {
    return DecideObs(cell, num_patches, nullptr, nullptr);
  }
  return DecideWindow(cell, num_patches, first, ignore_older);
}

void KofNRender::ObsRead(const int cell, uint64_t* const live_mask,
                         bool* const older) const {
  DecideObs(cell, live_.size(), live_mask, older);
}

KofNRender::Decision KofNRender::DecideObs(const int cell,
                                           const int num_patches,
                                           uint64_t* const live_mask,
                                           bool* const older) const {
  const int m = live_.size();
  CHECK_LE(m, 63) << "The observation rule reads at most 63 patches.";
  const CellClass* const votes = &votes_[static_cast<size_t>(cell) * m];
  uint64_t mask = 0;
  bool read_older = false;
  // Observations walked, freshest first: (live index or -1, class).
  int count_occupied = 0, count_free = 0, count_blocked = 0;
  int freshest_occupied = -3, freshest_free = -3;
  int freshest_confident = -3, oldest_confident = -3;
  Decision decision;
  bool decided = false;
  const bool older_known = older_layer_[cell] >= 0;
  const CellClass older_class = ClassifyGray(older_gray_[cell]);
  for (int j = num_patches - 1; j >= -1 && !decided; --j) {
    CellClass c;
    if (j >= 0) {
      c = votes[j];
      if (c == CellClass::kBlocked) c = CellClass::kUnknown;
      if (c == CellClass::kUnknown && !blocked_[j].empty() && blocked_[j][cell]) {
        c = CellClass::kBlocked;
      }
    } else {
      c = older_known ? older_class : CellClass::kUnknown;
    }
    if (c != CellClass::kOccupied && c != CellClass::kFree &&
        c != CellClass::kBlocked) {
      continue;
    }
    if (j >= 0) {
      mask |= uint64_t{1} << j;
    } else {
      read_older = true;
    }
    if (c == CellClass::kBlocked) {
      if (++count_blocked == options_.obs_blocked_min) {
        decision.source = freshest_confident >= -1 ? freshest_confident : -2;
        decision.rule = decision.source == -2 ? CellRule::kBlocked
                        : decision.source == -1 ? CellRule::kOlder
                                                : CellRule::kChanged;
        decided = true;
      }
      continue;
    }
    if (freshest_confident < -1) freshest_confident = j;
    oldest_confident = j;
    if (c == CellClass::kOccupied) {
      if (freshest_occupied < -1) freshest_occupied = j;
      if (++count_occupied == 2) {
        decision.source = freshest_occupied;
        decided = true;
      }
    } else {
      if (freshest_free < -1) freshest_free = j;
      if (++count_free == 2) {
        decision.source = freshest_free;
        decided = true;
      }
    }
    if (decided) {
      decision.rule =
          decision.source == -1 ? CellRule::kOlder : CellRule::kChanged;
    }
  }
  if (!decided && oldest_confident >= -1) {
    decision.source = oldest_confident;
    decision.rule = oldest_confident == -1 ? CellRule::kOlder : CellRule::kFilled;
    decided = true;
  }
  if (!decided) {
    // No confident observation: the window rule's fallback (no window can
    // agree), reading what it reads.
    decision = DecideWindow(cell, num_patches, 0, false);
    if (decision.source == -1) {
      read_older = true;
    } else if (decision.rule == CellRule::kPooled) {
      const int from = std::max(0, num_patches - options_.EffectiveKeepLive());
      for (int j = from; j < num_patches; ++j) {
        if (votes[j] != CellClass::kUnknown && votes[j] != CellClass::kBlocked) {
          mask |= uint64_t{1} << j;
        }
      }
    } else if (decision.source >= 0) {
      mask |= uint64_t{1} << decision.source;
    }
  }
  if (decision.cls == CellClass::kUnknown) {
    decision.cls = decision.source == -1 ? older_class
                   : decision.source >= 0 ? votes[decision.source]
                                          : CellClass::kUnknown;
  }
  if (live_mask != nullptr) *live_mask = mask;
  if (older != nullptr) *older = read_older;
  return decision;
}

KofNRender::Decision KofNRender::DecideWindow(const int cell,
                                              const int num_patches,
                                              const int first,
                                              const bool ignore_older) const {
  const int m = live_.size();
  const int n = options_.window_n;
  const int k = options_.window_k;
  const CellClass* const votes = &votes_[static_cast<size_t>(cell) * m];
  // Last window that reached K, its class and its last patch. Blocked has
  // the lowest precedence (with K > N / 2 two classes cannot both reach K).
  CellClass agreed = CellClass::kUnknown;
  int agreed_end = -1;
  int num_occupied = 0;
  int num_free = 0;
  int num_blocked = 0;
  for (int j = first; j < num_patches; ++j) {
    num_occupied += votes[j] == CellClass::kOccupied;
    num_free += votes[j] == CellClass::kFree;
    num_blocked += votes[j] == CellClass::kBlocked;
    if (j - n >= first) {
      num_occupied -= votes[j - n] == CellClass::kOccupied;
      num_free -= votes[j - n] == CellClass::kFree;
      num_blocked -= votes[j - n] == CellClass::kBlocked;
    }
    if (num_blocked >= k) {
      agreed = CellClass::kBlocked;
      agreed_end = j;
    }
    if (num_occupied >= k) {
      agreed = CellClass::kOccupied;
      agreed_end = j;
    }
    if (num_free >= k) {
      agreed = CellClass::kFree;
      agreed_end = j;
    }
  }
  // Oldest patch from 'from' on that is confident about the cell, else the
  // oldest that knows it, else -2.
  const auto fill = [&](const int from_patch) {
    const int from = std::max(from_patch, first);
    for (int j = from; j < num_patches; ++j) {
      if (IsConfidentClass(votes[j])) return j;
    }
    for (int j = from; j < num_patches; ++j) {
      if (votes[j] != CellClass::kUnknown && votes[j] != CellClass::kBlocked) {
        return j;
      }
    }
    return -2;
  };
  const bool older_known = !ignore_older && older_layer_[cell] >= 0;
  const CellClass older_class = ClassifyGray(older_gray_[cell]);
  Decision decision;
  if (agreed == CellClass::kOccupied || agreed == CellClass::kFree) {
    if (older_known && older_class == agreed) {
      decision.source = -1;
      decision.rule = CellRule::kOlder;
    } else {
      for (int j = first; j < num_patches && decision.source < 0; ++j) {
        if (votes[j] == agreed) decision.source = j;
      }
      decision.rule = CellRule::kChanged;
    }
  } else {
    // Blocked state: by the last window reaching K, or held by the older map.
    int from = -1;
    if (agreed == CellClass::kBlocked) {
      from = agreed_end + 1;
      decision.blocked_key = agreed_end;
    }
    if (!older_known && !older_blocked_from_.empty() &&
        older_blocked_from_[cell] >= 0 && older_blocked_from_[cell] > from) {
      from = older_blocked_from_[cell];
      decision.blocked_key = m + older_blocked_group_[cell];
    }
    if (from >= 0) {
      decision.source = fill(from);
      decision.rule =
          decision.source >= 0 ? CellRule::kFilled : CellRule::kBlocked;
    } else if (older_known) {
      decision.source = -1;
      decision.rule = CellRule::kOlder;
    } else {
      if (options_.pooled_fill) {
        decision.source = PooledSupplier(cell, num_patches, first);
        if (decision.source >= 0) decision.rule = CellRule::kPooled;
      }
      if (decision.source < 0) {
        decision.source = fill(0);
        if (decision.source >= 0) decision.rule = CellRule::kFilled;
      }
    }
  }
  decision.cls = decision.source == -1 ? older_class
                 : decision.source >= 0 ? votes[decision.source]
                                        : CellClass::kUnknown;
  return decision;
}

int KofNRender::PooledSupplier(const int cell, const int num_patches,
                               const int first_patch) const {
  const int m = live_.size();
  const CellClass* const votes = &votes_[static_cast<size_t>(cell) * m];
  const int first =
      std::max(first_patch, num_patches - options_.EffectiveKeepLive());
  const auto has_data = [](const CellClass c) {
    return c != CellClass::kUnknown && c != CellClass::kBlocked;
  };
  float pooled = 0.f;
  int count = 0;
  for (int j = first; j < num_patches; ++j) {
    if (!has_data(votes[j])) continue;
    pooled += GrayToLogOdds(live_gray_[j][cell]);
    ++count;
  }
  if (count == 0) return -2;
  const CellClass cls = PooledClass(pooled);
  if (!IsConfidentClass(cls)) return -2;
  for (int j = num_patches - 1; j >= first; --j) {
    if (votes[j] == cls) return j;
  }
  // No patch has the pooled class alone: the one furthest toward it, the
  // newest on ties.
  const float sign = cls == CellClass::kOccupied ? 1.f : -1.f;
  int best = -2;
  float best_value = -std::numeric_limits<float>::infinity();
  for (int j = first; j < num_patches; ++j) {
    if (!has_data(votes[j])) continue;
    const float value = sign * GrayToLogOdds(live_gray_[j][cell]);
    if (value >= best_value) {
      best_value = value;
      best = j;
    }
  }
  return best;
}

void KofNRender::ComputeBlocked(const int j) {
  const RenderGrid& grid = options_.grid;
  const int num_cells = grid.num_cells();
  blocked_[j].assign(num_cells, 0);
  const std::vector<uint32_t>& keys = ray_keys_[j];
  if (keys.empty()) return;
  // Free cells of the render without patch j and the patches after it.
  std::vector<uint8_t> free(num_cells, 0);
  for (int cell = 0; cell < num_cells; ++cell) {
    free[cell] = DecideCell(cell, j).cls == CellClass::kFree;
  }
  const std::vector<uint8_t>& own = live_gray_[j];
  const double max_cells = options_.blocked_max_depth / grid.resolution;
  for (const uint32_t key : keys) {
    const int cell = key / kDirectionBins;
    if (!free[cell]) continue;
    ++num_rays_walked_;
    const double angle =
        (key % kDirectionBins + 0.5) * 2. * M_PI / kDirectionBins - M_PI;
    const double dx = std::cos(angle);
    const double dy = std::sin(angle);
    // Grid traversal from the end cell's centre; y (rows) grows upwards here.
    int x = cell % grid.width;
    int y = grid.height - 1 - cell / grid.width;
    const int step_x = dx > 0 ? 1 : -1;
    const int step_y = dy > 0 ? 1 : -1;
    const double inf = std::numeric_limits<double>::infinity();
    const double delta_x = dx != 0. ? 1. / std::abs(dx) : inf;
    const double delta_y = dy != 0. ? 1. / std::abs(dy) : inf;
    double next_x = 0.5 * delta_x;
    double next_y = 0.5 * delta_y;
    while (true) {
      double t;
      if (next_x < next_y) {
        t = next_x;
        next_x += delta_x;
        x += step_x;
      } else {
        t = next_y;
        next_y += delta_y;
        y += step_y;
      }
      if (t > max_cells) break;
      if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) break;
      const int next = (grid.height - 1 - y) * grid.width + x;
      if (!free[next]) break;
      if (own[next] == kUnknownGray) blocked_[j][next] = 1;
    }
  }
}

void KofNRender::ComputeAge() {
  for (SubmapSamples& samples : submaps_) {
    const int t = samples.trajectory_index;
    const std::vector<bool>& suppressed = trajectories_[t].suppressed;
    samples.confirmed_time = samples.time;
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      const int cell = samples.cell[i];
      if (winner_[cell] != t) continue;
      if (!suppressed.empty() && suppressed[cell]) continue;
      samples.confirmed_time =
          std::max(samples.confirmed_time, confirmation_[cell]);
    }
  }
  for (const SubmapSamples& samples : submaps_) {
    const int t = samples.trajectory_index;
    const std::vector<bool>& suppressed = trajectories_[t].suppressed;
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      const int cell = samples.cell[i];
      if (winner_[cell] != t) continue;
      if (!suppressed.empty() && suppressed[cell]) continue;
      time_[cell] = std::max(time_[cell], samples.confirmed_time);
    }
  }
}

std::string KofNRender::Summary() const {
  const int num_cells = options_.grid.num_cells();
  int known = 0, from_base = 0, from_settled = 0, from_patches = 0;
  int changed = 0, filled = 0, pending_occupied = 0, pending_free = 0,
      pending_any = 0, confident = 0;
  for (int cell = 0; cell < num_cells; ++cell) {
    if (pending_[cell] & 1) ++pending_occupied;
    if (pending_[cell] & 2) ++pending_free;
    if (pending_[cell]) ++pending_any;
    if (winner_[cell] < 0) continue;
    ++known;
    if (IsConfidentClass(ClassifyGray(gray_[cell]))) ++confident;
    const MergeMetadata::Role role =
        trajectories_[winner_[cell]].metadata.role();
    from_base += role == MergeMetadata::BASE;
    from_settled += role == MergeMetadata::SETTLED;
    from_patches += role == MergeMetadata::PATCH;
    changed += rule_[cell] == CellRule::kChanged;
    filled += rule_[cell] == CellRule::kFilled;
  }
  std::ostringstream out;
  out << "window_n=" << options_.window_n << "\n"
      << "window_k=" << options_.window_k << "\n"
      << "trajectories=" << trajectories_.size() << "\n"
      << "patches=" << live_.size() << "\n"
      << "submaps_rendered=" << submaps_.size() << "\n"
      << "known_cells=" << known << "\n"
      << "confident_cells=" << confident << "\n"
      << "cells_from_base=" << from_base << "\n"
      << "cells_from_settled=" << from_settled << "\n"
      << "cells_from_patches=" << from_patches << "\n"
      << "cells_changed_vs_older=" << changed << "\n"
      << "cells_filled=" << filled << "\n"
      << "pending_cells=" << pending_any << "\n"
      << "pending_occupied=" << pending_occupied << "\n"
      << "pending_free=" << pending_free << "\n";
  std::map<int, int> cells_per_trajectory;
  for (int cell = 0; cell < num_cells; ++cell) {
    if (winner_[cell] >= 0) ++cells_per_trajectory[winner_[cell]];
  }
  for (size_t t = 0; t < trajectories_.size(); ++t) {
    const Trajectory& trajectory = trajectories_[t];
    const auto it = cells_per_trajectory.find(t);
    out << "trajectory_" << trajectory.trajectory_id << "="
        << RoleName(trajectory.metadata.role()) << ","
        << trajectory.metadata.sequence() << ","
        << (trajectory.metadata.traversal_id().empty()
                ? "-"
                : trajectory.metadata.traversal_id())
        << ",submaps=" << trajectory.num_submaps_rendered
        << ",cells=" << (it == cells_per_trajectory.end() ? 0 : it->second)
        << "\n";
  }
  // Evidence layers (Phase 5), after the lines above so that those stay as
  // they were.
  const auto histogram = [&](const std::vector<uint8_t>& layer,
                             const bool known_only) {
    std::map<int, int> counts;
    for (int cell = 0; cell < num_cells; ++cell) {
      if (known_only && winner_[cell] < 0) continue;
      ++counts[layer[cell]];
    }
    std::string text;
    for (const auto& entry : counts) {
      absl::StrAppend(&text, text.empty() ? "" : ",", entry.first, ":",
                      entry.second);
    }
    return text;
  };
  int blocked_any = 0, blocked_rule = 0, retired = 0, filled_after_blocked = 0,
      older_blocked = 0, blocked_state = 0;
  for (int cell = 0; cell < num_cells; ++cell) {
    blocked_any += blocked_count_[cell] > 0;
    blocked_rule += rule_[cell] == CellRule::kBlocked;
    retired += rule_[cell] == CellRule::kRetired;
    blocked_state += blocked_until_[cell] >= 0;
    filled_after_blocked +=
        blocked_until_[cell] >= 0 && rule_[cell] == CellRule::kFilled;
    older_blocked +=
        !older_blocked_from_.empty() && older_blocked_from_[cell] >= 0;
  }
  int num_stored = 0;
  for (const bool stored : blocked_stored_) num_stored += stored;
  out << "retire_c=" << options_.retire_c << "\n"
      << "keep_live=" << options_.EffectiveKeepLive() << "\n"
      << "blocked_votes=" << (options_.blocked_votes ? 1 : 0) << "\n"
      << "blocked_max_depth=" << options_.blocked_max_depth << "\n"
      << "observed_hist=" << histogram(observed_, false) << "\n"
      << "observed_hist_known=" << histogram(observed_, true) << "\n"
      << "confirmed_hist_known=" << histogram(confirmed_, true) << "\n"
      << "blocked_hist=" << histogram(blocked_count_, false) << "\n"
      << "cells_blocked_any=" << blocked_any << "\n"
      << "cells_blocked_state=" << blocked_state << "\n"
      << "cells_blocked_rule=" << blocked_rule << "\n"
      << "cells_filled_after_blocked=" << filled_after_blocked << "\n"
      << "cells_older_blocked=" << older_blocked << "\n"
      << "cells_retired=" << retired << "\n"
      << "blocked_patches_stored=" << num_stored << "\n"
      << "ray_nodes=" << num_ray_nodes_ << "\n"
      << "ray_nodes_gated=" << num_ray_nodes_gated_ << "\n"
      << "ray_points=" << num_ray_points_ << "\n"
      << "rays_walked=" << num_rays_walked_ << "\n";
  if (options_.pooled_fill) {
    int pooled = 0;
    for (int cell = 0; cell < num_cells; ++cell) {
      pooled += rule_[cell] == CellRule::kPooled;
    }
    out << "pooled_fill=1\n"
        << "cells_pooled=" << pooled << "\n";
  }
  for (size_t j = 0; j < live_.size(); ++j) {
    int cells = 0;
    for (const uint8_t b : blocked_[j]) cells += b;
    out << "blocked_" << trajectories_[live_[j]].metadata.sequence() << "="
        << cells << (blocked_stored_[j] ? ",stored" : ",computed")
        << ",ray_keys=" << ray_keys_[j].size() << "\n";
  }
  return out.str();
}

}  // namespace io
}  // namespace cartographer
