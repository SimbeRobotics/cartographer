/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_inspect.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "cartographer/common/time.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/mapping/proto/serialization.pb.h"
#include "cartographer/transform/transform.h"
#include "glog/logging.h"

namespace cartographer {
namespace io {
namespace {

using mapping::proto::PoseGraph;
using mapping::proto::SerializedData;

struct TrajStats {
  int pg_nodes = 0, pg_submaps = 0;
  int nodes = 0, nodes_with_cloud = 0, nodes_with_hi = 0, nodes_with_lo = 0,
      nodes_with_hist = 0, nodes_with_local_pose = 0;
  std::vector<int> cloud_points;
  int64_t t_min = std::numeric_limits<int64_t>::max();
  int64_t t_max = std::numeric_limits<int64_t>::min();
  int submaps = 0, submaps_2d = 0, submaps_with_grid = 0, submaps_finished = 0;
  std::map<double, int> grid_resolutions;
  std::vector<int> num_range_data;
  int imu = 0, odom = 0, fixed_frame = 0, landmark = 0, trajectory_data = 0;
};

double UnixSeconds(int64_t uts_ticks) {
  return common::ToSeconds(
             common::FromUniversal(uts_ticks).time_since_epoch()) -
         common::kUtsEpochOffsetFromUnixEpochInSeconds;
}

std::string Quantiles(std::vector<int> v) {
  if (v.empty()) return "n/a";
  std::sort(v.begin(), v.end());
  auto q = [&](double p) { return v[static_cast<size_t>(p * (v.size() - 1))]; };
  char buf[128];
  snprintf(buf, sizeof(buf), "min %d / p50 %d / max %d", q(0), q(0.5), q(1));
  return buf;
}

struct LoadedFile {
  PoseGraph pose_graph;
  std::map<std::string, int> data_counts;
};

LoadedFile LoadWithDataCounts(const std::string& name) {
  ProtoStreamReader reader(name);
  ProtoStreamDeserializer deserializer(&reader);
  LoadedFile file;
  file.pose_graph = deserializer.pose_graph();
  SerializedData proto;
  while (deserializer.ReadNextSerializedData(&proto)) {
    const auto* field =
        SerializedData::descriptor()->FindFieldByNumber(proto.data_case());
    ++file.data_counts[field ? field->name() : "unknown"];
  }
  return file;
}

struct PoseDiff {
  int matched = 0, exact = 0, missing = 0;
  double max_dt = 0, max_dr = 0;
  void Add(const transform::proto::Rigid3d& a,
           const transform::proto::Rigid3d* b) {
    if (b == nullptr) {
      ++missing;
      return;
    }
    ++matched;
    if (a.SerializeAsString() == b->SerializeAsString()) ++exact;
    const auto ra = transform::ToRigid3(a), rb = transform::ToRigid3(*b);
    max_dt = std::max(max_dt, (ra.translation() - rb.translation()).norm());
    max_dr = std::max(max_dr, ra.rotation().angularDistance(rb.rotation()));
  }
};

}  // namespace

int pbstream_facts(int argc, char* argv[]) {
  CHECK_EQ(argc, 3) << "usage: cartographer_pbstream facts <file.pbstream>";
  const char* filename = argv[2];
  ProtoStreamReader reader(filename);
  ProtoStreamDeserializer deserializer(&reader);
  printf("file: %s\nformat_version: %d\n", filename,
         static_cast<int>(deserializer.header().format_version()));

  std::map<int, TrajStats> stats;
  const auto& pg = deserializer.pose_graph();
  for (const auto& t : pg.trajectory()) {
    stats[t.trajectory_id()].pg_nodes = t.node_size();
    stats[t.trajectory_id()].pg_submaps = t.submap_size();
  }
  int intra = 0, inter_same = 0, inter_cross = 0;
  for (const auto& c : pg.constraint()) {
    if (c.tag() == PoseGraph::Constraint::INTRA_SUBMAP)
      ++intra;
    else if (c.node_id().trajectory_id() == c.submap_id().trajectory_id())
      ++inter_same;
    else
      ++inter_cross;
  }
  printf("trajectory_builder_options: %d\n",
         deserializer.all_trajectory_builder_options()
             .options_with_sensor_ids_size());
  printf(
      "constraints: total %d, intra_submap %d, inter_submap same-traj %d, "
      "inter_submap cross-traj %d\nlandmark_poses_in_pose_graph: %d\n",
      pg.constraint_size(), intra, inter_same, inter_cross,
      pg.landmark_poses_size());

  SerializedData proto;
  while (deserializer.ReadNextSerializedData(&proto)) {
    switch (proto.data_case()) {
      case SerializedData::kNode: {
        const auto& n = proto.node();
        auto& s = stats[n.node_id().trajectory_id()];
        ++s.nodes;
        const auto& d = n.node_data();
        s.t_min = std::min<int64_t>(s.t_min, d.timestamp());
        s.t_max = std::max<int64_t>(s.t_max, d.timestamp());
        if (d.filtered_gravity_aligned_point_cloud().num_points() > 0 ||
            d.filtered_gravity_aligned_point_cloud().point_data_size() > 0) {
          ++s.nodes_with_cloud;
          s.cloud_points.push_back(
              d.filtered_gravity_aligned_point_cloud().num_points());
        }
        if (d.high_resolution_point_cloud().num_points() > 0) ++s.nodes_with_hi;
        if (d.low_resolution_point_cloud().num_points() > 0) ++s.nodes_with_lo;
        if (d.rotational_scan_matcher_histogram_size() > 0) ++s.nodes_with_hist;
        if (d.has_local_pose()) ++s.nodes_with_local_pose;
        break;
      }
      case SerializedData::kSubmap: {
        const auto& sm = proto.submap();
        auto& s = stats[sm.submap_id().trajectory_id()];
        ++s.submaps;
        if (sm.has_submap_2d()) {
          ++s.submaps_2d;
          if (sm.submap_2d().finished()) ++s.submaps_finished;
          s.num_range_data.push_back(sm.submap_2d().num_range_data());
          if (sm.submap_2d().has_grid()) {
            ++s.submaps_with_grid;
            ++s.grid_resolutions[sm.submap_2d().grid().limits().resolution()];
          }
        }
        break;
      }
      case SerializedData::kImuData:
        ++stats[proto.imu_data().trajectory_id()].imu;
        break;
      case SerializedData::kOdometryData:
        ++stats[proto.odometry_data().trajectory_id()].odom;
        break;
      case SerializedData::kFixedFramePoseData:
        ++stats[proto.fixed_frame_pose_data().trajectory_id()].fixed_frame;
        break;
      case SerializedData::kLandmarkData:
        ++stats[proto.landmark_data().trajectory_id()].landmark;
        break;
      case SerializedData::kTrajectoryData:
        ++stats[proto.trajectory_data().trajectory_id()].trajectory_data;
        break;
      default:
        break;
    }
  }
  CHECK(reader.eof());

  for (const auto& [id, s] : stats) {
    printf("trajectory %d:\n", id);
    printf("  pose_graph: nodes %d, submaps %d\n", s.pg_nodes, s.pg_submaps);
    printf(
        "  serialized: nodes %d, submaps %d (2d %d, with grid %d, finished "
        "%d)\n",
        s.nodes, s.submaps, s.submaps_2d, s.submaps_with_grid,
        s.submaps_finished);
    for (const auto& [r, c] : s.grid_resolutions)
      printf("  grid resolution %.4f: %d submaps\n", r, c);
    printf("  submap num_range_data: %s\n",
           Quantiles(s.num_range_data).c_str());
    if (s.nodes > 0) {
      printf("  node time: %.3f .. %.3f unix s, span %.1f s\n",
             UnixSeconds(s.t_min), UnixSeconds(s.t_max),
             UnixSeconds(s.t_max) - UnixSeconds(s.t_min));
    }
    printf("  nodes with non-empty filtered_gravity_aligned_point_cloud: %d / %d\n",
           s.nodes_with_cloud, s.nodes);
    printf("  filtered cloud num_points: %s\n",
           Quantiles(s.cloud_points).c_str());
    printf(
        "  nodes with high_res cloud %d, low_res cloud %d, histogram %d, "
        "local_pose %d\n",
        s.nodes_with_hi, s.nodes_with_lo, s.nodes_with_hist,
        s.nodes_with_local_pose);
    printf(
        "  sensor data: imu %d, odometry %d, fixed_frame %d, landmark %d, "
        "trajectory_data %d\n",
        s.imu, s.odom, s.fixed_frame, s.landmark, s.trajectory_data);
  }
  return 0;
}

int pbstream_first_pose(int argc, char* argv[]) {
  CHECK_EQ(argc, 3)
      << "usage: cartographer_pbstream first-pose <file.pbstream>";
  const auto pose_graph = DeserializePoseGraphFromFile(argv[2]);
  for (const auto& t : pose_graph.trajectory()) {
    const auto n0 =
        transform::Project2D(transform::ToRigid3(t.node(0).pose()));
    const auto s0 =
        transform::Project2D(transform::ToRigid3(t.submap(0).pose()));
    double x0 = std::numeric_limits<double>::max(), y0 = x0, x1 = -x0, y1 = -x0;
    for (const auto& n : t.node()) {
      x0 = std::min(x0, n.pose().translation().x());
      x1 = std::max(x1, n.pose().translation().x());
      y0 = std::min(y0, n.pose().translation().y());
      y1 = std::max(y1, n.pose().translation().y());
    }
    printf(
        "traj %d node0 %d: %.6f %.6f %.8f  submap0: %.6f %.6f %.8f  nodes x "
        "[%.2f, %.2f] y [%.2f, %.2f]\n",
        t.trajectory_id(), t.node(0).node_index(), n0.translation().x(),
        n0.translation().y(), n0.rotation().angle(), s0.translation().x(),
        s0.translation().y(), s0.rotation().angle(), x0, x1, y0, y1);
  }
  return 0;
}

int pbstream_posediff(int argc, char* argv[]) {
  CHECK_GE(argc, 4) << "usage: cartographer_pbstream posediff A B [a:b ...]";
  const LoadedFile a = LoadWithDataCounts(argv[2]),
                   b = LoadWithDataCounts(argv[3]);
  std::map<int, int> traj_map;
  for (int i = 4; i < argc; ++i) {
    int ta, tb;
    CHECK_EQ(sscanf(argv[i], "%d:%d", &ta, &tb), 2) << argv[i];
    traj_map[ta] = tb;
  }
  if (traj_map.empty()) {
    for (const auto& t : a.pose_graph.trajectory())
      traj_map[t.trajectory_id()] = t.trajectory_id();
  }
  printf("A: %s\nB: %s\n", argv[2], argv[3]);
  printf("pose graph bytes identical: %s\n",
         a.pose_graph.SerializeAsString() == b.pose_graph.SerializeAsString()
             ? "yes"
             : "no");
  std::map<int, const mapping::proto::Trajectory*> tb_by_id;
  for (const auto& t : b.pose_graph.trajectory()) tb_by_id[t.trajectory_id()] = &t;

  // Constraints of B, keyed by bytes, for exact-match lookup.
  std::multiset<std::string> b_constraints;
  std::map<int, std::pair<int, int>> b_constraint_counts;  // node traj -> intra, inter
  for (const auto& c : b.pose_graph.constraint()) {
    b_constraints.insert(c.SerializeAsString());
    auto& n = b_constraint_counts[c.node_id().trajectory_id()];
    (c.tag() == PoseGraph::Constraint::INTRA_SUBMAP ? n.first : n.second)++;
  }

  for (const auto& ta : a.pose_graph.trajectory()) {
    if (!traj_map.count(ta.trajectory_id())) continue;
    const int idb = traj_map.at(ta.trajectory_id());
    CHECK(tb_by_id.count(idb)) << "B has no trajectory " << idb;
    const auto& tb = *tb_by_id.at(idb);
    std::map<int, const transform::proto::Rigid3d*> bn, bs;
    for (const auto& n : tb.node()) bn[n.node_index()] = &n.pose();
    for (const auto& s : tb.submap()) bs[s.submap_index()] = &s.pose();
    PoseDiff dn, ds;
    int ts_mismatch = 0;
    for (const auto& n : ta.node()) {
      dn.Add(n.pose(),
             bn.count(n.node_index()) ? bn.at(n.node_index()) : nullptr);
    }
    std::map<int, int64_t> bt;
    for (const auto& n : tb.node()) bt[n.node_index()] = n.timestamp();
    for (const auto& n : ta.node()) {
      if (bt.count(n.node_index()) && bt.at(n.node_index()) != n.timestamp())
        ++ts_mismatch;
    }
    for (const auto& s : ta.submap()) {
      ds.Add(s.pose(),
             bs.count(s.submap_index()) ? bs.at(s.submap_index()) : nullptr);
    }
    int intra = 0, inter = 0, found = 0;
    for (auto c : a.pose_graph.constraint()) {
      if (c.node_id().trajectory_id() != ta.trajectory_id()) continue;
      (c.tag() == PoseGraph::Constraint::INTRA_SUBMAP ? intra : inter)++;
      if (!traj_map.count(c.submap_id().trajectory_id())) continue;
      c.mutable_node_id()->set_trajectory_id(idb);
      c.mutable_submap_id()->set_trajectory_id(
          traj_map.at(c.submap_id().trajectory_id()));
      auto it = b_constraints.find(c.SerializeAsString());
      if (it != b_constraints.end()) {
        ++found;
        b_constraints.erase(it);
      }
    }
    printf("traj A%d -> B%d\n", ta.trajectory_id(), idb);
    printf(
        "  nodes   A %d B %d matched %d exact %d missing %d max_dt %.3g m "
        "max_dr %.3g rad, timestamp mismatches %d\n",
        ta.node_size(), tb.node_size(), dn.matched, dn.exact, dn.missing,
        dn.max_dt, dn.max_dr, ts_mismatch);
    printf(
        "  submaps A %d B %d matched %d exact %d missing %d max_dt %.3g m "
        "max_dr %.3g rad\n",
        ta.submap_size(), tb.submap_size(), ds.matched, ds.exact, ds.missing,
        ds.max_dt, ds.max_dr);
    const auto bc = b_constraint_counts[idb];
    printf(
        "  constraints (by node traj) A intra %d inter %d | B intra %d inter "
        "%d | A found exact in B %d\n",
        intra, inter, bc.first, bc.second, found);
  }
  for (const auto* f : {&a, &b}) {
    printf("%s data:", f == &a ? "A" : "B");
    for (const auto& e : f->data_counts)
      printf(" %s=%d", e.first.c_str(), e.second);
    printf("\n");
  }
  return 0;
}

}  // namespace io
}  // namespace cartographer
