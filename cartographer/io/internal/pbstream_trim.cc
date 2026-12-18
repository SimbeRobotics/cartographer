/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_trim.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "cartographer/io/file_writer.h"
#include "cartographer/io/image.h"
#include "cartographer/io/internal/pbstream_rewrite.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/mapping/2d/map_limits.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

DECLARE_string(origin);
DECLARE_string(size);
DECLARE_string(compact_summary);

// Trimmer thresholds, carving and diagnostics.
DEFINE_int32(trim_n, 3,
             "trim: fresher confident patches that make a cell stale.");
DEFINE_double(trim_min_share, 0.,
              "trim: when > 0, delete a submap whole once this share of its "
              "confident cells is covered (replaces -trim_min_area; the newest "
              "-trim_n patches stay whole).");
DEFINE_double(trim_min_area, 0.,
              "trim: a submap with fewer needed cells than this area (m^2) is "
              "deleted; 0 deletes submaps without needed cells.");
DEFINE_bool(
    trim_blocked, true,
    "trim: a fresher patch blocked at a cell counts like a confident one.");
DEFINE_bool(trim_carve, false, "trim: clear stale cells from kept submaps.");
DEFINE_string(trim_cell_layer, "",
              "trim: PNG, 1 where every deleted submap sampling the cell was "
              "covered there, 2 where one was not.");
DEFINE_string(trim_submap_csv, "",
              "trim: needed and stale cells per submap (requires -debug).");

namespace cartographer {
namespace io {

using mapping::SubmapId;

std::string TrimPbstream(const KofNOptions& options,
                         const std::string& input_filename,
                         const std::string& output_filename,
                         const TrimOptions& trim) {
  CHECK_GE(trim.n, 1);
  ProtoStreamReader reader(input_filename);
  const KofNRender render(options, &reader);
  const auto& trajectories = render.trajectories();
  const int m = render.live().size();
  const int num_cells = options.grid.num_cells();
  const RenderGrid& grid = options.grid;

  // Per cell: live index of the n-th freshest patch confident (or, with
  // 'blocked', blocked) there; -1 if fewer than n. A patch j is needed at a
  // cell where it is confident and j >= that index; it is stale where
  // j < that index. The older map (live index -1) likewise.
  std::vector<int16_t> nth(num_cells, -1);
  for (int cell = 0; cell < num_cells; ++cell) {
    int count = 0;
    for (int k = m - 1; k >= 0; --k) {
      if (IsConfidentClass(render.vote(cell, k)) ||
          (trim.blocked && render.blocked(k)[cell] != 0)) {
        if (++count == trim.n) {
          nth[cell] = k;
          break;
        }
      }
    }
  }
  const auto confident = [&](const int t, const int cell) {
    const int j = trajectories[t].live_index;
    if (j >= 0) return IsConfidentClass(render.vote(cell, j));
    return render.older_layer()[cell] == t &&
           IsConfidentClass(ClassifyGray(render.older_gray()[cell]));
  };
  // Observation rule: the traversals the render reads at each cell.
  std::vector<uint64_t> read_mask;
  std::vector<uint8_t> read_older;
  std::map<int, int64_t> read_hist;
  if (options.obs_rule) {
    read_mask.assign(num_cells, 0);
    read_older.assign(num_cells, 0);
    for (int cell = 0; cell < num_cells; ++cell) {
      bool older = false;
      render.ObsRead(cell, &read_mask[cell], &older);
      read_older[cell] = older;
      ++read_hist[__builtin_popcountll(read_mask[cell]) + (older ? 1 : 0)];
    }
  }
  const auto read = [&](const int t, const int cell) {
    const int j = trajectories[t].live_index;
    if (j >= 0) return ((read_mask[cell] >> j) & 1) != 0;
    return read_older[cell] != 0 && render.older_layer()[cell] == t;
  };
  // With the share bar, coverage is always counted (n fresher confident
  // patches), also under the observation rule.
  const bool by_read = options.obs_rule && trim.min_share <= 0.;
  const auto stale = [&](const int t, const int cell) {
    if (by_read) return !read(t, cell);
    return trajectories[t].live_index < nth[cell];
  };
  const auto needed = [&](const int t, const int cell) {
    if (by_read) return read(t, cell);
    return confident(t, cell) && !stale(t, cell);
  };
  const double cells_per_m2 = 1. / (grid.resolution * grid.resolution);
  const int64_t min_cells =
      static_cast<int64_t>(std::ceil(trim.min_area_m2 * cells_per_m2 - 1e-9));

  // Submaps the render reads, by id.
  std::map<SubmapId, int> rendered;
  for (size_t s = 0; s < render.submaps().size(); ++s) {
    rendered[render.submaps()[s].submap_id] = s;
  }
  const mapping::proto::PoseGraph pose_graph =
      DeserializePoseGraphFromFile(input_filename);
  std::map<int, int> index_of;  // Trajectory id to index into trajectories.
  for (size_t t = 0; t < trajectories.size(); ++t) {
    index_of[trajectories[t].trajectory_id] = t;
  }
  RewritePlan plan;
  std::map<std::string, int64_t> counts;
  const bool write_csv = !trim.submap_csv_filename.empty();
  std::ostringstream csv;
  if (write_csv) {
    csv << "trajectory_id,submap_index,role,live_index,samples,needed,stale,"
           "deleted"
        << (trim.min_share > 0. ? ",stale_confident" : "") << "\n";
  }
  const auto role_of = [&](const int t) {
    return trajectories[t].live_index >= 0
               ? std::string("patch")
               : RoleName(trajectories[t].metadata.role());
  };
  std::set<SubmapId> kept_rendered;
  for (const auto& trajectory : pose_graph.trajectory()) {
    const int t = index_of.at(trajectory.trajectory_id());
    for (const auto& submap : trajectory.submap()) {
      const SubmapId id{trajectory.trajectory_id(), submap.submap_index()};
      const auto it = rendered.find(id);
      int64_t samples = 0, need = 0, old = 0, old_confident = 0;
      if (it != rendered.end()) {
        const auto& sm = render.submaps()[it->second];
        if (write_csv) samples = sm.cell.size();
        for (const int cell : sm.cell) {
          need += needed(t, cell);
          if (write_csv) old += stale(t, cell);
          if (trim.min_share > 0.) {
            old_confident += stale(t, cell) && confident(t, cell);
          }
        }
      }
      bool drop;
      if (it == rendered.end()) {
        drop = true;
      } else if (trim.min_share > 0.) {
        // Confident cells: needed (not covered) plus covered.
        const bool freshest = trajectories[t].live_index >= m - trim.n;
        const int64_t confident_cells = need + old_confident;
        drop = !freshest &&
               (confident_cells == 0 ||
                static_cast<double>(old_confident) >=
                    trim.min_share * static_cast<double>(confident_cells));
      } else {
        drop = min_cells == 0 ? need == 0 : need < min_cells;
      }
      if (drop) {
        plan.drop_submaps.insert(id);
        ++counts["submaps_deleted_" + role_of(t)];
        if (it == rendered.end()) ++counts["submaps_deleted_not_rendered"];
        if (trajectories[t].live_index >= 0) {
          ++counts["submaps_deleted_patch_age_" +
                   std::to_string(m - 1 - trajectories[t].live_index)];
        }
      } else {
        ++counts["submaps_kept_" + role_of(t)];
        if (it != rendered.end()) kept_rendered.insert(id);
      }
      if (write_csv) {
        csv << id.trajectory_id << "," << id.submap_index << "," << role_of(t)
            << "," << trajectories[t].live_index << "," << samples << ","
            << need << "," << old << "," << (drop ? 1 : 0);
        if (trim.min_share > 0.) csv << "," << old_confident;
        csv << "\n";
      }
    }
  }
  if (!trim.cell_layer_filename.empty()) {
    std::vector<uint8_t> layer(num_cells, 0);
    for (const SubmapId& id : plan.drop_submaps) {
      const auto it = rendered.find(id);
      if (it == rendered.end()) continue;
      const auto& sm = render.submaps()[it->second];
      for (const int cell : sm.cell) {
        layer[cell] = std::max<uint8_t>(
            layer[cell], stale(sm.trajectory_index, cell) ? 1 : 2);
      }
    }
    Image image(grid.width, grid.height);
    for (int row = 0; row < grid.height; ++row) {
      for (int col = 0; col < grid.width; ++col) {
        const uint8_t v = layer[row * grid.width + col];
        image.SetPixel(col, row, {{v, v, v}});
      }
    }
    StreamFileWriter writer(trim.cell_layer_filename);
    image.WritePng(&writer);
    CHECK(writer.Close()) << "Could not write " << trim.cell_layer_filename;
  }
  // Trajectories left without submaps are removed whole (a merge drops
  // trajectories without submaps and nodes from the pose graph but not from
  // the options, so they cannot stay); the others are renumbered in order.
  {
    int next_id = 0;
    for (const auto& trajectory : pose_graph.trajectory()) {
      int kept_submaps = 0;
      for (const auto& submap : trajectory.submap()) {
        kept_submaps +=
            plan.drop_submaps.count(SubmapId{trajectory.trajectory_id(),
                                             submap.submap_index()}) == 0;
      }
      if (kept_submaps == 0 && trajectory.submap_size() > 0) {
        ++counts["trajectories_removed"];
        continue;
      }
      plan.new_trajectory_id[trajectory.trajectory_id()] = next_id++;
    }
  }
  // Nodes that belong to no remaining submap.
  std::map<mapping::NodeId, std::pair<int, int>> membership;  // all, dropped
  for (const auto& c : pose_graph.constraint()) {
    if (c.tag() != mapping::proto::PoseGraph::Constraint::INTRA_SUBMAP)
      continue;
    auto& entry = membership[mapping::NodeId{c.node_id().trajectory_id(),
                                             c.node_id().node_index()}];
    ++entry.first;
    entry.second += plan.drop_submaps.count(
        SubmapId{c.submap_id().trajectory_id(), c.submap_id().submap_index()});
  }
  for (const auto& entry : membership) {
    if (entry.second.first > 0 && entry.second.second == entry.second.first) {
      plan.drop_node_ids.insert(entry.first);
      ++counts["nodes_removed_" +
               role_of(index_of.at(entry.first.trajectory_id))];
    }
  }

  // Carve: clear stale cells from kept submaps (per trajectory and cell
  // across all its submaps); stale map cells a kept submap cell still
  // samples are suppressed for the trajectory.
  std::map<SubmapId, std::vector<uint8_t>> carve_marks;
  std::map<int, std::set<int>> new_suppressed;
  if (trim.carve) {
    for (const SubmapId& id : kept_rendered) {
      const auto& sm = render.submaps()[rendered.at(id)];
      const int t = sm.trajectory_index;
      std::vector<uint8_t> marks(
          *std::max_element(sm.local_index.begin(), sm.local_index.end()) + 1,
          0);
      for (size_t i = 0; i < sm.cell.size(); ++i) {
        uint8_t& mark = marks[sm.local_index[i]];
        mark = std::max<uint8_t>(mark, stale(t, sm.cell[i]) ? 1 : 2);
      }
      int64_t cleared = 0;
      for (size_t i = 0; i < sm.cell.size(); ++i) {
        if (!stale(t, sm.cell[i])) continue;
        if (marks[sm.local_index[i]] == 2) {
          new_suppressed[t].insert(sm.cell[i]);
        } else {
          ++cleared;
        }
      }
      counts["carve_samples_cleared"] += cleared;
      carve_marks[id] = std::move(marks);
    }
  }
  // Metadata: stored blocked cells for every patch, suppressed cells.
  for (size_t t = 0; t < trajectories.size(); ++t) {
    const auto& trajectory = trajectories[t];
    MergeMetadata metadata = trajectory.metadata;
    bool changed = false;
    if (trajectory.live_index >= 0 && !metadata.blocked_stored()) {
      metadata.set_blocked_stored(true);
      *metadata.mutable_compaction_grid() = grid.ToProto();
      metadata.clear_blocked_cell_delta();
      std::vector<int> cells;
      const std::vector<uint8_t>& blocked =
          render.blocked(trajectory.live_index);
      for (int cell = 0; cell < num_cells; ++cell) {
        if (blocked[cell]) cells.push_back(cell);
      }
      for (const uint32_t delta : DeltaEncode(cells)) {
        metadata.add_blocked_cell_delta(delta);
      }
      counts["blocked_cells_stored"] += cells.size();
      ++counts["blocked_patches_stored"];
      changed = true;
    }
    const auto it = new_suppressed.find(t);
    if (it != new_suppressed.end()) {
      std::set<int> cells = it->second;
      for (int cell = 0; cell < num_cells; ++cell) {
        if (!trajectory.suppressed.empty() && trajectory.suppressed[cell]) {
          cells.insert(cell);
        }
      }
      if (!grid.Equals(metadata.compaction_grid())) {
        CHECK(trajectory.live_index >= 0 ||
              metadata.suppressed_cell_delta_size() == 0)
            << "Suppressed cells of trajectory " << trajectory.trajectory_id
            << " are on another grid.";
      }
      *metadata.mutable_compaction_grid() = grid.ToProto();
      metadata.clear_suppressed_cell_delta();
      const std::vector<int> sorted(cells.begin(), cells.end());
      for (const uint32_t delta : DeltaEncode(sorted)) {
        metadata.add_suppressed_cell_delta(delta);
      }
      counts["suppressed_cells_added"] += it->second.size();
      changed = true;
    }
    if (changed) plan.metadata[trajectory.trajectory_id] = metadata;
  }
  plan.edit_submap = [&](mapping::proto::Submap* const submap) {
    const SubmapId id{submap->submap_id().trajectory_id(),
                      submap->submap_id().submap_index()};
    const auto it = carve_marks.find(id);
    if (it == carve_marks.end()) return;
    auto* const proto_grid = submap->mutable_submap_2d()->mutable_grid();
    const mapping::MapLimits limits(proto_grid->limits());
    const int num_x = limits.cell_limits().num_x_cells;
    const int num_y = limits.cell_limits().num_y_cells;
    std::vector<uint8_t> mark = it->second;
    mark.resize(proto_grid->cells_size(), 0);
    const auto kept_at = [&](const int x, const int y) {
      return x >= 0 && y >= 0 && x < num_x && y < num_y &&
             mark[y * num_x + x] == 2;
    };
    int min_x = std::numeric_limits<int>::max(), min_y = min_x, max_x = -1,
        max_y = -1;
    for (int y = 0; y < num_y; ++y) {
      for (int x = 0; x < num_x; ++x) {
        const int index = y * num_x + x;
        if (proto_grid->cells(index) == 0) continue;
        // Cleared: sampled and stale everywhere it is sampled. Unsampled
        // cells stay, as do sampled cells kept for some map cell.
        if (mark[index] == 1) {
          proto_grid->set_cells(index, 0);
          continue;
        }
        (void)kept_at;
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
      }
    }
    auto* const box = proto_grid->mutable_known_cells_box();
    if (max_x < 0) {
      box->set_min_x(0);
      box->set_min_y(0);
      box->set_max_x(-1);
      box->set_max_y(-1);
      ++counts["carved_submaps_emptied"];
      return;
    }
    box->set_min_x(min_x);
    box->set_min_y(min_y);
    box->set_max_x(max_x);
    box->set_max_y(max_y);
  };
  int64_t node_bytes_written = 0, node_bytes_dropped = 0;
  plan.node_bytes_written = &node_bytes_written;
  plan.node_bytes_dropped = &node_bytes_dropped;
  {
    ProtoStreamReader rewrite_reader(input_filename);
    ProtoStreamWriter writer(output_filename);
    RewritePbstream(plan, &rewrite_reader, &writer);
    CHECK(writer.Close()) << "Could not write " << output_filename;
  }
  counts["node_bytes_kept_raw"] = node_bytes_written;
  counts["node_bytes_removed_raw"] = node_bytes_dropped;
  if (write_csv) {
    const std::string text = csv.str();
    StreamFileWriter writer(trim.submap_csv_filename);
    writer.Write(text.data(), text.size());
    CHECK(writer.Close()) << "Could not write " << trim.submap_csv_filename;
  }
  std::ostringstream result;
  for (const auto& entry : read_hist) {
    counts["obs_cells_reading_" + std::to_string(entry.first)] = entry.second;
  }
  result << "obs_rule=" << (options.obs_rule ? 1 : 0) << "\n";
  result << "trim_n=" << trim.n << "\n"
         << "trim_min_area_m2=" << trim.min_area_m2 << "\n"
         << "trim_min_cells=" << min_cells << "\n"
         << (trim.min_share > 0.
                 ? "trim_min_share=" + std::to_string(trim.min_share) + "\n"
                 : "")
         << "trim_blocked=" << (trim.blocked ? 1 : 0) << "\n"
         << "trim_carve=" << (trim.carve ? 1 : 0) << "\n"
         << "patches=" << m << "\n"
         << "submaps_deleted=" << plan.drop_submaps.size() << "\n"
         << "nodes_removed=" << plan.drop_node_ids.size() << "\n";
  for (const auto& entry : counts) {
    result << entry.first << "=" << entry.second << "\n";
  }
  return result.str();
}

int pbstream_trim(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nTrims a merged pbstream by deleting submaps whose cells no "
        "longer hold a needed value (see TrimPbstream)."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " <input_filename> <output_filename> -origin 'x,y' -size "
        "'width,height' [-trim_n 3] [-trim_min_area 0] [-trim_blocked] "
        "[-trim_carve] [-debug -trim_submap_csv <csv>] [-compact_summary <file>] "
        "and the render's K-of-N options.";
  google::SetUsageMessage(ss.str());
  if (argc < 4 || FLAGS_origin.empty() || FLAGS_size.empty()) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_trim");
    return EXIT_FAILURE;
  }
  const KofNOptions options = BuildKofNOptionsFromFlags(
      ParseGridFlags(), /*use_observation_flags=*/true);
  TrimOptions trim;
  trim.n = FLAGS_trim_n;
  trim.min_area_m2 = FLAGS_trim_min_area;
  trim.blocked = FLAGS_trim_blocked;
  trim.carve = FLAGS_trim_carve;
  trim.min_share = FLAGS_trim_min_share;
  trim.cell_layer_filename = FLAGS_trim_cell_layer;
  trim.submap_csv_filename = FLAGS_trim_submap_csv;
  const std::string summary = TrimPbstream(options, argv[2], argv[3], trim);
  LOG(INFO) << "Trimmed \"" << argv[2] << "\" into \"" << argv[3] << "\":\n"
            << summary;
  if (!FLAGS_compact_summary.empty()) {
    StreamFileWriter writer(FLAGS_compact_summary);
    writer.Write(summary.data(), summary.size());
    CHECK(writer.Close()) << "Could not write " << FLAGS_compact_summary;
  }
  return EXIT_SUCCESS;
}

}  // namespace io
}  // namespace cartographer
