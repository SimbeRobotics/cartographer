/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_render.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>

#include "absl/memory/memory.h"
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include "absl/strings/str_split.h"
#include "cartographer/common/math.h"
#include "cartographer/common/time.h"
#include "cartographer/io/file_writer.h"
#include "cartographer/io/image.h"
#include "cartographer/io/internal/pbstream_kofn.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/id.h"
#include "cartographer/mapping/submaps.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer/transform/transform.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

// Grid shared by render, trim and compact. Output paths are render-only.
DEFINE_string(origin, "",
              "Map frame 'x,y' of the bottom left corner of the rendered map.");
DEFINE_string(size, "", "Size 'width,height' of the rendered map in cells.");
DEFINE_double(resolution, 0.05, "Cell size of the rendered map in meters.");
DEFINE_string(out, "",
              "Output stem: writes <out>.pgm, <out>.yaml, "
              "<out>_age.png and <out>_source.png.");
DEFINE_string(render_summary, "",
              "K-of-N: writes 'key=value' cell counts to this file.");

// K-of-N voting for render, trim and compact. Only render can disable it.
DEFINE_bool(k_of_n, true,
            "K-of-N render: the base and settled trajectories are the older "
            "map, patches vote (see KofNRender). With =false, the freshest "
            "trajectory wins (Phase 1/2 render).");
DEFINE_int32(window_n, 3, "K-of-N: number of most recent patches (N).");
DEFINE_int32(window_k, 2, "K-of-N: votes needed to change a cell (K).");
DEFINE_int32(retire_c, 0,
             "K-of-N: a cell confirmed by at least this many of the newest "
             "-keep_live patches is supplied by the newest of them, even where "
             "the older map agrees. 0 = off.");
DEFINE_int32(keep_live, 0,
             "K-of-N: patches that stay live when compacting (compact settles "
             "the others); also the patches -retire_c counts. 0 = -window_n.");
DEFINE_bool(pooled_fill, false,
            "K-of-N: where the older map does not know a cell and no window "
            "reached K, a confident log-odds pool of the newest -keep_live "
            "patches with data there picks the supplier (rule 6), before the "
            "fill rule.");
DECLARE_bool(include_unfinished_submaps);

// Experimental blocked rays for render, trim and compact.
DEFINE_bool(blocked_votes, false,
            "K-of-N: blocked is a third class in the vote; a cell whose last "
            "window reaching K is blocked renders unknown unless a later patch "
            "knows it. The blocked layer is written either way.");
DEFINE_double(blocked_max_depth, 2.0,
              "K-of-N: how far (m) past a point that lands in free space the "
              "ray continues through free cells to mark blocked cells.");

// Experimental observation rule for render and trim only.
DEFINE_bool(obs_rule, false,
            "K-of-N: decide each cell by the observation rule (see "
            "KofNOptions::obs_rule) instead of the vote windows.");
DEFINE_int32(
    obs_blocked_min, 2,
    "K-of-N, with -obs_rule: blocked observations that decide a cell.");

// Render-only diagnostics and compositing.
DEFINE_string(
    depth_csv, "",
    "K-of-N: writes per live-patch submap its confident cells and how "
    "many of them at least 3 / 4 newer live patches show confidently "
    "(any class) and in its own class (requires -debug).");
DEFINE_string(trimmer_csv, "",
              "K-of-N: writes per submap the cells where it is among the N "
              "freshest (stock overlapping-submaps trimmer: N = 1, 3 freshest "
              "submaps, any known cell; per traversal: N = 3, 4 freshest "
              "trajectories, confident cells; and the same with a fresher "
              "blocked patch counting). For files never compacted "
              "(requires -debug).");
DEFINE_bool(composite_within_trajectory, true,
            "Combine the submaps of one trajectory as the stock map painter "
            "does and apply the freshness rule between trajectories only. "
            "With =false, the freshest submap wins inside a trajectory too.");
DEFINE_string(skip_submaps, "",
              "File of submaps not to render, one 'trajectory_id submap_index' "
              "per line; '#' starts a comment.");

namespace cartographer {
namespace io {
namespace {

struct SubmapRecord {
  int trajectory_id;
  int64_t time;
};

bool IsConfident(const uint8_t gray) {
  const double occupancy = (255. - gray) / 255.;
  return occupancy > 0.65 || occupancy < 0.196;
}

// What currently wins a cell. 'order' breaks ties in 'time'.
struct Candidate {
  int64_t time = -1;
  int order = -1;
  int trajectory_id = -1;
  uint8_t gray = kUnknownGray;
};

class CellWinners {
 public:
  explicit CellWinners(const int num_cells)
      : known_(num_cells), confident_(num_cells) {}

  void Offer(const int cell, const Candidate& candidate) {
    if (Fresher(candidate, known_[cell])) known_[cell] = candidate;
    if (IsConfident(candidate.gray) && Fresher(candidate, confident_[cell])) {
      confident_[cell] = candidate;
    }
  }

  const Candidate& Winner(const int cell) const {
    return confident_[cell].order >= 0 ? confident_[cell] : known_[cell];
  }

 private:
  static bool Fresher(const Candidate& a, const Candidate& b) {
    return b.order < 0 || a.time > b.time ||
           (a.time == b.time && a.order > b.order);
  }

  std::vector<Candidate> known_;
  std::vector<Candidate> confident_;
};

// Stock composite of the submaps of one trajectory, flushed into the winners
// when the next trajectory starts.
class TrajectoryComposite {
 public:
  explicit TrajectoryComposite(const int num_cells)
      : gray_(num_cells, kBackgroundGray), time_(num_cells, -1) {}

  void Paint(const int trajectory_id, const int cell, const TexturePixel& pixel,
             const int64_t time, CellWinners* winners) {
    if (trajectory_id != trajectory_id_) {
      Flush(winners);
      CHECK(flushed_.insert(trajectory_id).second)
          << "Submaps of trajectory " << trajectory_id
          << " are not contiguous in the stream.";
      trajectory_id_ = trajectory_id;
    }
    gray_[cell] = PaintOver(pixel, gray_[cell]);
    time_[cell] = std::max(time_[cell], time);
    touched_.push_back(cell);
  }

  void Flush(CellWinners* winners) {
    for (const int cell : touched_) {
      if (time_[cell] < 0) continue;
      winners->Offer(cell, Candidate{time_[cell], trajectory_id_,
                                     trajectory_id_, KnownGray(gray_[cell])});
      gray_[cell] = kBackgroundGray;
      time_[cell] = -1;
    }
    touched_.clear();
  }

 private:
  int trajectory_id_ = -1;
  std::set<int> flushed_;
  std::vector<uint8_t> gray_;
  std::vector<int64_t> time_;
  std::vector<int> touched_;
};

// Freshest node time per submap from INTRA_SUBMAP membership.
std::map<mapping::SubmapId, SubmapRecord> ComputeSubmapRecords(
    const mapping::proto::PoseGraph& pose_graph) {
  std::map<mapping::NodeId, int64_t> node_times;
  std::map<int, int64_t> trajectory_end_times;
  std::map<mapping::SubmapId, SubmapRecord> records;
  for (const auto& trajectory : pose_graph.trajectory()) {
    int64_t& end_time = trajectory_end_times[trajectory.trajectory_id()];
    end_time = -1;
    for (const auto& node : trajectory.node()) {
      node_times[mapping::NodeId{trajectory.trajectory_id(),
                                 node.node_index()}] = node.timestamp();
      end_time = std::max(end_time, node.timestamp());
    }
    for (const auto& submap : trajectory.submap()) {
      records[mapping::SubmapId{trajectory.trajectory_id(),
                                submap.submap_index()}] =
          SubmapRecord{trajectory.trajectory_id(), -1};
    }
  }
  for (const auto& constraint : pose_graph.constraint()) {
    if (constraint.tag() !=
        mapping::proto::PoseGraph::Constraint::INTRA_SUBMAP) {
      continue;
    }
    const auto it =
        records.find(mapping::SubmapId{constraint.submap_id().trajectory_id(),
                                       constraint.submap_id().submap_index()});
    if (it == records.end()) continue;
    it->second.time = std::max(
        it->second.time,
        node_times.at(mapping::NodeId{constraint.node_id().trajectory_id(),
                                      constraint.node_id().node_index()}));
  }
  int num_without_nodes = 0;
  for (auto& entry : records) {
    if (entry.second.time < 0) {
      // Without membership, order by submap index within the trajectory.
      entry.second.time = trajectory_end_times.at(entry.second.trajectory_id);
      ++num_without_nodes;
    }
  }
  LOG_IF(WARNING, num_without_nodes > 0)
      << num_without_nodes
      << " submaps have no INTRA_SUBMAP constraints; using the time of the "
         "last node of their trajectory.";
  return records;
}

std::set<mapping::SubmapId> ReadSkipList(const std::string& filename) {
  std::set<mapping::SubmapId> submap_ids;
  std::ifstream stream(filename);
  CHECK(stream) << "Could not open " << filename;
  std::string line;
  while (std::getline(stream, line)) {
    const std::vector<std::string> parts = absl::StrSplit(
        line.substr(0, line.find('#')), ' ', absl::SkipWhitespace());
    if (parts.empty()) continue;
    CHECK_EQ(parts.size(), 2) << "Expected 'trajectory_id submap_index' in "
                              << filename << ", got: " << line;
    submap_ids.insert(
        mapping::SubmapId{std::stoi(parts[0]), std::stoi(parts[1])});
  }
  return submap_ids;
}

double UnixSeconds(const int64_t universal_time) {
  return common::ToSeconds(
             common::FromUniversal(universal_time).time_since_epoch()) -
         common::kUtsEpochOffsetFromUnixEpochInSeconds;
}

void WritePgm(const RenderResult& result, const double resolution,
              const std::string& filename) {
  StreamFileWriter writer(filename);
  const std::string header =
      absl::StrCat("P5\n# Cartographer map; ", resolution, " m/pixel\n",
                   result.width, " ", result.height, "\n255\n");
  writer.Write(header.data(), header.size());
  writer.Write(reinterpret_cast<const char*>(result.gray.data()),
               result.gray.size());
  CHECK(writer.Close()) << "Could not write " << filename;
}

// Described only when a Phase 5 option is set, so that the yaml of a render
// with the Phase 3 options stays as it was.
std::string PhaseFiveLayers() {
  if (FLAGS_retire_c == 0 && FLAGS_keep_live == 0 && !FLAGS_blocked_votes) {
    return "";
  }
  const std::string pooled =
      FLAGS_pooled_fill
          ? "#   _rule.png    also 6 pooled (older map unknown, the pooled "
            "log-odds of the newest keep_live patches is confident).\n"
            "pooled_fill: 1\n"
          : "";
  return absl::StrCat(
      pooled,
      "#   _rule.png    also 4 blocked (unknown), 5 retired (confirmed by "
      "retire_c of the newest keep_live patches, newest supplies it).\n",
      "#   _observed.png  gray = live patches with data at the cell.\n",
      "#   _confirmed.png gray = live patches confidently agreeing with the "
      "rendered class.\n",
      "#   _blocked.png   gray = live patches blocked at the cell.\n",
      "retire_c: ", FLAGS_retire_c, "\nkeep_live: ", FLAGS_keep_live,
      "\nblocked_votes: ", FLAGS_blocked_votes ? 1 : 0,
      "\nblocked_max_depth: ", FLAGS_blocked_max_depth, "\n");
}

void WriteYaml(const RenderOptions& options, const std::string& pgm_basename,
               const int64_t age_epoch_unix, const bool k_of_n,
               const std::string& filename) {
  StreamFileWriter writer(filename);
  const std::string layers =
      k_of_n
          ? absl::StrCat(
                "#   _age.png     RGB = 24-bit minutes since age_epoch_unix "
                "of the newest last-confirmed time of the winner's submaps, "
                "plus 1; 0 = unknown.\n",
                "#   _source.png  gray = merge sequence of the winning "
                "trajectory (0 = base); 255 = unknown.\n",
                "#   _pending.png red = occupied, blue = free seen by 1..K-1 "
                "of the last N patches and not rendered.\n",
                "#   _rule.png    gray = 0 unknown, 1 older map kept, 2 changed "
                "by K of N, 3 filled where the older map was unknown.\n",
                PhaseFiveLayers(), "window_n: ", FLAGS_window_n,
                "\nwindow_k: ", FLAGS_window_k, "\n")
          : absl::StrCat(
                "#   _age.png    RGB = 24-bit minutes since age_epoch_unix of "
                "the freshest node of the winning submap, plus 1; 0 = "
                "unknown.\n",
                "#   _source.png gray = trajectory id of the winning submap; "
                "255 = unknown.\n");
  const std::string yaml = absl::StrCat(
      "image: ", pgm_basename, "\nresolution: ", options.resolution,
      "\norigin: [",
      absl::StrFormat("%.9f, %.9f", options.origin.x(), options.origin.y()),
      ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
      "# Layers beside the map, same size and origin:\n", layers,
      "age_epoch_unix: ", age_epoch_unix, "\n");
  writer.Write(yaml.data(), yaml.size());
  CHECK(writer.Close()) << "Could not write " << filename;
}

void WritePng(Image* image, const std::string& filename) {
  StreamFileWriter writer(filename);
  image->WritePng(&writer);
  CHECK(writer.Close()) << "Could not write " << filename;
}

void WriteDepthCsv(const KofNRender& render, const std::string& filename) {
  std::ostringstream csv;
  csv << "trajectory_id,submap_index,live_index,sequence,known,confident,"
         "conf_ge3,conf_ge4,agree_ge3,agree_ge4\n";
  const int m = render.live().size();
  for (const auto& samples : render.submaps()) {
    const auto& trajectory = render.trajectories()[samples.trajectory_index];
    const int j = trajectory.live_index;
    if (j < 0) continue;
    int64_t confident = 0, c3 = 0, c4 = 0, a3 = 0, a4 = 0;
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      const CellClass own =
          ClassifyGray(KnownGray(PaintOver(samples.pixel[i], kBackgroundGray)));
      if (!IsConfidentClass(own)) continue;
      ++confident;
      int conf = 0, agree = 0;
      for (int k = j + 1; k < m; ++k) {
        const CellClass vote = render.vote(samples.cell[i], k);
        conf += IsConfidentClass(vote);
        agree += vote == own;
      }
      c3 += conf >= 3;
      c4 += conf >= 4;
      a3 += agree >= 3;
      a4 += agree >= 4;
    }
    csv << samples.submap_id.trajectory_id << ","
        << samples.submap_id.submap_index << "," << j << ","
        << trajectory.metadata.sequence() << "," << samples.cell.size() << ","
        << confident << "," << c3 << "," << c4 << "," << a3 << "," << a4
        << "\n";
  }
  const std::string text = csv.str();
  StreamFileWriter writer(filename);
  writer.Write(text.data(), text.size());
  CHECK(writer.Close()) << "Could not write " << filename;
}

void WriteTrimmerCsv(const KofNRender& render, const std::string& filename) {
  const int num_cells = render.options().grid.num_cells();
  const int m = render.live().size();
  const auto& trajectories = render.trajectories();
  // Per cell: the 3 newest submap times among submaps knowing it.
  std::vector<std::array<int64_t, 3>> top(
      num_cells, {{std::numeric_limits<int64_t>::min(),
                   std::numeric_limits<int64_t>::min(),
                   std::numeric_limits<int64_t>::min()}});
  // Per cell: the older map's (base and settled) own composite gray.
  std::vector<uint8_t> older(num_cells, kBackgroundGray);
  std::vector<uint8_t> older_known(num_cells, 0);
  for (const auto& samples : render.submaps()) {
    const bool is_older = trajectories[samples.trajectory_index].older;
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      auto& t = top[samples.cell[i]];
      int64_t v = samples.time;
      for (auto& slot : t) {
        if (v > slot) std::swap(v, slot);
      }
      if (is_older) {
        older[samples.cell[i]] =
            PaintOver(samples.pixel[i], older[samples.cell[i]]);
        older_known[samples.cell[i]] = 1;
      }
    }
  }
  std::ostringstream csv;
  csv << "trajectory_id,submap_index,role,live_index,time,known,confident,"
         "s1,s3,t3,t4,t3b,t4b\n";
  for (const auto& samples : render.submaps()) {
    const auto& trajectory = trajectories[samples.trajectory_index];
    const int j = trajectory.live_index;  // -1 for the older map.
    int64_t confident = 0, s1 = 0, s3 = 0, t3 = 0, t4 = 0, t3b = 0, t4b = 0;
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      const int cell = samples.cell[i];
      int fresher = 0;
      for (const int64_t v : top[cell]) fresher += v > samples.time;
      s1 += fresher < 1;
      s3 += fresher < 3;
      if (!IsConfidentClass(ClassifyGray(
              KnownGray(PaintOver(samples.pixel[i], kBackgroundGray))))) {
        continue;
      }
      ++confident;
      int conf = 0, conf_or_blocked = 0;
      for (int k = j + 1; k < m; ++k) {
        const bool c = IsConfidentClass(render.vote(cell, k));
        conf += c;
        conf_or_blocked += c || render.blocked(k)[cell] != 0;
      }
      t3 += conf < 3;
      t4 += conf < 4;
      t3b += conf_or_blocked < 3;
      t4b += conf_or_blocked < 4;
    }
    csv << samples.submap_id.trajectory_id << ","
        << samples.submap_id.submap_index << ","
        << RoleName(trajectory.metadata.role()) << "," << j << ","
        << samples.time << "," << samples.cell.size() << "," << confident << ","
        << s1 << "," << s3 << "," << t3 << "," << t4 << "," << t3b << "," << t4b
        << "\n";
  }
  (void)older_known;
  const std::string text = csv.str();
  StreamFileWriter writer(filename);
  writer.Write(text.data(), text.size());
  CHECK(writer.Close()) << "Could not write " << filename;
}

void WriteDiagnosticLayers(const RenderResult& result, const KofNRender& render,
                           const std::string& out) {
  Image pending(result.width, result.height);
  Image rule(result.width, result.height);
  for (int row = 0; row < result.height; ++row) {
    for (int col = 0; col < result.width; ++col) {
      const int cell = row * result.width + col;
      const uint8_t bits = render.pending()[cell];
      pending.SetPixel(col, row,
                       {{static_cast<uint8_t>(bits & 1 ? 255 : 0), 0,
                         static_cast<uint8_t>(bits & 2 ? 255 : 0)}});
      const uint8_t code = static_cast<uint8_t>(render.rule()[cell]);
      rule.SetPixel(col, row, {{code, code, code}});
    }
  }
  WritePng(&pending, out + "_pending.png");
  WritePng(&rule, out + "_rule.png");
  for (const auto& layer :
       {std::make_pair("_observed.png", &render.observed()),
        std::make_pair("_confirmed.png", &render.confirmed()),
        std::make_pair("_blocked.png", &render.blocked_count())}) {
    Image image(result.width, result.height);
    for (int row = 0; row < result.height; ++row) {
      for (int col = 0; col < result.width; ++col) {
        const uint8_t count = (*layer.second)[row * result.width + col];
        image.SetPixel(col, row, {{count, count, count}});
      }
    }
    WritePng(&image, out + layer.first);
  }
}

}  // namespace

RenderResult RenderPbstream(const RenderOptions& options,
                            ProtoStreamReaderInterface* const reader) {
  CHECK_GT(options.width, 0);
  CHECK_GT(options.height, 0);
  CHECK_GT(options.resolution, 0.);
  ProtoStreamDeserializer deserializer(reader);
  const mapping::proto::PoseGraph& pose_graph = deserializer.pose_graph();
  const std::map<mapping::SubmapId, SubmapRecord> records =
      ComputeSubmapRecords(pose_graph);
  std::map<mapping::SubmapId, transform::Rigid3d> global_submap_poses;
  for (const auto& trajectory : pose_graph.trajectory()) {
    for (const auto& submap : trajectory.submap()) {
      global_submap_poses[mapping::SubmapId{trajectory.trajectory_id(),
                                            submap.submap_index()}] =
          transform::ToRigid3(submap.pose());
    }
  }
  const int num_cells = options.width * options.height;
  CellWinners winners(num_cells);
  TrajectoryComposite composite(num_cells);

  mapping::ValueConversionTables conversion_tables;
  mapping::proto::SerializedData proto;
  int num_rendered = 0;
  int num_skipped_unfinished = 0;
  int num_skipped_listed = 0;
  while (deserializer.ReadNextSerializedData(&proto)) {
    if (!proto.has_submap()) continue;
    const mapping::proto::Submap& submap_proto = proto.submap();
    if (!submap_proto.has_submap_2d() || !submap_proto.submap_2d().has_grid()) {
      continue;
    }
    if (!options.include_unfinished_submaps &&
        !submap_proto.submap_2d().finished()) {
      ++num_skipped_unfinished;
      continue;
    }
    const mapping::SubmapId submap_id{
        submap_proto.submap_id().trajectory_id(),
        submap_proto.submap_id().submap_index()};
    if (options.skip_submaps.count(submap_id) != 0) {
      ++num_skipped_listed;
      continue;
    }
    const SubmapRecord& record = records.at(submap_id);
    const int order = num_rendered++;

    const mapping::Submap2D submap(submap_proto.submap_2d(),
                                   &conversion_tables);
    const auto& grid =
        static_cast<const mapping::ProbabilityGrid&>(*submap.grid());
    const transform::Rigid2d global_from_local = transform::Project2D(
        global_submap_poses.at(submap_id) * submap.local_pose().inverse());
    const transform::Rigid2d local_from_global = global_from_local.inverse();

    // Output cells covered by the known part of the submap.
    Eigen::Array2i offset;
    mapping::CellLimits cell_limits;
    grid.ComputeCroppedLimits(&offset, &cell_limits);
    if (cell_limits.num_x_cells == 0 || cell_limits.num_y_cells == 0) continue;
    const mapping::MapLimits& limits = grid.limits();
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
        0, static_cast<int>(std::floor(
               (min_x - margin - options.origin.x()) / options.resolution)));
    const int col_end = std::min(
        options.width, static_cast<int>(std::ceil(
                           (max_x + margin - options.origin.x()) /
                           options.resolution)));
    const int row_begin = std::max(
        0, options.height - static_cast<int>(std::ceil(
                                (max_y + margin - options.origin.y()) /
                                options.resolution)));
    const int row_end = std::min(
        options.height, options.height - static_cast<int>(std::floor(
                                             (min_y - margin -
                                              options.origin.y()) /
                                             options.resolution)));

    for (int row = row_begin; row < row_end; ++row) {
      for (int col = col_begin; col < col_end; ++col) {
        const Eigen::Vector2d global(
            options.origin.x() + (col + 0.5) * options.resolution,
            options.origin.y() +
                (options.height - row - 0.5) * options.resolution);
        const Eigen::Array2i cell_index =
            limits.GetCellIndex((local_from_global * global).cast<float>());
        if (!grid.IsKnown(cell_index)) continue;
        const TexturePixel pixel =
            ToTexturePixel(grid.GetProbability(cell_index));
        const int cell = row * options.width + col;
        if (options.composite_within_trajectory) {
          composite.Paint(record.trajectory_id, cell, pixel, record.time,
                          &winners);
        } else {
          winners.Offer(cell, Candidate{record.time, order,
                                        record.trajectory_id,
                                        KnownGray(PaintOver(
                                            pixel, kBackgroundGray))});
        }
      }
    }
  }
  composite.Flush(&winners);
  CHECK(reader->eof());
  LOG(INFO) << "Rendered " << num_rendered << " submaps, skipped "
            << num_skipped_unfinished << " unfinished and "
            << num_skipped_listed << " listed.";

  RenderResult result{options.width, options.height,
                      std::vector<uint8_t>(num_cells, kUnknownGray),
                      std::vector<int64_t>(num_cells, -1),
                      std::vector<int>(num_cells, -1)};
  for (int cell = 0; cell < num_cells; ++cell) {
    const Candidate& winner = winners.Winner(cell);
    if (winner.order < 0) continue;
    result.gray[cell] = winner.gray;
    result.time[cell] = winner.time;
    result.trajectory_id[cell] = winner.trajectory_id;
  }
  return result;
}

int pbstream_render(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nRenders the 2D submaps of a pbstream into a ROS map (pgm + yaml) "
        "at a given origin, size and resolution in the map frame, plus an age "
        "layer and a source layer. The submaps of each trajectory are "
        "composited as the stock map painter does. By default the base and "
        "settled trajectories form the older map and patches vote K-of-N "
        "(also writes _pending.png and _rule.png); with -k_of_n=false, per "
        "cell the freshest trajectory that is confident about the cell wins, "
        "else the freshest that knows it."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " <input_filename> -origin 'x,y' -size 'width,height' -out <stem> "
        "[-resolution 0.05] [-include_unfinished_submaps=false] "
        "[-composite_within_trajectory=false] [-skip_submaps <file>] "
        "[-k_of_n=false] [-window_n 3] [-window_k 2] [-render_summary <file>] "
        "[-retire_c 0] [-keep_live 0] [-blocked_votes] "
        "[-blocked_max_depth 2.0]";
  google::SetUsageMessage(ss.str());

  if (argc < 3 || FLAGS_origin.empty() || FLAGS_size.empty() ||
      FLAGS_out.empty()) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_render");
    return EXIT_FAILURE;
  }
  RenderOptions options;
  const RenderGrid grid = ParseGridFlags();
  options.origin = grid.origin;
  options.width = grid.width;
  options.height = grid.height;
  options.resolution = grid.resolution;
  options.include_unfinished_submaps = FLAGS_include_unfinished_submaps;
  options.composite_within_trajectory = FLAGS_composite_within_trajectory;
  if (!FLAGS_skip_submaps.empty()) {
    options.skip_submaps = ReadSkipList(FLAGS_skip_submaps);
    LOG(INFO) << "Skipping " << options.skip_submaps.size()
              << " listed submaps.";
  }

  ProtoStreamReader reader(argv[2]);
  RenderResult result;
  std::unique_ptr<KofNRender> k_of_n;
  if (FLAGS_k_of_n) {
    KofNOptions k_of_n_options =
        BuildKofNOptionsFromFlags(grid, /*use_observation_flags=*/true);
    k_of_n_options.skip_submaps = options.skip_submaps;
    k_of_n = absl::make_unique<KofNRender>(k_of_n_options, &reader);
    CHECK(reader.eof());
    result.width = options.width;
    result.height = options.height;
    result.gray = k_of_n->gray();
    result.time = k_of_n->time();
    result.trajectory_id.assign(k_of_n->winner().size(), -1);
    for (size_t cell = 0; cell < k_of_n->winner().size(); ++cell) {
      const int winner = k_of_n->winner()[cell];
      if (winner < 0) continue;
      result.trajectory_id[cell] =
          k_of_n->trajectories()[winner].metadata.sequence();
    }
    if (!FLAGS_depth_csv.empty()) {
      WriteDepthCsv(*k_of_n, FLAGS_depth_csv);
    }
    if (!FLAGS_trimmer_csv.empty()) {
      WriteTrimmerCsv(*k_of_n, FLAGS_trimmer_csv);
    }
    const std::string summary = k_of_n->Summary();
    LOG(INFO) << "K-of-N render:\n" << summary;
    if (!FLAGS_render_summary.empty()) {
      StreamFileWriter writer(FLAGS_render_summary);
      writer.Write(summary.data(), summary.size());
      CHECK(writer.Close()) << "Could not write " << FLAGS_render_summary;
    }
  } else {
    result = RenderPbstream(options, &reader);
  }

  int64_t min_time = std::numeric_limits<int64_t>::max();
  std::map<int, std::pair<int, int>> cells_per_trajectory;
  for (size_t cell = 0; cell < result.time.size(); ++cell) {
    if (result.trajectory_id[cell] < 0) continue;
    min_time = std::min(min_time, result.time[cell]);
    auto& counts = cells_per_trajectory[result.trajectory_id[cell]];
    ++counts.first;
    if (IsConfident(result.gray[cell])) ++counts.second;
  }
  for (const auto& entry : cells_per_trajectory) {
    LOG(INFO) << "Trajectory " << entry.first << ": " << entry.second.first
              << " known cells, " << entry.second.second << " confident.";
  }
  // Whole days, so that renders of related files share an epoch.
  const int64_t age_epoch_unix =
      cells_per_trajectory.empty()
          ? 0
          : static_cast<int64_t>(std::floor(UnixSeconds(min_time) / 86400.)) *
                86400;

  Image age(result.width, result.height);
  Image source(result.width, result.height);
  for (int row = 0; row < result.height; ++row) {
    for (int col = 0; col < result.width; ++col) {
      const int cell = row * result.width + col;
      uint32_t minutes = 0;
      uint8_t trajectory_id = 255;
      if (result.trajectory_id[cell] >= 0) {
        CHECK_LT(result.trajectory_id[cell], 255);
        trajectory_id = result.trajectory_id[cell];
        minutes =
            1 + static_cast<uint32_t>(
                    (UnixSeconds(result.time[cell]) - age_epoch_unix) / 60.);
        CHECK_LT(minutes, 1u << 24);
      }
      age.SetPixel(col, row,
                   {{static_cast<uint8_t>(minutes >> 16),
                     static_cast<uint8_t>(minutes >> 8),
                     static_cast<uint8_t>(minutes)}});
      source.SetPixel(col, row,
                      {{trajectory_id, trajectory_id, trajectory_id}});
    }
  }

  const std::string pgm_filename = FLAGS_out + ".pgm";
  WritePgm(result, options.resolution, pgm_filename);
  const std::vector<std::string> path = absl::StrSplit(pgm_filename, '/');
  WriteYaml(options, path.back(), age_epoch_unix, FLAGS_k_of_n,
            FLAGS_out + ".yaml");
  WritePng(&age, FLAGS_out + "_age.png");
  WritePng(&source, FLAGS_out + "_source.png");
  if (k_of_n != nullptr) {
    WriteDiagnosticLayers(result, *k_of_n, FLAGS_out);
  }
  LOG(INFO) << "Wrote " << FLAGS_out << ".{pgm,yaml} and layers.";
  return EXIT_SUCCESS;
}

}  // namespace io
}  // namespace cartographer
