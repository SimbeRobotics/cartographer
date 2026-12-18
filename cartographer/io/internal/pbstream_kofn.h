/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_KOFN_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_KOFN_H_

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "Eigen/Core"
#include "cartographer/io/proto_stream_interface.h"
#include "cartographer/mapping/id.h"
#include "cartographer/mapping/proto/pose_graph.pb.h"
#include "cartographer/mapping/proto/trajectory_builder_options.pb.h"
#include "gflags/gflags.h"

DECLARE_bool(debug);

namespace cartographer {
namespace io {

using MergeMetadata = mapping::proto::MapMergeTrajectoryMetadata;

class ProtoStreamDeserializer;

constexpr uint8_t kUnknownGray = 205;
// Initial red channel of 'PaintSubmapSlices'.
constexpr uint8_t kBackgroundGray = 128;

// Premultiplied value and alpha of a cell in the stock submap texture, see
// 'ProbabilityGrid::DrawToSubmapTexture'.
struct TexturePixel {
  int value;
  int alpha;
};
TexturePixel ToTexturePixel(float probability);

// Cairo OVER of 'pixel' onto 'gray', as 'PaintSubmapSlices' composites
// submaps: free cells add, occupied cells darken.
uint8_t PaintOver(const TexturePixel& pixel, uint8_t gray);

// Keeps known cells distinguishable from unknown ones.
uint8_t KnownGray(uint8_t gray);

// Classes of a rendered gray under the ROS map thresholds (occupied_thresh
// 0.65, free_thresh 0.196 on occupancy = (255 - gray) / 255).
// 'kBlocked' is never a class of a gray: it is the vote of a patch that has no
// data at a cell hidden behind one of its points (see 'KofNOptions').
enum class CellClass : uint8_t {
  kUnknown,
  kFree,
  kOccupied,
  kUnconfident,
  kBlocked
};
CellClass ClassifyGray(uint8_t gray);
inline bool IsConfidentClass(const CellClass c) {
  return c == CellClass::kFree || c == CellClass::kOccupied;
}

// Log-odds of the probability whose stock painting alone (one submap over the
// background) gives 'gray', the nearest one for composite grays. This is a
// patch's own value at a cell as a log-odds, so that patches can be pooled.
float GrayToLogOdds(uint8_t gray);
// Class of a pooled log-odds sum (the sum of independent patches' log-odds,
// as Cartographer accumulates inside one submap), painted as one submap.
CellClass PooledClass(float log_odds);

struct RenderGrid {
  // Map frame position of the bottom left corner, as a ROS map yaml 'origin'.
  Eigen::Vector2d origin;
  int width;
  int height;
  double resolution;

  int num_cells() const { return width * height; }
  MergeMetadata::Grid ToProto() const;
  bool Equals(const MergeMetadata::Grid& proto) const;
};

// Merge metadata of every trajectory of 'pose_graph', in its trajectory
// order. Trajectories without metadata get it derived: the first is the base
// (sequence 0), the others are patches with their index as sequence. Node
// timestamps are filled in where missing.
std::vector<MergeMetadata> GetMergeMetadata(
    const mapping::proto::PoseGraph& pose_graph,
    const mapping::proto::AllTrajectoryBuilderOptions& options);

std::string RoleName(MergeMetadata::Role role);

struct KofNOptions {
  RenderGrid grid;
  // A cell takes a value that differs from the older map only when at least
  // 'window_k' of the last 'window_n' patches confidently agree on it.
  int window_n;
  int window_k;
  bool include_unfinished_submaps;
  // Submaps left out, in addition to the gated ones in the metadata.
  std::set<mapping::SubmapId> skip_submaps;
  // A cell whose rendered class is confidently confirmed by at least
  // 'retire_c' of the newest 'keep_live' patches is supplied by the newest of
  // them, even where the older map agrees. 0 disables this.
  int retire_c = 0;
  // Patches that stay live when compacting; 0 means 'window_n'. Confirmations
  // for 'retire_c' are counted over these, so that compaction does not change
  // the decision.
  int keep_live = 0;
  // A patch is blocked at a cell it has no data at when, continuing the ray
  // from a node through one of its points that lands on a free cell of the
  // map rendered without it and the patches after it, the cell is reached
  // through free cells of that map within 'blocked_max_depth' meters of the
  // point. The blocked layer is always computed. With 'blocked_votes',
  // blocked is a third class in the K-of-N vote: a cell whose last window
  // reaching K is blocked renders unknown, unless a patch after that window
  // knows it (it fills it).
  bool blocked_votes = false;
  double blocked_max_depth = 2.;
  // Where the older map does not know a cell and no window reached K: if the
  // log-odds pooled over the newest 'keep_live' patches with data at the cell
  // is confident, the newest of them whose own class is the pooled class
  // supplies it (else the one whose value lies furthest toward that class);
  // otherwise the fill rule applies. Pooling over the patches that stay live
  // keeps the render identical across a compaction.
  bool pooled_fill = false;
  // Observation rule (replaces the K-of-N windows): per cell, each
  // traversal (patch, or the older map as the oldest) gives its combined
  // class; an observation is occupied, free, or blocked (a patch that does
  // not know the cell and is blocked there). Walking from the freshest, the
  // first class with 2 observations decides: occupied / free shows that
  // class, supplied by its freshest observation; blocked shows the freshest
  // confident observation walked before the second blocked one, else
  // unknown. If none reaches 2, the oldest confident observation walked
  // holds the cell; without any confident observation the window rule's
  // fallback applies (older map, pooled fill, fill). The traversals read are
  // what a trim must keep ('ObsRead').
  bool obs_rule = false;
  // Observation rule: blocked observations needed to decide (occupied and
  // free need 2).
  int obs_blocked_min = 2;

  int EffectiveKeepLive() const { return keep_live > 0 ? keep_live : window_n; }
};

RenderGrid ParseGridFlags();
// Only render and trim read the observation flags. Compact uses window voting.
KofNOptions BuildKofNOptionsFromFlags(const RenderGrid& grid,
                                     bool use_observation_flags);

// How a rendered cell got its value.
enum class CellRule : uint8_t {
  kUnknown = 0,
  // The older map (base and settled data) holds it.
  kOlder = 1,
  // K of N patches agreed on a class the older map did not have.
  kChanged = 2,
  // The older map did not know the cell; the oldest patch that does fills it.
  kFilled = 3,
  // Unknown because the last window reaching K, or the older map, has it
  // blocked and no later patch knows it.
  kBlocked = 4,
  // Confirmed by 'retire_c' of the newest 'keep_live' patches; the newest of
  // them supplies it.
  kRetired = 5,
  // The older map did not know the cell; the pooled value of the newest
  // 'keep_live' patches is confident and one of them supplies it (see
  // 'pooled_fill').
  kPooled = 6,
};

// K-of-N render of a merged pbstream on one grid. The older map is the base
// plus settled trajectories: after a compaction at most one of them knows a
// cell (listed suppressed cells excluded). Patches vote, oldest first by
// their last node time. Per cell:
//  - The class is the one that reached K votes in the last window of N
//    consecutive patches (windows ending at each patch, clipped at the
//    oldest patch) in which some class reached K. Needs K > N / 2.
//  - If there is such a class: the older map keeps the cell if it has that
//    class, else the oldest patch voting for it supplies the value.
//  - Otherwise the older map keeps the cell; if it does not know it, the
//    oldest patch confident about it fills it, else the oldest knowing it.
// The value is the winner's composite of its own submaps (stock painting).
// Age is the newest last-confirmed time among the winner's submaps at the
// cell, where a submap's last-confirmed time is its stored one (or its newest
// node) raised by every later patch that agrees with the rendered class at a
// cell the submap holds.
class KofNRender {
 public:
  struct Trajectory {
    int trajectory_id;
    MergeMetadata metadata;
    bool older;
    // Patch order (date), for patches; -1 for the older map.
    int live_index = -1;
    // Cells of the grid where an older trajectory is ignored.
    std::vector<bool> suppressed;
    int num_submaps_rendered = 0;
  };

  // Known samples of one submap on the grid.
  struct SubmapSamples {
    mapping::SubmapId submap_id{-1, -1};
    int trajectory_index;
    int64_t time;
    std::vector<int32_t> cell;
    // Flat index into the submap's grid cells.
    std::vector<int32_t> local_index;
    std::vector<TexturePixel> pixel;
    // Stored or newest-node time raised by later agreeing patches.
    int64_t confirmed_time = -1;
  };

  KofNRender(const KofNOptions& options, ProtoStreamReaderInterface* reader);

  const KofNOptions& options() const { return options_; }
  const std::vector<Trajectory>& trajectories() const { return trajectories_; }
  // Indices into 'trajectories()' of the patches, oldest first.
  const std::vector<int>& live() const { return live_; }
  const std::vector<SubmapSamples>& submaps() const { return submaps_; }

  // Per cell, row-major, row 0 at the top.
  const std::vector<uint8_t>& gray() const { return gray_; }
  // Older map (base and settled) composite per cell, and the index into
  // 'trajectories()' of the older trajectory painting it (-1 if none).
  const std::vector<uint8_t>& older_gray() const { return older_gray_; }
  const std::vector<int>& older_layer() const { return older_layer_; }
  const std::vector<int64_t>& time() const { return time_; }
  // Index into 'trajectories()' of the winner, -1 if unknown.
  const std::vector<int>& winner() const { return winner_; }
  const std::vector<CellRule>& rule() const { return rule_; }
  // Bit 0: occupied seen by 1..K-1 of the last N patches but not rendered.
  // Bit 1: the same for free.
  const std::vector<uint8_t>& pending() const { return pending_; }
  // Live patches with any data at the cell.
  const std::vector<uint8_t>& observed() const { return observed_; }
  // Live patches whose class at the cell is confident and equals the
  // rendered class.
  const std::vector<uint8_t>& confirmed() const { return confirmed_; }
  // Vote of live patch 'live_index' at 'cell' (blocked only with blocked
  // votes).
  CellClass vote(const int cell, const int live_index) const {
    return votes_[static_cast<size_t>(cell) * live_.size() + live_index];
  }
  // Composite gray of live patch 'live_index' alone.
  const std::vector<uint8_t>& live_gray(const int live_index) const {
    return live_gray_[live_index];
  }
  // Live patches blocked at the cell.
  const std::vector<uint8_t>& blocked_count() const { return blocked_count_; }
  // Per live index, 1 where that patch is blocked.
  const std::vector<uint8_t>& blocked(const int live_index) const {
    return blocked_[live_index];
  }
  // With blocked votes: per cell, the key (see 'BlockedKey') of the patch
  // after which patches may fill the cell, if the cell is in the blocked
  // state; else -1.
  const std::vector<int>& blocked_until() const { return blocked_until_; }
  // (last node timestamp, sequence) for a 'blocked_until()' value.
  std::pair<int64_t, int> BlockedKey(int key) const;

  // Class the render would give 'cell' if the older map did not know it and
  // only the live patches from 'first_patch' on remained, as after a
  // compaction that keeps them and drops what the older map held there.
  // Observation rule: the traversals the decision at 'cell' reads, as a bit
  // per live index, and whether it reads the older map.
  void ObsRead(int cell, uint64_t* live_mask, bool* older) const;

  CellClass ClassWithoutOlder(const int cell, const int first_patch) const {
    return DecideCell(cell, live_.size(), first_patch, true).cls;
  }

  // 'key=value' lines with cell counts.
  std::string Summary() const;

 private:
  void ReadSubmaps(const mapping::proto::PoseGraph& pose_graph,
                   ProtoStreamDeserializer* deserializer);
  struct Decision {
    CellClass cls = CellClass::kUnknown;
    // Live index of the patch supplying the value, -1 the older map, -2 none.
    int source = -2;
    CellRule rule = CellRule::kUnknown;
    int blocked_key = -1;
  };
  // Decision at 'cell' over the live patches 'first' .. 'num_patches' - 1
  // (windows clipped at 'first'), without 'retire_c'; with 'ignore_older' as
  // if the older map did not know the cell.
  Decision DecideCell(int cell, int num_patches, int first = 0,
                      bool ignore_older = false) const;
  // The window rule ('DecideCell' without 'obs_rule').
  Decision DecideWindow(int cell, int num_patches, int first,
                        bool ignore_older) const;
  // The observation rule over the oldest 'num_patches' patches; fills the
  // read set if given.
  Decision DecideObs(int cell, int num_patches, uint64_t* live_mask,
                     bool* older) const;
  // 'pooled_fill' supplier at 'cell' over the live patches from
  // max('first', 'num_patches' - keep_live) to 'num_patches' - 1, or -2 if the
  // pooled value is not confident.
  int PooledSupplier(int cell, int num_patches, int first = 0) const;
  std::pair<int64_t, int> LiveKey(int live_index) const;
  void LoadOlderBlocked();
  void ComputeBlocked(int live_index);
  void Decide();
  void ComputeAge();

  const KofNOptions options_;
  std::vector<Trajectory> trajectories_;
  std::map<int, int> trajectory_index_;
  std::vector<int> older_;
  std::vector<int> live_;
  std::vector<SubmapSamples> submaps_;

  // Older map composite: gray, time, designated trajectory index.
  std::vector<uint8_t> older_gray_;
  std::vector<int> older_layer_;
  // Per patch (live index): composite gray and time.
  std::vector<std::vector<uint8_t>> live_gray_;
  std::vector<std::vector<int64_t>> live_time_;

  std::vector<uint8_t> gray_;
  std::vector<int64_t> time_;
  std::vector<int> winner_;
  std::vector<CellRule> rule_;
  std::vector<uint8_t> pending_;
  std::vector<uint8_t> observed_;
  std::vector<uint8_t> confirmed_;
  std::vector<uint8_t> blocked_count_;
  std::vector<int> blocked_until_;

  // Votes per cell and live index: 'votes_[cell * live_.size() + j]'.
  std::vector<CellClass> votes_;
  // Per live index: whether its blocked cells come from its metadata, the
  // ray keys '(end cell << 8) | direction bin' otherwise, and its blocked
  // cells.
  std::vector<bool> blocked_stored_;
  std::vector<std::vector<uint32_t>> ray_keys_;
  std::vector<std::vector<uint8_t>> blocked_;
  // Cells the older map holds as blocked: the first live index that may fill
  // the cell and the group it comes from, -1 elsewhere.
  std::vector<int> older_blocked_from_;
  std::vector<int> older_blocked_group_;
  std::vector<std::pair<int64_t, int>> older_blocked_keys_;
  int64_t num_ray_nodes_ = 0;
  int64_t num_ray_nodes_gated_ = 0;
  int64_t num_ray_points_ = 0;
  int64_t num_rays_walked_ = 0;
  // Newest time a later patch agreed with the rendered class, per cell, for
  // each patch boundary: 'confirmation_[cell]' over patches newer than the
  // winner.
  std::vector<int64_t> confirmation_;
};

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_KOFN_H_
