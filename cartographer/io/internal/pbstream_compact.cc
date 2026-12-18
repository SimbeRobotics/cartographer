/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_compact.h"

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
#include "cartographer/mapping/probability_values.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer/transform/transform.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

DECLARE_string(origin);
DECLARE_string(size);

// Compact summary (also used by trim).
DEFINE_string(compact_summary, "",
              "compact: writes a 'key=value' summary to this file.");

// Compact switch rules (-drop_covered > 0).
DEFINE_double(
    drop_covered, 0.,
    "compact: drop a base or settled (or settling) submap whole when "
    "at least this share of the confident cells it still holds is "
    "covered: -drop_covered_c newer live patches confidently show the "
    "rendered class there. 0 = off. Meant for -retire_c=0.");
DEFINE_int32(drop_covered_c, 3,
             "compact: newer live patches that must confirm a cell for "
             "-drop_covered.");
DEFINE_bool(drop_unreached, false,
            "compact, -drop_covered variant: cells no newer live patch has "
            "data at or is blocked at leave the test; a submap that passes is "
            "carved down to the unreached cells it holds instead of dropped.");
DEFINE_int32(drop_min_keep, 0,
             "compact, with -drop_unreached or -drop_reach: a submap that "
             "passes is dropped whole when it holds fewer unreached cells.");
DEFINE_int32(drop_min_reached, 0,
             "compact, -drop_covered variant: test only submaps with at least "
             "this many cells in the test's denominator.");
DEFINE_bool(drop_blocked, false,
            "compact, -drop_covered variant: a newer live patch blocked at "
            "the cell counts as one confirmation.");
DEFINE_bool(drop_pooled, false,
            "compact, -drop_covered variant: a cell is also covered when at "
            "least -drop_covered_c newer patches that stay live have data "
            "there and their pooled log-odds shows the rendered class. Needs "
            "-pooled_fill.");
DEFINE_bool(drop_pooled_all_newer, false,
            "compact, with -drop_pooled: the pooled test runs over every newer "
            "live patch instead of the newer ones that stay live.");
DEFINE_bool(drop_reach, false,
            "compact, -drop_covered variant (stock trimmer per traversal): "
            "covered = at least -drop_covered_c newer live patches have data "
            "or are blocked; denominator = every reached cell the submap "
            "holds; unreached cells are kept as with -drop_unreached. Needs "
            "-pooled_fill.");
DEFINE_int32(drop_supplied_below, 0,
             "compact: after carving, a base, settled or settling submap that "
             "still supplies fewer map cells than this is dropped. 0 = off.");

// Weak-cell and blend preservation (-drop_keep_weak, -drop_no_partial).
DEFINE_bool(drop_keep_weak, false,
            "compact, with -drop_unreached or -drop_reach: a submap that "
            "passes also keeps the cells newer patches cannot confidently "
            "replace: removed only where the staying live patches, without the "
            "older map, show a confident class, or where none of them has data "
            "and at least -drop_blocked_min newer live patches are blocked.");
DEFINE_bool(drop_keep_weak_shown, false,
            "compact, with -drop_keep_weak: judge a cell confident by the "
            "class the map shows there instead of the submap's own value.");
DEFINE_bool(drop_overlap_consistent, false,
            "compact, with -drop_keep_weak: a cell a passing submap removes "
            "because the staying patches replace it confidently, or clears on "
            "-drop_blocked_min blocked patches, is removed from every other "
            "submap of the same trajectory too (cells a passing submap keeps "
            "excepted).");
DEFINE_bool(drop_overlap_replaced_only, false,
            "compact, with -drop_overlap_consistent: only cells the staying "
            "patches replace confidently, not cells cleared on blocked "
            "patches.");
DEFINE_int32(drop_blocked_min, 1,
             "compact, with -drop_keep_weak: newer live patches that must be "
             "blocked at a cell no staying patch has data at before it is "
             "cleared to unknown.");
DEFINE_bool(drop_no_partial, false,
            "compact: a cell's older value is removed from every submap of "
            "the trajectory holding it or from none (no partial removal, so "
            "no blend shift).");

// Settled-layer tiling (-fold_settled) and compact diagnostics.
DEFINE_bool(fold_settled, false,
            "compact: fold every settled and settling trajectory into one "
            "settled layer of square tiles on the compaction grid (see "
            "SwitchOptions::fold_settled).");
DEFINE_double(fold_tile_m, 12.8, "compact, with -fold_settled: tile side (m).");
DEFINE_bool(fold_keep_gray, false,
            "compact, with -fold_settled: folded cells keep the gray the map "
            "showed before this compaction instead of the carved blend.");
DEFINE_string(
    compact_keep_layer, "",
    "compact, with -drop_covered: PNG on the grid, 1/2/3 = the first "
    "reason (unreached/weak/under-blocked) a passing submap keeps the "
    "cell for, 4 = removed everywhere (-drop_overlap_consistent).");
DEFINE_string(compact_drop_mask, "",
              "compact: writes a PNG on the grid, 1 = cells whose only older "
              "supplier was a dropped submap (unknown in the older map now), "
              "2 = cells whose older supplier lost some of its submaps there "
              "(its blended value may change), 0 elsewhere.");
DEFINE_string(compact_submap_csv, "",
              "compact: writes per older-map submap the switch test counts and "
              "what happened to it (requires -debug).");
DEFINE_string(compact_cell_layers, "",
              "compact, with -drop_covered: writes an RGB PNG on the grid at "
              "cells an older-map trajectory wins: R = newer live patches with "
              "data, G = newer showing the rendered class, B = newer blocked "
              "(+128 where the pooled test holds).");

namespace cartographer {
namespace io {
namespace {

using mapping::SubmapId;

// Per local cell of a submap of the older map: 2 = kept (a map cell its
// trajectory wins samples it), 1 = sampled but lost, 0 = not sampled.
std::vector<uint8_t> ComputeMarks(const KofNRender::SubmapSamples& samples,
                                  const std::vector<int>& winner,
                                  const size_t num_local_cells) {
  std::vector<uint8_t> marks(num_local_cells, 0);
  for (size_t i = 0; i < samples.cell.size(); ++i) {
    uint8_t& mark = marks.at(samples.local_index[i]);
    mark = std::max<uint8_t>(
        mark, winner[samples.cell[i]] == samples.trajectory_index ? 2 : 1);
  }
  return marks;
}

void ValidateSwitchOptions(const KofNOptions& options,
                           const SwitchOptions& sw) {
  const double drop_covered = sw.drop_covered;
  CHECK(drop_covered > 0. ||
        !(sw.unreached || sw.min_keep > 0 || sw.min_reached > 0 || sw.blocked ||
          sw.pooled || sw.reach))
      << "The switch test variants need -drop_covered.";
  CHECK(!sw.keep_weak || sw.unreached || sw.reach)
      << "-drop_keep_weak needs -drop_unreached or -drop_reach.";
  CHECK(!sw.fold_keep_gray || sw.fold_settled)
      << "-fold_keep_gray needs -fold_settled.";
  CHECK(!sw.overlap_replaced_only || sw.overlap_consistent)
      << "-drop_overlap_replaced_only needs -drop_overlap_consistent.";
  CHECK(!sw.overlap_consistent || sw.keep_weak)
      << "-drop_overlap_consistent needs -drop_keep_weak.";
  CHECK(!sw.keep_weak_shown || sw.keep_weak)
      << "-drop_keep_weak_shown needs -drop_keep_weak.";
  CHECK(sw.blocked_min == 1 || sw.keep_weak)
      << "-drop_blocked_min needs -drop_keep_weak.";
  CHECK_GE(sw.blocked_min, 1);
  CHECK(sw.pooled || !sw.pooled_all_newer)
      << "-drop_pooled_all_newer needs -drop_pooled.";
  CHECK(options.pooled_fill || !(sw.pooled || sw.reach))
      << "-drop_pooled and -drop_reach need -pooled_fill, so that a switched "
         "cell is supplied from the pooled value.";
}

bool OwnConfident(const KofNRender::SubmapSamples& samples, size_t i) {
  return IsConfidentClass(
      ClassifyGray(KnownGray(PaintOver(samples.pixel[i], kBackgroundGray))));
}

size_t NumLocalCells(const KofNRender::SubmapSamples& samples) {
  return static_cast<size_t>(*std::max_element(samples.local_index.begin(),
                                               samples.local_index.end()) +
                             1);
}

// Coverage is relative to the winning trajectory, including patches settling now.
struct CoverageMasks {
  CoverageMasks(const KofNRender& render, const SwitchOptions& sw,
                const std::set<int>& settling)
      : render(render), sw(sw), settling(settling) {}

  const KofNRender& render;
  const SwitchOptions& sw;
  const std::set<int>& settling;
  std::vector<uint8_t> newer_data, newer_agree, newer_blocked, pooled_ok,
      pooled_all_ok;
  std::vector<uint8_t> staying_data;
  std::vector<CellClass> replacement;

  bool InOlderMap(int t) const {
    return render.trajectories()[t].older || settling.count(t) != 0;
  }

  std::string RoleOf(int t) const {
    return settling.count(t) != 0
               ? std::string("settling")
               : RoleName(render.trajectories()[t].metadata.role());
  }

  bool Folded(int t) const {
    return sw.fold_settled && InOlderMap(t) &&
           render.trajectories()[t].metadata.role() != MergeMetadata::BASE;
  }

  bool Reached(int cell) const {
    return newer_data[cell] > 0 || newer_blocked[cell] > 0;
  }

  // Why a passing submap keeps a cell it supplies: 0 = it does not (the cell
  // is removed), 1 = unreached, 2 = the replacement would be weaker (in
  // between), 3 = it would become unknown with fewer than 'blocked_min'
  // newer patches blocked there.
  int KeepReason(int cell, bool own_confident) const {
    if (!Reached(cell)) return 1;
    if (!sw.keep_weak) return 0;
    if (sw.keep_weak_shown) {
      own_confident = IsConfidentClass(ClassifyGray(render.gray()[cell]));
    }
    const bool staying = staying_data[cell] != 0;
    if (own_confident) {
      if (IsConfidentClass(replacement[cell])) return 0;
      if (staying) return 2;
    } else if (staying) {
      return 0;
    }
    return newer_blocked[cell] >= sw.blocked_min ? 0 : 3;
  }
};

CoverageMasks ComputeCoverageMasks(const KofNRender& render,
                                   const SwitchOptions& sw,
                                   const std::set<int>& settling) {
  CoverageMasks coverage(render, sw, settling);
  const int num_live = render.live().size();
  const int num_cells = render.options().grid.num_cells();
  const int keep_live = render.options().EffectiveKeepLive();
  const double drop_covered = sw.drop_covered;
  const int drop_covered_c = sw.drop_covered_c;
  const auto& trajectories = render.trajectories();
  const std::vector<int>& winner = render.winner();

  // Per map cell that a trajectory of the older map (or a settling patch)
  // wins, over the live patches newer than that trajectory: patches with
  // data, patches whose vote is the rendered class, patches blocked there,
  // and whether the pooled log-odds of the newer patches that stay live (at
  // least 'drop_covered_c' with data) classifies to the rendered class.
  const bool need_pooled = sw.pooled || !sw.submap_csv_filename.empty() ||
                           !sw.cell_layers_filename.empty();
  if (drop_covered > 0.) {
    coverage.newer_data.assign(num_cells, 0);
    coverage.newer_agree.assign(num_cells, 0);
    coverage.newer_blocked.assign(num_cells, 0);
    if (need_pooled) {
      coverage.pooled_ok.assign(num_cells, 0);
      coverage.pooled_all_ok.assign(num_cells, 0);
    }
    for (int cell = 0; cell < num_cells; ++cell) {
      const int t = winner[cell];
      if (t < 0 || !coverage.InOlderMap(t)) continue;
      const CellClass shown = ClassifyGray(render.gray()[cell]);
      int data = 0, agree = 0, blocked = 0, pool_count = 0, pool_all_count = 0;
      float pool = 0.f, pool_all = 0.f;
      for (int j = trajectories[t].live_index + 1; j < num_live; ++j) {
        const CellClass vote = render.vote(cell, j);
        const bool has_data =
            vote != CellClass::kUnknown && vote != CellClass::kBlocked;
        data += has_data;
        agree += vote == shown;
        blocked += render.blocked(j)[cell] != 0;
        if (need_pooled && has_data) {
          const float log_odds = GrayToLogOdds(render.live_gray(j)[cell]);
          pool_all += log_odds;
          ++pool_all_count;
          if (j >= num_live - keep_live) {
            pool += log_odds;
            ++pool_count;
          }
        }
      }
      coverage.newer_data[cell] = std::min(data, 255);
      coverage.newer_agree[cell] = std::min(agree, 255);
      coverage.newer_blocked[cell] = std::min(blocked, 255);
      if (need_pooled) {
        coverage.pooled_ok[cell] =
            pool_count >= drop_covered_c && PooledClass(pool) == shown;
        coverage.pooled_all_ok[cell] =
            pool_all_count >= drop_covered_c && PooledClass(pool_all) == shown;
      }
    }
  }

  // With 'keep_weak', per map cell an older-map trajectory wins: whether a
  // staying live patch has data there, and the class the staying patches
  // give it without the older map (what replaces a removed cell).
  const int first_staying = std::max(0, num_live - keep_live);
  if (sw.keep_weak) {
    coverage.staying_data.assign(num_cells, 0);
    coverage.replacement.assign(num_cells, CellClass::kUnknown);
    for (int cell = 0; cell < num_cells; ++cell) {
      const int t = winner[cell];
      if (t < 0 || !coverage.InOlderMap(t)) continue;
      for (int j = first_staying; j < num_live; ++j) {
        const CellClass vote = render.vote(cell, j);
        coverage.staying_data[cell] |=
            vote != CellClass::kUnknown && vote != CellClass::kBlocked;
      }
      coverage.replacement[cell] =
          render.ClassWithoutOlder(cell, first_staying);
    }
  }
  return coverage;
}

// Test of one submap, over the map cells its trajectory wins (what it
// still holds after carving).
struct CoverageTest {
  int held = 0;
  int held_confident = 0;
  int held_unreached = 0;
  int held_unreached_confident = 0;
  // Cells the submap would keep if it passed, by KeepReason 1..3.
  int held_kept[4] = {0, 0, 0, 0};
  int reached_confident = 0;
  int covered_votes = 0;
  int covered_votes_blocked = 0;
  int covered_pooled = 0;
  int covered_pooled_all = 0;
  int reached_all = 0;
  int covered_reach = 0;
  int den = 0;
  int num = 0;
  double share = -1.;
};
// Decide per submap of the older map: carved to the cells it wins, carved
// to its unreached cells, or dropped whole.
enum class Action {
  kKeep,
  kCarveUnreached,
  kDropCovered,
  kDropMinKeep,
  kDropArea
};
struct Decision {
  int s;
  Action action;
  CoverageTest test;
  int supplied_local;
  int supplied_after = 0;
};

bool IsKept(const Decision& decision) {
  return decision.action == Action::kKeep ||
         decision.action == Action::kCarveUnreached;
}

struct SubmapDecisions {
  explicit SubmapDecisions(const CoverageMasks& coverage)
      : coverage(coverage) {}
  const CoverageMasks& coverage;
  std::vector<Decision> decisions;
  // 'no_partial': map cells whose older value is kept in every submap.
  std::vector<uint8_t> whole_keep;
  std::vector<uint8_t> forced;  // 'overlap_consistent': removed everywhere.
  std::vector<uint8_t> partial_suppressed;
  // Carve: per submap, the local cells that stay.
  std::map<SubmapId, int> carves;  // Index into 'render.submaps()'.
  std::set<SubmapId> carved_unreached;
  std::map<int, std::set<int>> suppressed;
  std::map<int, std::vector<SubmapId>> kept_submaps;

  // Test-cell counts (once per submap and cell) for the summary.
  std::map<std::string, int64_t> cell_counts;
  std::map<std::string, int> covered_hist;  // By decile.
  int num_tested = 0;
  int num_near = 0;  // Coverage in [0.8, drop_covered).
  int64_t no_partial_cells = 0;
  int64_t no_partial_suppressed = 0;
  int no_partial_undropped = 0;
  std::vector<int> dropped_below;  // Dropped whole by the test.
  int num_dropped_any = 0;
  int64_t cells_dropped_unknown = 0;
  int64_t cells_dropped_blend = 0;

  std::vector<uint8_t> Marks(const KofNRender::SubmapSamples& samples,
                             size_t size, bool carve_unreached) const {
    const auto& winner = coverage.render.winner();
    if (carve_unreached) {
      std::vector<uint8_t> marks(size, 0);
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        uint8_t& mark = marks.at(samples.local_index[i]);
        mark = std::max<uint8_t>(
            mark,
            winner[cell] == samples.trajectory_index &&
                    (coverage.KeepReason(cell, OwnConfident(samples, i)) != 0 ||
                     (!whole_keep.empty() && whole_keep[cell]))
                ? 2
                : 1);
      }
      return marks;
    }
    if (coverage.sw.overlap_consistent) {
      std::vector<uint8_t> marks(size, 0);
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        uint8_t& mark = marks.at(samples.local_index[i]);
        mark = std::max<uint8_t>(
            mark,
            winner[cell] == samples.trajectory_index &&
                    (!forced[cell] || (!whole_keep.empty() && whole_keep[cell]))
                ? 2
                : 1);
      }
      return marks;
    }
    return ComputeMarks(samples, winner, size);
  }

  std::vector<uint8_t> Marks(const Decision& decision, size_t size) const {
    return Marks(coverage.render.submaps()[decision.s], size,
                 decision.action == Action::kCarveUnreached);
  }
};

SubmapDecisions EvaluateSubmapDecisions(const CoverageMasks& coverage) {
  SubmapDecisions submaps(coverage);
  const KofNRender& render = coverage.render;
  const SwitchOptions& sw = coverage.sw;
  const KofNOptions& options = render.options();
  const auto& winner = render.winner();
  const int num_cells = options.grid.num_cells();
  const double drop_covered = sw.drop_covered;
  const int drop_covered_c = sw.drop_covered_c;
  const bool keep_unreached = sw.unreached || sw.reach;
  const bool write_csv = !sw.submap_csv_filename.empty();

  const auto test = [&](const KofNRender::SubmapSamples& samples) {
    const int t = samples.trajectory_index;
    CoverageTest result;
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      const int cell = samples.cell[i];
      if (winner[cell] != t) continue;
      const bool own_confident = OwnConfident(samples, i);
      if (keep_unreached || write_csv) {
        ++result.held_kept[coverage.KeepReason(cell, own_confident)];
      }
      const bool is_reached = coverage.Reached(cell);
      if (write_csv) {
        ++result.held;
        result.held_unreached += !is_reached;
      }
      if (is_reached && (sw.reach || write_csv)) {
        ++result.reached_all;
        result.covered_reach +=
            coverage.newer_data[cell] + coverage.newer_blocked[cell] >=
            drop_covered_c;
      }
      if (!own_confident) continue;
      const bool by_votes = coverage.newer_agree[cell] >= drop_covered_c;
      const bool by_blocked =
          coverage.newer_agree[cell] + coverage.newer_blocked[cell] >=
          drop_covered_c;
      const bool by_pooled_keep =
          !coverage.pooled_ok.empty() && coverage.pooled_ok[cell];
      const bool by_pooled_all =
          !coverage.pooled_all_ok.empty() && coverage.pooled_all_ok[cell];
      const bool by_pooled =
          sw.pooled_all_newer ? by_pooled_all : by_pooled_keep;
      if (write_csv) {
        ++result.held_confident;
        result.held_unreached_confident += !is_reached;
        result.reached_confident += is_reached;
        result.covered_votes += by_votes;
        result.covered_votes_blocked += by_blocked;
        result.covered_pooled += by_blocked || by_pooled_keep;
        result.covered_pooled_all += by_blocked || by_pooled_all;
      }
      if (sw.reach || (sw.unreached && !is_reached)) continue;
      // The confident cells in the denominator of the active rule.
      const CellClass shown = ClassifyGray(render.gray()[cell]);
      ++result.den;
      const bool covered =
          by_votes || (sw.blocked && by_blocked) || (sw.pooled && by_pooled);
      result.num += covered;
      if (sw.AnyVariant()) {
        submaps.cell_counts["test_cells"] += 1;
        submaps.cell_counts["test_cells_shown_unconfident"] +=
            shown == CellClass::kUnconfident;
        submaps.cell_counts["test_cells_covered"] += covered;
        submaps.cell_counts["test_cells_covered_by_votes"] += by_votes;
        submaps.cell_counts["test_cells_covered_only_by_blocked"] +=
            sw.blocked && by_blocked && !by_votes;
        submaps.cell_counts["test_cells_covered_only_by_pooled"] +=
            sw.pooled && by_pooled && !by_votes && !(sw.blocked && by_blocked);
        if (coverage.newer_blocked[cell] > 0) {
          submaps.cell_counts[shown == CellClass::kFree
                                  ? "test_cells_blocked_shown_free"
                              : shown == CellClass::kOccupied
                                  ? "test_cells_blocked_shown_occupied"
                                  : "test_cells_blocked_shown_unconfident"] +=
              1;
        }
      }
    }
    if (sw.reach) {
      result.den = result.reached_all;
      result.num = result.covered_reach;
    }
    if (result.den > 0 && result.den >= sw.min_reached) {
      result.share = static_cast<double>(result.num) / result.den;
    }
    return result;
  };

  for (size_t s = 0; s < render.submaps().size(); ++s) {
    const auto& samples = render.submaps()[s];
    const int t = samples.trajectory_index;
    if (!coverage.InOlderMap(t) || samples.cell.empty()) continue;
    const std::vector<uint8_t> marks =
        ComputeMarks(samples, winner, NumLocalCells(samples));
    const int supplied = std::count(marks.begin(), marks.end(), 2);
    if (supplied == 0) continue;
    Decision decision{static_cast<int>(s), Action::kKeep, CoverageTest{}, supplied};
    // Newer patches cover this submap: drop it whole, with the cells they
    // never confirmed (or, keeping unreached cells, carve it down to those).
    if (drop_covered > 0.) {
      decision.test = test(samples);
      const double share = decision.test.share;
      if (share >= 0.) {
        ++submaps.num_tested;
        ++submaps.covered_hist[std::to_string(
            std::min(9, static_cast<int>(share * 10)))];
        submaps.num_near += share >= 0.8 && share < drop_covered;
      }
      if (share >= drop_covered) {
        const CoverageTest& r = decision.test;
        const int left = r.held_kept[1] + r.held_kept[2] + r.held_kept[3];
        decision.action = !keep_unreached || left == 0 ? Action::kDropCovered
                          : left < sw.min_keep         ? Action::kDropMinKeep
                                               : Action::kCarveUnreached;
      }
    }
    submaps.decisions.push_back(decision);
  }
  // Per map cell, over the submaps that pass: the first reason one keeps it
  // for (1..3), and whether one removes it because the staying patches
  // replace it confidently or it is cleared on 'blocked_min' blocked patches.
  std::vector<uint8_t> kept_by_passing;
  if (sw.overlap_consistent || !sw.keep_layer_filename.empty()) {
    kept_by_passing.assign(num_cells, 0);
    submaps.forced.assign(num_cells, 0);
    for (const Decision& decision : submaps.decisions) {
      if (!(decision.test.share >= drop_covered && drop_covered > 0.)) continue;
      const auto& samples = render.submaps()[decision.s];
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] != samples.trajectory_index) continue;
        bool own = OwnConfident(samples, i);
        const int reason = coverage.KeepReason(cell, own);
        if (reason != 0) {
          uint8_t& code = kept_by_passing[cell];
          code = code == 0 ? reason : std::min<uint8_t>(code, reason);
          continue;
        }
        if (!sw.keep_weak || !coverage.Reached(cell)) continue;
        if (sw.keep_weak_shown) {
          own = IsConfidentClass(ClassifyGray(render.gray()[cell]));
        }
        // Not the removal of a weak own value where a staying patch has data.
        if (coverage.staying_data[cell] ? own : !sw.overlap_replaced_only) {
          submaps.forced[cell] = 1;
        }
      }
    }
    for (int cell = 0; cell < num_cells; ++cell) {
      if (kept_by_passing[cell] != 0) submaps.forced[cell] = 0;
    }
  }

  // Map cells each kept submap still supplies; below 'supplied_below' it goes.
  for (Decision& decision : submaps.decisions) {
    if (!IsKept(decision)) continue;
    const auto& samples = render.submaps()[decision.s];
    const std::vector<uint8_t> marks =
        submaps.Marks(decision, NumLocalCells(samples));
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      decision.supplied_after +=
          winner[samples.cell[i]] == samples.trajectory_index &&
          marks[samples.local_index[i]] == 2;
    }
    // A submap left without cells ('overlap_consistent') goes too.
    if (decision.supplied_after < sw.supplied_below ||
        decision.supplied_after == 0) {
      decision.action = Action::kDropArea;
    }
  }

  // 'no_partial': a map cell that some submap of its winning trajectory keeps
  // by the rule (a submap that did not pass, or a kept reason) is kept in
  // every submap of the trajectory sampling it; a dropped submap holding such
  // a cell is carved to it instead. Map cells no submap keeps by the rule but
  // that a kept submap cell still samples (it is shared with a kept map cell)
  // are suppressed for the trajectory below, so they are removed whole.
  if (sw.no_partial) {
    submaps.whole_keep.assign(num_cells, 0);
    for (const Decision& decision : submaps.decisions) {
      if (!IsKept(decision)) continue;
      const auto& samples = render.submaps()[decision.s];
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] != samples.trajectory_index ||
            submaps.whole_keep[cell])
          continue;
        const bool keeps =
            decision.action == Action::kCarveUnreached
                ? coverage.KeepReason(cell, OwnConfident(samples, i)) != 0
                : !sw.overlap_consistent || submaps.forced.empty() ||
                      !submaps.forced[cell];
        if (keeps) {
          submaps.whole_keep[cell] = 1;
          ++submaps.no_partial_cells;
        }
      }
    }
    for (Decision& decision : submaps.decisions) {
      if (IsKept(decision)) continue;
      const auto& samples = render.submaps()[decision.s];
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] == samples.trajectory_index &&
            submaps.whole_keep[cell]) {
          decision.action = Action::kCarveUnreached;
          ++submaps.no_partial_undropped;
          break;
        }
      }
    }
  }

  for (const Decision& decision : submaps.decisions) {
    const auto& samples = render.submaps()[decision.s];
    const int t = samples.trajectory_index;
    if (decision.action == Action::kDropCovered ||
        decision.action == Action::kDropMinKeep) {
      submaps.dropped_below.push_back(decision.s);
    }
    if (!IsKept(decision)) {
      ++submaps.num_dropped_any;
      continue;
    }
    const std::vector<uint8_t> marks =
        submaps.Marks(decision, NumLocalCells(samples));
    for (size_t i = 0; i < samples.cell.size(); ++i) {
      if (marks[samples.local_index[i]] != 2) continue;
      if (winner[samples.cell[i]] != t)
        submaps.suppressed[t].insert(samples.cell[i]);
    }
    submaps.carves[samples.submap_id] = decision.s;
    if (decision.action == Action::kCarveUnreached) {
      submaps.carved_unreached.insert(samples.submap_id);
    }
    submaps.kept_submaps[t].push_back(samples.submap_id);
  }
  if (sw.no_partial) {
    submaps.partial_suppressed.assign(num_cells, 0);
    std::vector<uint16_t> had(num_cells, 0), kept(num_cells, 0);
    for (const Decision& decision : submaps.decisions) {
      const auto& samples = render.submaps()[decision.s];
      std::vector<uint8_t> marks;
      if (IsKept(decision))
        marks = submaps.Marks(decision, NumLocalCells(samples));
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] != samples.trajectory_index) continue;
        ++had[cell];
        if (!marks.empty() && marks[samples.local_index[i]] == 2) ++kept[cell];
      }
    }
    for (int cell = 0; cell < num_cells; ++cell) {
      if (kept[cell] == 0 || kept[cell] == had[cell]) continue;
      CHECK(!submaps.whole_keep[cell]);
      submaps.suppressed[winner[cell]].insert(cell);
      submaps.partial_suppressed[cell] = 1;
      ++submaps.no_partial_suppressed;
    }
  }
  // Map cells whose winner loses submaps (or submap cells) there: 1 = no
  // kept submap cell of the winner samples the cell any more (the older map
  // no longer knows it), 2 = some still do (the blend can change).
  std::vector<uint8_t> drop_mask(num_cells, 0);
  if (submaps.num_dropped_any > 0 || !submaps.carved_unreached.empty()) {
    std::vector<uint16_t> had(num_cells, 0);
    std::vector<uint16_t> kept(num_cells, 0);
    for (const Decision& decision : submaps.decisions) {
      const auto& samples = render.submaps()[decision.s];
      std::vector<uint8_t> marks;
      if (IsKept(decision))
        marks = submaps.Marks(decision, NumLocalCells(samples));
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] != samples.trajectory_index) continue;
        ++had[cell];
        if (!marks.empty() && marks[samples.local_index[i]] == 2 &&
            (submaps.partial_suppressed.empty() ||
             !submaps.partial_suppressed[cell])) {
          ++kept[cell];
        }
      }
    }
    for (int cell = 0; cell < num_cells; ++cell) {
      if (had[cell] == 0 || kept[cell] == had[cell]) continue;
      drop_mask[cell] = kept[cell] == 0 ? 1 : 2;
      submaps.cells_dropped_unknown += kept[cell] == 0;
      submaps.cells_dropped_blend += kept[cell] != 0;
    }
  }
  if (!sw.drop_mask_filename.empty()) {
    Image image(options.grid.width, options.grid.height);
    for (int row = 0; row < options.grid.height; ++row) {
      for (int col = 0; col < options.grid.width; ++col) {
        const uint8_t mark = drop_mask[row * options.grid.width + col];
        image.SetPixel(col, row, {{mark, mark, mark}});
      }
    }
    StreamFileWriter writer(sw.drop_mask_filename);
    image.WritePng(&writer);
    CHECK(writer.Close()) << "Could not write " << sw.drop_mask_filename;
  }
  if (!sw.keep_layer_filename.empty() && drop_covered > 0.) {
    Image image(options.grid.width, options.grid.height);
    for (int row = 0; row < options.grid.height; ++row) {
      for (int col = 0; col < options.grid.width; ++col) {
        const int cell = row * options.grid.width + col;
        const uint8_t code = submaps.forced[cell] ? 4 : kept_by_passing[cell];
        image.SetPixel(col, row, {{code, code, code}});
      }
    }
    StreamFileWriter writer(sw.keep_layer_filename);
    image.WritePng(&writer);
    CHECK(writer.Close()) << "Could not write " << sw.keep_layer_filename;
  }
  if (!sw.cell_layers_filename.empty() && drop_covered > 0.) {
    Image image(options.grid.width, options.grid.height);
    for (int row = 0; row < options.grid.height; ++row) {
      for (int col = 0; col < options.grid.width; ++col) {
        const int cell = row * options.grid.width + col;
        image.SetPixel(col, row,
                       {{coverage.newer_data[cell], coverage.newer_agree[cell],
                         static_cast<uint8_t>(
                             std::min<int>(coverage.newer_blocked[cell], 127) +
                             (coverage.pooled_ok[cell] ? 128 : 0))}});
      }
    }
    StreamFileWriter writer(sw.cell_layers_filename);
    image.WritePng(&writer);
    CHECK(writer.Close()) << "Could not write " << sw.cell_layers_filename;
  }
  if (write_csv) {
    static const char* const kActionNames[] = {"keep", "carve_unreached",
                                               "drop_covered", "drop_min_keep",
                                               "drop_area"};
    std::ostringstream csv;
    csv << "trajectory_id,submap_index,role,supplied_local,held,"
           "held_confident,held_unreached,held_unreached_confident,"
           "reached_confident,covered_votes,covered_votes_blocked,"
           "covered_pooled,reached_all,covered_reach,den,num,share,action,"
           "supplied_after,covered_pooled_all,kept_unreached,kept_weak,"
           "kept_under_blocked\n";
    for (const Decision& decision : submaps.decisions) {
      const auto& samples = render.submaps()[decision.s];
      const CoverageTest& r = decision.test;
      csv << samples.submap_id.trajectory_id << ","
          << samples.submap_id.submap_index << ","
          << coverage.RoleOf(samples.trajectory_index) << ","
          << decision.supplied_local << "," << r.held << "," << r.held_confident
          << "," << r.held_unreached << "," << r.held_unreached_confident << ","
          << r.reached_confident << "," << r.covered_votes << ","
          << r.covered_votes_blocked << "," << r.covered_pooled << ","
          << r.reached_all << "," << r.covered_reach << "," << r.den << ","
          << r.num << "," << r.share << ","
          << kActionNames[static_cast<int>(decision.action)] << ","
          << decision.supplied_after << "," << r.covered_pooled_all << ","
          << r.held_kept[1] << "," << r.held_kept[2] << "," << r.held_kept[3]
          << "\n";
    }
    const std::string text = csv.str();
    StreamFileWriter writer(sw.submap_csv_filename);
    writer.Write(text.data(), text.size());
    CHECK(writer.Close()) << "Could not write " << sw.submap_csv_filename;
  }

  return submaps;
}

struct Tile {
  int row0 = std::numeric_limits<int>::max(), col0 = row0;
  int row1 = -1, col1 = -1;
  int64_t time = -1;
  std::vector<std::pair<int, uint16_t>> cells;  // Map cell, grid value.
};

struct SettledLayer {
  std::map<int, Tile> tiles;
  int64_t fold_cells = 0;
  int64_t fold_unreachable = 0;
  int layer_options_from = -1;
};

SettledLayer BuildSettledTiles(SubmapDecisions& submaps) {
  SettledLayer layer;
  const CoverageMasks& coverage = submaps.coverage;
  const KofNRender& render = coverage.render;
  const SwitchOptions& sw = coverage.sw;
  const KofNOptions& options = render.options();
  const auto& winner = render.winner();
  const int num_cells = options.grid.num_cells();
  // Fold: the cells settled and settling trajectories still supply, with
  // the gray their composite paints there (one painter per cell after
  // carving) and the newest last-confirmed time among the submaps painting
  // it, grouped into square tiles on the compaction grid.
  if (sw.fold_settled) {
    std::vector<uint8_t> gray(num_cells, kBackgroundGray);
    std::vector<uint8_t> painted(num_cells, 0);
    std::vector<int64_t> time(num_cells, -1);
    for (const Decision& decision : submaps.decisions) {
      const auto& samples = render.submaps()[decision.s];
      const int t = samples.trajectory_index;
      if (!coverage.Folded(t) || !IsKept(decision)) continue;
      if (layer.layer_options_from < 0) {
        layer.layer_options_from = render.trajectories()[t].trajectory_id;
      }
      const std::vector<uint8_t> marks =
          submaps.Marks(decision, NumLocalCells(samples));
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] != t || marks[samples.local_index[i]] != 2) continue;
        if (!submaps.partial_suppressed.empty() &&
            submaps.partial_suppressed[cell])
          continue;
        CHECK_EQ(submaps.suppressed[t].count(cell), 0u);
        gray[cell] = PaintOver(samples.pixel[i], gray[cell]);
        painted[cell] = 1;
        time[cell] = std::max(time[cell], samples.confirmed_time);
      }
    }
    // Grid value per painted gray, through the same value -> probability ->
    // texture path the render uses for submaps written with the default
    // correspondence cost bounds.
    mapping::ValueConversionTables conversion_tables;
    const std::vector<float>* const table =
        conversion_tables.GetConversionTable(mapping::kMaxCorrespondenceCost,
                                             mapping::kMinCorrespondenceCost,
                                             mapping::kMaxCorrespondenceCost);
    std::vector<int> value_of_gray(256, -1);
    for (int value = 1; value <= 32767; ++value) {
      const float probability =
          mapping::CorrespondenceCostToProbability((*table)[value]);
      const int g =
          KnownGray(PaintOver(ToTexturePixel(probability), kBackgroundGray));
      if (value_of_gray[g] < 0) value_of_gray[g] = value;
    }
    const int tile_cells =
        std::max(1, static_cast<int>(
                        std::lround(sw.fold_tile_m / options.grid.resolution)));
    const int tiles_x = (options.grid.width + tile_cells - 1) / tile_cells;
    for (int cell = 0; cell < num_cells; ++cell) {
      if (!painted[cell]) continue;
      int g = sw.fold_keep_gray ? KnownGray(render.gray()[cell])
                                : KnownGray(gray[cell]);
      if (value_of_gray[g] < 0) {
        // Not paintable by one submap (darker than one occupied submap, or
        // 128): the nearest paintable gray of the same class.
        ++layer.fold_unreachable;
        const CellClass cls = ClassifyGray(g);
        int best = -1;
        for (int d = 1; d < 256 && best < 0; ++d) {
          for (const int c : {g - d, g + d}) {
            if (c >= 0 && c < 256 && value_of_gray[c] >= 0 &&
                ClassifyGray(c) == cls && best < 0) {
              best = c;
            }
          }
        }
        CHECK_GE(best, 0);
        g = best;
      }
      const int row = cell / options.grid.width;
      const int col = cell % options.grid.width;
      Tile& tile = layer.tiles[(row / tile_cells) * tiles_x + col / tile_cells];
      tile.row0 = std::min(tile.row0, row);
      tile.row1 = std::max(tile.row1, row);
      tile.col0 = std::min(tile.col0, col);
      tile.col1 = std::max(tile.col1, col);
      tile.time = std::max(tile.time, time[cell]);
      tile.cells.emplace_back(cell, static_cast<uint16_t>(value_of_gray[g]));
      ++layer.fold_cells;
    }
  }

  return layer;
}

struct RewriteStats {
  int num_removed = 0;
  int num_suppressed = 0;
  int64_t num_blocked_stored = 0;
  int num_older_blocked = 0;
  int64_t cells_kept = 0;
  int64_t cells_carved = 0;
  int64_t cells_kept_unsampled = 0;
  size_t older_blocked_groups = 0;
  size_t submaps_dropped = 0;
  std::string trajectory_summary;
};

RewriteStats WriteCompactedPbstream(SubmapDecisions& submaps,
                                    const SettledLayer& layer,
                                    const std::string& input_filename,
                                    const std::string& output_filename) {
  RewriteStats stats;
  const CoverageMasks& coverage = submaps.coverage;
  const KofNRender& render = coverage.render;
  const KofNOptions& options = render.options();
  const auto& winner = render.winner();
  const auto& trajectories = render.trajectories();
  const auto& settling = coverage.settling;
  int newest_sequence = 0;
  for (const auto& trajectory : trajectories) {
    newest_sequence = std::max(newest_sequence, trajectory.metadata.sequence());
  }

  RewritePlan plan;
  int next_id = 0;
  std::ostringstream summary;
  bool older_blocked_written = false;
  // Cells in the blocked state whose value does not move into the older map
  // (unknown, or supplied by a patch that stays live): the older map holds
  // them as blocked, grouped by the patch after which patches may fill them.
  // Without this, once the blocking voters settle a single later patch would
  // fill the cell, which it could not before the compaction.
  std::map<std::pair<int64_t, int>, std::vector<int>> older_blocked;
  if (options.blocked_votes) {
    const std::vector<int>& until = render.blocked_until();
    for (size_t cell = 0; cell < until.size(); ++cell) {
      if (until[cell] < 0) continue;
      if (winner[cell] >= 0 && coverage.InOlderMap(winner[cell])) continue;
      older_blocked[render.BlockedKey(until[cell])].push_back(cell);
      ++stats.num_older_blocked;
    }
  }
  for (size_t t = 0; t < trajectories.size(); ++t) {
    const auto& trajectory = trajectories[t];
    const int trajectory_id = trajectory.trajectory_id;
    if (!coverage.InOlderMap(t)) {
      plan.new_trajectory_id[trajectory_id] = next_id++;
      if (options.blocked_votes) {
        // Freeze the patch's blocked cells as computed on this file: after
        // carving, the map it was rendered onto is no longer in the file.
        MergeMetadata metadata = trajectory.metadata;
        metadata.set_blocked_stored(true);
        *metadata.mutable_compaction_grid() = options.grid.ToProto();
        metadata.clear_blocked_cell_delta();
        std::vector<int> cells;
        const std::vector<uint8_t>& blocked =
            render.blocked(trajectory.live_index);
        for (size_t cell = 0; cell < blocked.size(); ++cell) {
          if (blocked[cell]) cells.push_back(cell);
        }
        for (const uint32_t delta : DeltaEncode(cells)) {
          metadata.add_blocked_cell_delta(delta);
        }
        stats.num_blocked_stored += cells.size();
        plan.metadata[trajectory_id] = metadata;
      }
      continue;
    }
    if (coverage.Folded(t)) {
      summary << "trajectory_" << trajectory_id << "=folded,"
              << trajectory.metadata.sequence() << "\n";
      continue;
    }
    MergeMetadata metadata = trajectory.metadata;
    if (settling.count(t) != 0) {
      metadata.set_role(MergeMetadata::SETTLED);
      metadata.set_settled_at_sequence(newest_sequence);
      metadata.clear_gated_submap_index();
      plan.drop_nodes.insert(trajectory_id);
    }
    const std::vector<SubmapId>& kept = submaps.kept_submaps[t];
    if (kept.empty() && metadata.role() == MergeMetadata::SETTLED) {
      ++stats.num_removed;
      summary << "trajectory_" << trajectory_id << "=removed,"
              << metadata.sequence() << "\n";
      continue;
    }
    plan.new_trajectory_id[trajectory_id] = next_id++;
    if (metadata.role() == MergeMetadata::BASE && !layer.tiles.empty()) {
      // The settled layer follows the base.
      const int layer_id = next_id++;
      plan.layer_after = trajectory_id;
      plan.layer_options_from = layer.layer_options_from;
      plan.layer_trajectory.set_trajectory_id(layer_id);
      MergeMetadata& layer_metadata = plan.layer_metadata;
      layer_metadata.set_role(MergeMetadata::SETTLED);
      layer_metadata.set_sequence(newest_sequence);
      layer_metadata.set_settled_at_sequence(newest_sequence);
      layer_metadata.set_traversal_id("settled_layer");
      *layer_metadata.mutable_compaction_grid() = options.grid.ToProto();
      const RenderGrid& grid = options.grid;
      int index = 0;
      for (const auto& entry : layer.tiles) {
        const Tile& tile = entry.second;
        const int num_x = tile.row1 - tile.row0 + 1;  // Cell index x: rows.
        const int num_y = tile.col1 - tile.col0 + 1;  // Cell index y: columns.
        auto* const pose = plan.layer_trajectory.add_submap();
        pose->set_submap_index(index);
        *pose->mutable_pose() =
            transform::ToProto(transform::Rigid3d::Identity());
        auto* const confirmed = layer_metadata.add_submap_last_confirmed();
        confirmed->set_submap_index(index);
        confirmed->set_timestamp(tile.time);
        mapping::proto::SerializedData data;
        auto* const submap = data.mutable_submap();
        submap->mutable_submap_id()->set_trajectory_id(layer_id);
        submap->mutable_submap_id()->set_submap_index(index);
        auto* const submap_2d = submap->mutable_submap_2d();
        *submap_2d->mutable_local_pose() =
            transform::ToProto(transform::Rigid3d::Identity());
        submap_2d->set_num_range_data(1);
        submap_2d->set_finished(true);
        auto* const proto_grid = submap_2d->mutable_grid();
        auto* const limits = proto_grid->mutable_limits();
        limits->set_resolution(grid.resolution);
        limits->mutable_max()->set_x(grid.origin.x() +
                                     (tile.col1 + 1) * grid.resolution);
        limits->mutable_max()->set_y(
            grid.origin.y() + (grid.height - tile.row0) * grid.resolution);
        limits->mutable_cell_limits()->set_num_x_cells(num_x);
        limits->mutable_cell_limits()->set_num_y_cells(num_y);
        std::vector<int> cells(static_cast<size_t>(num_x) * num_y, 0);
        int min_x = num_x, min_y = num_y, max_x = -1, max_y = -1;
        for (const auto& cell_value : tile.cells) {
          const int x = cell_value.first / grid.width - tile.row0;
          const int y = tile.col1 - cell_value.first % grid.width;
          cells[static_cast<size_t>(y) * num_x + x] = cell_value.second;
          min_x = std::min(min_x, x);
          min_y = std::min(min_y, y);
          max_x = std::max(max_x, x);
          max_y = std::max(max_y, y);
        }
        for (const int value : cells) proto_grid->add_cells(value);
        auto* const box = proto_grid->mutable_known_cells_box();
        box->set_min_x(min_x);
        box->set_min_y(min_y);
        box->set_max_x(max_x);
        box->set_max_y(max_y);
        proto_grid->mutable_probability_grid_2d();
        proto_grid->set_min_correspondence_cost(
            mapping::kMinCorrespondenceCost);
        proto_grid->set_max_correspondence_cost(
            mapping::kMaxCorrespondenceCost);
        plan.layer_submaps.push_back(std::move(data));
        ++index;
      }
    }
    metadata.clear_submap_last_confirmed();
    for (const SubmapId& id : kept) {
      auto* const entry = metadata.add_submap_last_confirmed();
      entry->set_submap_index(id.submap_index);
      entry->set_timestamp(
          render.submaps()[submaps.carves.at(id)].confirmed_time);
    }
    *metadata.mutable_compaction_grid() = options.grid.ToProto();
    if (options.blocked_votes && metadata.role() == MergeMetadata::BASE) {
      metadata.clear_older_blocked();
      for (const auto& group : older_blocked) {
        auto* const proto = metadata.add_older_blocked();
        proto->set_until_last_node_timestamp(group.first.first);
        proto->set_until_sequence(group.first.second);
        for (const uint32_t delta : DeltaEncode(group.second)) {
          proto->add_cell_delta(delta);
        }
      }
      older_blocked_written = true;
    }
    const std::vector<int> cells(submaps.suppressed[t].begin(),
                                 submaps.suppressed[t].end());
    metadata.clear_suppressed_cell_delta();
    for (const uint32_t delta : DeltaEncode(cells)) {
      metadata.add_suppressed_cell_delta(delta);
    }
    stats.num_suppressed += cells.size();
    plan.metadata[trajectory_id] = metadata;
    summary << "trajectory_" << trajectory_id << "="
            << RoleName(trajectory.metadata.role()) << "->"
            << RoleName(metadata.role()) << "," << metadata.sequence()
            << ",kept_submaps=" << kept.size()
            << ",suppressed_cells=" << cells.size() << "\n";
  }
  CHECK(older_blocked_written || older_blocked.empty())
      << "Blocked cells to record but no base trajectory.";
  // Submaps of the older map that keep nothing are dropped.
  std::map<int, std::set<int>> submaps_in_stream;
  {
    const mapping::proto::PoseGraph pose_graph =
        DeserializePoseGraphFromFile(input_filename);
    for (const auto& trajectory : pose_graph.trajectory()) {
      for (const auto& submap : trajectory.submap()) {
        const SubmapId id{trajectory.trajectory_id(), submap.submap_index()};
        const auto it =
            std::find_if(trajectories.begin(), trajectories.end(),
                         [&](const KofNRender::Trajectory& entry) {
                           return entry.trajectory_id == id.trajectory_id;
                         });
        CHECK(it != trajectories.end());
        if (coverage.InOlderMap(it - trajectories.begin()) &&
            submaps.carves.count(id) == 0) {
          plan.drop_submaps.insert(id);
        }
      }
    }
  }

  plan.edit_submap = [&](mapping::proto::Submap* const submap) {
    const SubmapId id{submap->submap_id().trajectory_id(),
                      submap->submap_id().submap_index()};
    const auto it = submaps.carves.find(id);
    if (it == submaps.carves.end()) return;
    auto* const grid = submap->mutable_submap_2d()->mutable_grid();
    const mapping::MapLimits limits(grid->limits());
    const int num_x = limits.cell_limits().num_x_cells;
    const int num_y = limits.cell_limits().num_y_cells;
    CHECK_EQ(grid->cells_size(), num_x * num_y);
    const auto mark =
        submaps.Marks(render.submaps()[it->second], grid->cells_size(),
                      submaps.carved_unreached.count(id) != 0);
    const auto kept_at = [&](const int x, const int y) {
      return x >= 0 && y >= 0 && x < num_x && y < num_y &&
             mark[y * num_x + x] == 2;
    };
    int min_x = std::numeric_limits<int>::max(), min_y = min_x;
    int max_x = -1, max_y = -1;
    for (int y = 0; y < num_y; ++y) {
      for (int x = 0; x < num_x; ++x) {
        const int index = y * num_x + x;
        if (grid->cells(index) == 0) continue;
        bool keep = mark[index] == 2;
        if (!keep && mark[index] == 0 &&
            (kept_at(x - 1, y) || kept_at(x + 1, y) || kept_at(x, y - 1) ||
             kept_at(x, y + 1))) {
          keep = true;
          ++stats.cells_kept_unsampled;
        }
        if (!keep) {
          grid->set_cells(index, 0);
          ++stats.cells_carved;
          continue;
        }
        ++stats.cells_kept;
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x);
        max_y = std::max(max_y, y);
      }
    }
    CHECK_GE(max_x, 0) << "Kept submap without known cells.";
    auto* const box = grid->mutable_known_cells_box();
    box->set_min_x(min_x);
    box->set_min_y(min_y);
    box->set_max_x(max_x);
    box->set_max_y(max_y);
  };

  {
    ProtoStreamReader rewrite_reader(input_filename);
    ProtoStreamWriter writer(output_filename);
    RewritePbstream(plan, &rewrite_reader, &writer);
    CHECK(writer.Close()) << "Could not write " << output_filename;
  }

  stats.older_blocked_groups = older_blocked.size();
  stats.submaps_dropped = plan.drop_submaps.size();
  stats.trajectory_summary = summary.str();
  return stats;
}

std::string FormatCompactSummary(const SubmapDecisions& submaps,
                                 const SettledLayer& layer,
                                 const RewriteStats& stats) {
  const CoverageMasks& coverage = submaps.coverage;
  const KofNRender& render = coverage.render;
  const SwitchOptions& sw = coverage.sw;
  const KofNOptions& options = render.options();
  const auto& winner = render.winner();
  const int num_cells = options.grid.num_cells();
  const auto& trajectories = render.trajectories();
  const auto& live = render.live();
  const int keep_live = options.EffectiveKeepLive();
  const int num_settling = coverage.settling.size();
  const double drop_covered = sw.drop_covered;
  const int drop_covered_c = sw.drop_covered_c;
  std::ostringstream result;
  result << "patches=" << live.size() << "\n"
         << "settled_now=" << num_settling << "\n"
         << "trajectories_removed=" << stats.num_removed << "\n"
         << "submaps_dropped=" << stats.submaps_dropped << "\n"
         << "submaps_kept_in_older_map=" << submaps.carves.size() << "\n"
         << "cells_kept=" << stats.cells_kept << "\n"
         << "cells_kept_unsampled_neighbour=" << stats.cells_kept_unsampled
         << "\n"
         << "cells_carved=" << stats.cells_carved << "\n"
         << "suppressed_cells=" << stats.num_suppressed << "\n"
         << stats.trajectory_summary;
  // Phase 5 keys only when a Phase 5 option is set, so that the Phase 3
  // summary stays as it was.
  if (options.keep_live > 0 || options.blocked_votes || options.retire_c > 0 ||
      drop_covered > 0. || sw.AnyVariant()) {
    result << "keep_live=" << keep_live << "\n"
           << "patches_staying_live=" << live.size() - num_settling << "\n"
           << "blocked_cells_stored=" << stats.num_blocked_stored << "\n"
           << "older_blocked_cells=" << stats.num_older_blocked << "\n"
           << "older_blocked_groups=" << stats.older_blocked_groups << "\n";
  }
  if (drop_covered > 0.) {
    std::map<std::string, int> dropped_by_role;
    for (const int s : submaps.dropped_below) {
      const int t = render.submaps()[s].trajectory_index;
      ++dropped_by_role[coverage.RoleOf(t)];
    }
    result << "drop_covered=" << drop_covered << "\n"
           << "drop_covered_c=" << drop_covered_c << "\n"
           << "submaps_tested_covered=" << submaps.num_tested << "\n"
           << "submaps_covered_80_to_threshold=" << submaps.num_near << "\n"
           << "submaps_dropped_covered=" << submaps.dropped_below.size()
           << "\n";
    for (const auto& entry : dropped_by_role) {
      result << "submaps_dropped_covered_" << entry.first << "=" << entry.second
             << "\n";
    }
    std::string hist;
    for (const auto& entry : submaps.covered_hist) {
      hist += (hist.empty() ? "" : ",") + entry.first + ":" +
              std::to_string(entry.second);
    }
    result << "covered_share_decile_hist=" << hist << "\n"
           << "cells_dropped_unknown=" << submaps.cells_dropped_unknown << "\n"
           << "cells_dropped_blend=" << submaps.cells_dropped_blend << "\n";
  }
  // Switch variant keys only when a variant is set, so that the summary of
  // the plain switch stays as it was.
  if (sw.AnyVariant()) {
    result << "drop_unreached=" << (sw.unreached ? 1 : 0) << "\n"
           << "drop_min_keep=" << sw.min_keep << "\n"
           << "drop_min_reached=" << sw.min_reached << "\n"
           << "drop_blocked=" << (sw.blocked ? 1 : 0) << "\n"
           << "drop_pooled=" << (sw.pooled ? 1 : 0) << "\n"
           << "drop_pooled_all_newer=" << (sw.pooled_all_newer ? 1 : 0) << "\n"
           << "drop_reach=" << (sw.reach ? 1 : 0) << "\n"
           << "drop_supplied_below=" << sw.supplied_below << "\n"
           << "pooled_fill=" << (options.pooled_fill ? 1 : 0) << "\n";
    std::map<std::string, int64_t> counts;
    for (const Decision& decision : submaps.decisions) {
      const std::string role =
          coverage.RoleOf(render.submaps()[decision.s].trajectory_index);
      ++counts["submaps_considered_" + role];
      if (decision.test.share >= 0.) ++counts["submaps_tested_" + role];
      if (decision.test.share >= drop_covered && drop_covered > 0.) {
        ++counts["submaps_passed_" + role];
      }
      switch (decision.action) {
        case Action::kKeep:
          break;
        case Action::kCarveUnreached:
          ++counts["submaps_carved_unreached_" + role];
          break;
        case Action::kDropCovered:
          ++counts["submaps_dropped_whole_" + role];
          break;
        case Action::kDropMinKeep:
          ++counts["submaps_dropped_min_keep_" + role];
          break;
        case Action::kDropArea:
          ++counts["submaps_dropped_area_" + role];
          break;
      }
    }
    // Cells of the submaps that passed: kept (by reason, once per map cell,
    // the first reason in 1..3 that some carved submap keeps it for) and,
    // with 'keep_weak', removed by why.
    std::vector<uint8_t> kept_code(num_cells, 0);
    // Only with 'keep_weak', so that the summaries of the other variants
    // stay as they were.
    const bool keep_weak_keys =
        sw.keep_weak || sw.keep_weak_shown || sw.blocked_min != 1;
    for (const Decision& decision : submaps.decisions) {
      if (!keep_weak_keys) break;
      if (!(decision.test.share >= drop_covered && drop_covered > 0.)) continue;
      const auto& samples = render.submaps()[decision.s];
      for (size_t i = 0; i < samples.cell.size(); ++i) {
        const int cell = samples.cell[i];
        if (winner[cell] != samples.trajectory_index) continue;
        const bool own = OwnConfident(samples, i);
        const int reason = coverage.KeepReason(cell, own);
        if (reason != 0 && decision.action == Action::kCarveUnreached) {
          uint8_t& code = kept_code[cell];
          code = code == 0 ? reason : std::min<uint8_t>(code, reason);
        }
        // Removed because the submap's own value is not confident although
        // the map shows a confident class and the replacement is weaker:
        // these turn confident -> in-between unless judged by the shown class.
        if (sw.keep_weak && !own && coverage.staying_data[cell] &&
            IsConfidentClass(ClassifyGray(render.gray()[cell])) &&
            !IsConfidentClass(coverage.replacement[cell]) &&
            coverage.Reached(cell)) {
          ++counts["switch_samples_own_weak_shown_confident_replacement_weak"];
        }
        if (reason == 0 && sw.keep_weak) {
          ++counts[!coverage.staying_data[cell]
                       ? "switch_samples_removed_blocked"
                   : own ? "switch_samples_removed_replaced_confident"
                         : "switch_samples_removed_own_unconfident"];
        }
        static const char* const kReasons[] = {
            "switch_samples_removed", "switch_samples_kept_unreached",
            "switch_samples_kept_weak", "switch_samples_kept_under_blocked"};
        ++counts[kReasons[reason]];
      }
    }
    for (int cell = 0; keep_weak_keys && cell < num_cells; ++cell) {
      if (kept_code[cell] == 1) ++counts["switch_cells_kept_unreached"];
      if (kept_code[cell] == 2) ++counts["switch_cells_kept_weak"];
      if (kept_code[cell] == 3) ++counts["switch_cells_kept_under_blocked"];
    }
    if (keep_weak_keys) {
      counts["drop_keep_weak"] = sw.keep_weak ? 1 : 0;
      counts["drop_blocked_min"] = sw.blocked_min;
    }
    if (sw.overlap_consistent) {
      int64_t forced_cells = 0, forced_samples = 0, emptied = 0;
      std::vector<uint8_t> from_other(num_cells, 0);
      for (int cell = 0; cell < num_cells; ++cell)
        forced_cells += submaps.forced[cell];
      for (const Decision& decision : submaps.decisions) {
        if (decision.test.share >= drop_covered) continue;  // Passed.
        const auto& samples = render.submaps()[decision.s];
        for (size_t i = 0; i < samples.cell.size(); ++i) {
          const int cell = samples.cell[i];
          if (winner[cell] != samples.trajectory_index || !submaps.forced[cell])
            continue;
          ++forced_samples;
          from_other[cell] = 1;
        }
        emptied += decision.action == Action::kDropArea &&
                   decision.supplied_after == 0;
      }
      int64_t from_other_cells = 0;
      for (const uint8_t v : from_other) from_other_cells += v;
      counts["overlap_cells_removed_everywhere"] = forced_cells;
      counts["overlap_cells_removed_from_non_passing"] = from_other_cells;
      counts["overlap_samples_removed_from_non_passing"] = forced_samples;
      counts["overlap_submaps_emptied"] = emptied;
    }
    if (sw.fold_settled) {
      int folded_trajectories = 0;
      for (size_t t = 0; t < trajectories.size(); ++t)
        folded_trajectories += coverage.Folded(t);
      counts["fold_trajectories"] = folded_trajectories;
      counts["fold_tiles"] = layer.tiles.size();
      counts["fold_cells"] = layer.fold_cells;
      counts["fold_gray_unreachable"] = layer.fold_unreachable;
      counts["fold_tile_cells"] =
          std::max(1, static_cast<int>(std::lround(sw.fold_tile_m /
                                                   options.grid.resolution)));
    }
    if (sw.no_partial) {
      counts["no_partial_cells"] = submaps.no_partial_cells;
      counts["no_partial_suppressed"] = submaps.no_partial_suppressed;
      counts["no_partial_submaps_undropped"] = submaps.no_partial_undropped;
    }
    counts["submaps_dropped_any"] = submaps.num_dropped_any;
    counts["submaps_carved_unreached"] = submaps.carved_unreached.size();
    for (const auto& entry : submaps.cell_counts)
      counts[entry.first] = entry.second;
    for (const auto& entry : counts) {
      result << entry.first << "=" << entry.second << "\n";
    }
  }
  return result.str();
}

}  // namespace

std::string CompactPbstream(const KofNOptions& options,
                            const std::string& input_filename,
                            const std::string& output_filename,
                            const SwitchOptions& switch_options) {
  ValidateSwitchOptions(options, switch_options);
  ProtoStreamReader reader(input_filename);
  const KofNRender render(options, &reader);
  // Patches older than the newest 'keep_live' settle.
  const std::vector<int>& live = render.live();
  const int keep_live = options.EffectiveKeepLive();
  CHECK_GE(keep_live, options.window_n)
      << "-keep_live must keep at least the last -window_n patches.";
  const int num_settling =
      std::max(0, static_cast<int>(live.size()) - keep_live);
  const std::set<int> settling(live.begin(), live.begin() + num_settling);

  const auto coverage = ComputeCoverageMasks(render, switch_options, settling);
  auto submaps = EvaluateSubmapDecisions(coverage);
  const auto layer = BuildSettledTiles(submaps);
  const auto stats =
      WriteCompactedPbstream(submaps, layer, input_filename, output_filename);
  return FormatCompactSummary(submaps, layer, stats);
}

int pbstream_compact(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nCompacts a merged pbstream without changing its K-of-N render on "
        "the given grid: settles patches older than the last N, carves the "
        "base and settled trajectories down to the cells they win, drops "
        "empty submaps. See CompactPbstream."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " <input_filename> <output_filename> -origin 'x,y' -size "
        "'width,height' [-resolution 0.05] [-window_n 3] [-window_k 2] "
        "[-keep_live N] [-retire_c 0] [-blocked_votes] "
        "[-drop_covered 0] [-drop_covered_c 3] [-compact_drop_mask <png>] "
        "[-drop_unreached] [-drop_min_keep 0] [-drop_min_reached 0] "
        "[-drop_blocked] [-drop_pooled] [-drop_reach] [-pooled_fill] "
        "[-drop_supplied_below 0] [-drop_keep_weak] [-drop_blocked_min 1] "
        "[-drop_pooled_all_newer] [-debug -compact_submap_csv <csv>] "
        "[-compact_cell_layers <png>] "
        "[-compact_summary <file>]"
        "\n  -keep_live settles every patch except the newest keep_live "
        "(default -window_n). Pass the same K-of-N options as to render.";
  google::SetUsageMessage(ss.str());
  if (argc < 4 || FLAGS_origin.empty() || FLAGS_size.empty()) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_compact");
    return EXIT_FAILURE;
  }
  const KofNOptions options = BuildKofNOptionsFromFlags(
      ParseGridFlags(), /*use_observation_flags=*/false);
  SwitchOptions switch_options;
  switch_options.drop_covered = FLAGS_drop_covered;
  switch_options.drop_covered_c = FLAGS_drop_covered_c;
  switch_options.unreached = FLAGS_drop_unreached;
  switch_options.min_keep = FLAGS_drop_min_keep;
  switch_options.min_reached = FLAGS_drop_min_reached;
  switch_options.blocked = FLAGS_drop_blocked;
  switch_options.pooled = FLAGS_drop_pooled;
  switch_options.pooled_all_newer = FLAGS_drop_pooled_all_newer;
  switch_options.reach = FLAGS_drop_reach;
  switch_options.supplied_below = FLAGS_drop_supplied_below;
  switch_options.keep_weak = FLAGS_drop_keep_weak;
  switch_options.blocked_min = FLAGS_drop_blocked_min;
  switch_options.keep_weak_shown = FLAGS_drop_keep_weak_shown;
  switch_options.overlap_consistent = FLAGS_drop_overlap_consistent;
  switch_options.overlap_replaced_only = FLAGS_drop_overlap_replaced_only;
  switch_options.keep_layer_filename = FLAGS_compact_keep_layer;
  switch_options.fold_settled = FLAGS_fold_settled;
  switch_options.no_partial = FLAGS_drop_no_partial;
  switch_options.fold_tile_m = FLAGS_fold_tile_m;
  switch_options.fold_keep_gray = FLAGS_fold_keep_gray;
  switch_options.drop_mask_filename = FLAGS_compact_drop_mask;
  switch_options.submap_csv_filename = FLAGS_compact_submap_csv;
  switch_options.cell_layers_filename = FLAGS_compact_cell_layers;
  const std::string summary =
      CompactPbstream(options, argv[2], argv[3], switch_options);
  LOG(INFO) << "Compacted \"" << argv[2] << "\" into \"" << argv[3] << "\":\n"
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
