/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_COMPACT_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_COMPACT_H_

#include <string>

#include "cartographer/io/internal/pbstream_kofn.h"

namespace cartographer {
namespace io {

// With drop_covered > 0, switch to newer patches where enough of a
// submap's confident cells are covered by at least drop_covered_c votes.
// The variants below control which cells count and which survive.
struct SwitchOptions {
  double drop_covered = 0.;
  int drop_covered_c = 3;
  // Test only reached cells and retain unreached cells on a switch.
  bool unreached = false;
  int min_keep = 0;
  int min_reached = 0;
  bool blocked = false;
  // Accept matching pooled log-odds from newer patches.
  bool pooled = false;
  // Include settling patches in the pooled test. Only live patches supply cells.
  bool pooled_all_newer = false;
  // Count any data or blocked ray as reach, regardless of class.
  bool reach = false;
  // Keep confident cells until a live patch can replace them confidently,
  // or no live patch has data and at least blocked_min newer patches block them.
  // For weak cells, any replacement data suffices.
  bool keep_weak = false;
  // Judge confidence by the displayed composite instead of the submap.
  bool keep_weak_shown = false;
  int blocked_min = 1;
  // Remove replaced or cleared cells across overlapping submaps of the same
  // trajectory unless a passing submap keeps them.
  bool overlap_consistent = false;
  // Propagate only confident replacements across overlaps.
  bool overlap_replaced_only = false;
  // PNG on the grid: 1 / 2 / 3 = the first reason (unreached / weak /
  // under-blocked) a passing submap keeps the cell for, 4 = removed from the
  // other submaps too ('overlap_consistent'), 0 elsewhere.
  std::string keep_layer_filename;
  // Combine settled trajectories into a single layer of non-overlapping
  // tiles on the compaction grid. The base remains separate.
  bool fold_settled = false;
  double fold_tile_m = 12.8;
  // Preserve the pre-carving composite gray in each folded cell.
  bool fold_keep_gray = false;
  // Keep or remove all contributions to a cell together to preserve blends.
  bool no_partial = false;
  int supplied_below = 0;
  std::string drop_mask_filename;
  // Per older-map submap: test counts and what happened to it.
  std::string submap_csv_filename;
  // RGB PNG on the grid, at cells an older-map trajectory wins: R = newer
  // patches with data, G = newer patches showing the rendered class, B =
  // newer patches blocked, +128 where the pooled test holds.
  std::string cell_layers_filename;

  // Enable additional summary fields only for switch variants.
  bool AnyVariant() const {
    return unreached || min_keep > 0 || min_reached > 0 || blocked || pooled ||
           pooled_all_newer || reach || supplied_below > 0 || keep_weak ||
           keep_weak_shown || blocked_min != 1 || overlap_consistent ||
           overlap_replaced_only || fold_settled || no_partial;
  }
};

// Settle patches outside the live window and carve losing cells from
// the older map. The default preserves the K-of-N render on options.grid.
// Switch rules may change it. Returns a key=value summary.
std::string CompactPbstream(const KofNOptions& options,
                            const std::string& input_filename,
                            const std::string& output_filename,
                            const SwitchOptions& switch_options = {});

int pbstream_compact(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_COMPACT_H_
