/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_TRIM_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_TRIM_H_

#include <string>

#include "cartographer/io/internal/pbstream_kofn.h"

namespace cartographer {
namespace io {

// Trim after a merge. A cell is stale when at least n fresher patches
// are confident there (or blocked, if enabled). Remove unneeded submaps
// and orphaned nodes. Optionally carve stale cells from kept submaps.
struct TrimOptions {
  int n = 3;
  double min_area_m2 = 0.;
  bool blocked = true;
  bool carve = false;
  // Positive values replace the area threshold with a covered fraction
  // and protect the n freshest patches.
  double min_share = 0.;
  std::string submap_csv_filename;
  // PNG on the grid: 1 where every deleted submap sampling the cell was
  // covered there (at least 'n' fresher confident, or blocked, patches), 2
  // where some deleted submap was not, 0 elsewhere.
  std::string cell_layer_filename;
};

// Returns a key=value summary.
std::string TrimPbstream(const KofNOptions& options,
                         const std::string& input_filename,
                         const std::string& output_filename,
                         const TrimOptions& trim_options);

int pbstream_trim(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_TRIM_H_
