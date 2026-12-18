/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_MERGE_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_MERGE_H_

#include <map>
#include <string>
#include <vector>

namespace cartographer {
namespace io {

// Applied to every trajectory in annotate or to the last input in merge.
struct AnnotationOptions {
  std::string role;
  std::string traversal;
  std::string metrics;
  std::string gated_submaps;
};

// Loads every pbstream in 'input_filenames' frozen into one 2D MapBuilder, in
// order, and serializes the result to 'output_filename'. Unfinished submaps are
// kept. Returns the trajectory id remapping of each input, in input order.
//
// Frozen loading registers node-to-submap membership but drops the serialized
// constraints and sensor data. The inputs' constraints are written back,
// remapped, so the output keeps its INTRA_SUBMAP membership when loaded again,
// and so are their submap poses, which 'PoseGraph2D' only keeps in 2D.
std::vector<std::map<int, int>> MergePbstreams(
    const std::vector<std::string>& input_filenames,
    const std::string& output_filename,
    const AnnotationOptions& annotation = {});

void AnnotatePbstream(const std::string& input_filename,
                      const std::string& output_filename,
                      const AnnotationOptions& annotation);

int pbstream_merge(int argc, char* argv[]);
int pbstream_annotate(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_MERGE_H_
