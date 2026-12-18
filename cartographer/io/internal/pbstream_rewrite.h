/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_REWRITE_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_REWRITE_H_

#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "cartographer/io/internal/pbstream_kofn.h"
#include "cartographer/io/proto_stream_interface.h"
#include "cartographer/mapping/proto/serialization.pb.h"

namespace cartographer {
namespace io {

// How to rewrite a pbstream, by input trajectory id.
struct RewritePlan {
  // Kept trajectories map to their new id; others are removed.
  std::map<int, int> new_trajectory_id;
  // Trajectories that lose their nodes, constraints and sensor data.
  std::set<int> drop_nodes;
  std::set<mapping::SubmapId> drop_submaps;
  // Replaced metadata.
  std::map<int, MergeMetadata> metadata;
  // Called on every kept submap before it is written.
  std::function<void(mapping::proto::Submap*)> edit_submap;
  // Fold: a trajectory written after input trajectory 'layer_after', with
  // the options of input trajectory 'layer_options_from' and
  // 'layer_metadata', and its submaps written before the input's.
  int layer_after = -1;
  int layer_options_from = -1;
  mapping::proto::Trajectory layer_trajectory;
  MergeMetadata layer_metadata;
  std::vector<mapping::proto::SerializedData> layer_submaps;
  // Single nodes removed (with their constraints) from kept trajectories.
  std::set<mapping::NodeId> drop_node_ids;
  // If set: serialized bytes of the node messages written and dropped.
  int64_t* node_bytes_written = nullptr;
  int64_t* node_bytes_dropped = nullptr;
};

void RewritePbstream(const RewritePlan& plan,
                     ProtoStreamReaderInterface* reader,
                     ProtoStreamWriterInterface* writer);
std::vector<uint32_t> DeltaEncode(const std::vector<int>& sorted_cells);

// Removes trajectory 'trajectory_id' (nodes, submaps, constraints, sensor
// data, options) and renumbers the later ones.
void RemoveTrajectory(int trajectory_id, const std::string& input_filename,
                      const std::string& output_filename);

int pbstream_remove_trajectory(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_REWRITE_H_
