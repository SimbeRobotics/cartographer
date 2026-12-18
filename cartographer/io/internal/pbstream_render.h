/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_RENDER_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_RENDER_H_

#include <cstdint>
#include <set>
#include <vector>

#include "Eigen/Core"
#include "cartographer/io/proto_stream_interface.h"
#include "cartographer/mapping/id.h"

namespace cartographer {
namespace io {

struct RenderOptions {
  // Map frame position of the bottom left corner, as a ROS map yaml 'origin'.
  Eigen::Vector2d origin;
  int width;
  int height;
  double resolution;
  bool include_unfinished_submaps;
  // See 'RenderPbstream'.
  bool composite_within_trajectory;
  // Submaps left out of the render.
  std::set<mapping::SubmapId> skip_submaps;
};

// Row-major images, row 0 at the top (largest y), as in a PGM.
struct RenderResult {
  int width;
  int height;
  // Gray as painted by the stock submap texture for the winner, 205 where no
  // submap knows the cell.
  std::vector<uint8_t> gray;
  // Universal time of the freshest node of the winning submap (the freshest
  // submap knowing the cell in the winning composite), -1 if unknown.
  std::vector<int64_t> time;
  // Trajectory id of the winner, -1 if unknown.
  std::vector<int> trajectory_id;
};

// Renders the 2D submaps of a pbstream into the map frame cell by cell. Where
// several submaps know a cell, the freshest submap (by its freshest node) that
// is confident about the cell wins; if none is confident, the freshest that
// knows it. Confident means occupied or free under the ROS map thresholds
// occupied_thresh 0.65 and free_thresh 0.196 applied to the gray.
// With 'composite_within_trajectory', the submaps of each trajectory are first
// composited as the stock map painter does, and the rule above picks between
// trajectories, using the freshest submap of the trajectory that knows the
// cell for its time.
RenderResult RenderPbstream(const RenderOptions& options,
                            ProtoStreamReaderInterface* reader);

int pbstream_render(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_RENDER_H_
