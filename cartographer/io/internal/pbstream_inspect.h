/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_INSPECT_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_INSPECT_H_

namespace cartographer {
namespace io {

// Scripts rely on the exact stdout formats of these commands.

// facts <file>: per-trajectory node/submap counts, node time span, point-cloud
// presence in serialized nodes, submap grid facts, constraint counts.
int pbstream_facts(int argc, char* argv[]);

// first-pose <file>: per trajectory, the global 2D pose of the first node and
// of submap 0, and the bounding box of node positions.
int pbstream_first_pose(int argc, char* argv[]);

// posediff <A> <B> [a_traj:b_traj ...]: compares the global poses and
// constraints of two pbstreams. Without a mapping, every trajectory of A is
// compared with the same id in B.
int pbstream_posediff(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_INSPECT_H_
