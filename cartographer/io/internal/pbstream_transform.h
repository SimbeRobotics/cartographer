/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_TRANSFORM_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_TRANSFORM_H_

#include "cartographer/io/proto_stream_interface.h"
#include "cartographer/transform/rigid_transform.h"

namespace cartographer {
namespace io {

// Copies a pbstream from 'reader' to 'writer', left-multiplying every global
// pose (nodes, submaps, landmarks, fixed frame origins) by 'map_from_input'.
// Local poses and constraints are relative and stay unchanged.
void TransformPbstream(const transform::Rigid3d& map_from_input,
                       ProtoStreamReaderInterface* reader,
                       ProtoStreamWriterInterface* writer);

int pbstream_transform(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_TRANSFORM_H_
