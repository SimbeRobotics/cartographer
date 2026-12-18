/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#ifndef CARTOGRAPHER_IO_INTERNAL_PBSTREAM_ALIGN_H_
#define CARTOGRAPHER_IO_INTERNAL_PBSTREAM_ALIGN_H_

namespace cartographer {
namespace io {

// Refines a patch against a frozen base using scan matches as constraints.
// Writes only the patch, with optimized poses.
int pbstream_align(int argc, char* argv[]);

}  // namespace io
}  // namespace cartographer

#endif  // CARTOGRAPHER_IO_INTERNAL_PBSTREAM_ALIGN_H_
