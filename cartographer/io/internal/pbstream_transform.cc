/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_transform.h"

#include <sstream>
#include <string>
#include <vector>

#include "absl/strings/str_split.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/transform/transform.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

// Transform in the map frame.
DEFINE_string(pose, "",
              "Rigid 2D transform 'x,y,theta' (meters, radians) applied on the "
              "left of every global pose.");

namespace cartographer {
namespace io {
namespace {

// Left-multiplies without the normalization 'Rigid3d::operator*' applies, so
// that the identity reproduces every pose bit for bit.
void ApplyTo(const transform::Rigid3d& map_from_input,
             transform::proto::Rigid3d* pose) {
  const transform::Rigid3d input = transform::ToRigid3(*pose);
  *pose = transform::ToProto(transform::Rigid3d(
      map_from_input.rotation() * input.translation() +
          map_from_input.translation(),
      map_from_input.rotation() * input.rotation()));
}

transform::Rigid3d ParsePose(const std::string& value) {
  const std::vector<std::string> parts = absl::StrSplit(value, ',');
  CHECK_EQ(parts.size(), 3) << "-pose must be 'x,y,theta', got: " << value;
  return transform::Embed3D(transform::Rigid2d(
      {std::stod(parts[0]), std::stod(parts[1])}, std::stod(parts[2])));
}

}  // namespace

void TransformPbstream(const transform::Rigid3d& map_from_input,
                       ProtoStreamReaderInterface* const reader,
                       ProtoStreamWriterInterface* const writer) {
  ProtoStreamDeserializer deserializer(reader);
  writer->WriteProto(deserializer.header());

  mapping::proto::SerializedData pose_graph;
  *pose_graph.mutable_pose_graph() = deserializer.pose_graph();
  for (auto& trajectory :
       *pose_graph.mutable_pose_graph()->mutable_trajectory()) {
    for (auto& node : *trajectory.mutable_node()) {
      ApplyTo(map_from_input, node.mutable_pose());
    }
    for (auto& submap : *trajectory.mutable_submap()) {
      ApplyTo(map_from_input, submap.mutable_pose());
    }
  }
  for (auto& landmark :
       *pose_graph.mutable_pose_graph()->mutable_landmark_poses()) {
    ApplyTo(map_from_input, landmark.mutable_global_pose());
  }
  writer->WriteProto(pose_graph);

  mapping::proto::SerializedData options;
  *options.mutable_all_trajectory_builder_options() =
      deserializer.all_trajectory_builder_options();
  writer->WriteProto(options);

  mapping::proto::SerializedData proto;
  while (deserializer.ReadNextSerializedData(&proto)) {
    if (proto.has_trajectory_data() &&
        proto.trajectory_data().has_fixed_frame_origin_in_map()) {
      ApplyTo(map_from_input, proto.mutable_trajectory_data()
                                  ->mutable_fixed_frame_origin_in_map());
    }
    writer->WriteProto(proto);
  }
  CHECK(reader->eof());
}

int pbstream_transform(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nApplies a rigid 2D transform to the global poses of all nodes "
        "and submaps of a pbstream, e.g. to move a map into another frame."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " -pose 'x,y,theta' <input_filename> <output_filename>";
  google::SetUsageMessage(ss.str());

  if (argc < 4 || FLAGS_pose.empty()) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_transform");
    return EXIT_FAILURE;
  }
  const transform::Rigid3d map_from_input = ParsePose(FLAGS_pose);
  LOG(INFO) << "Transforming \"" << argv[2] << "\" by " << map_from_input
            << " into \"" << argv[3] << "\"";
  ProtoStreamReader input(argv[2]);
  ProtoStreamWriter output(argv[3]);
  TransformPbstream(map_from_input, &input, &output);
  CHECK(output.Close()) << "Could not write pbstream file to: " << argv[3];
  return EXIT_SUCCESS;
}

}  // namespace io
}  // namespace cartographer
