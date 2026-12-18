/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_rewrite.h"

#include <algorithm>
#include <limits>
#include <sstream>
#include <utility>

#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

// remove-trajectory selection.
DEFINE_int32(id, -1,
             "remove-trajectory: id of the trajectory to remove; -1 removes "
             "the newest patch.");

namespace cartographer {
namespace io {

using mapping::SubmapId;

void RewritePbstream(const RewritePlan& plan,
                     ProtoStreamReaderInterface* const reader,
                     ProtoStreamWriterInterface* const writer) {
  ProtoStreamDeserializer deserializer(reader);
  writer->WriteProto(deserializer.header());
  const mapping::proto::PoseGraph& input = deserializer.pose_graph();
  const auto kept = [&plan](const int trajectory_id) {
    return plan.new_trajectory_id.count(trajectory_id) != 0;
  };
  const auto with_nodes = [&](const int trajectory_id) {
    return kept(trajectory_id) && plan.drop_nodes.count(trajectory_id) == 0;
  };

  mapping::proto::SerializedData pose_graph_data;
  mapping::proto::PoseGraph& pose_graph = *pose_graph_data.mutable_pose_graph();
  for (const auto& constraint : input.constraint()) {
    const int node_trajectory = constraint.node_id().trajectory_id();
    const int submap_trajectory = constraint.submap_id().trajectory_id();
    if (!with_nodes(node_trajectory) || !kept(submap_trajectory) ||
        plan.drop_node_ids.count(mapping::NodeId{
            node_trajectory, constraint.node_id().node_index()}) != 0 ||
        plan.drop_nodes.count(submap_trajectory) != 0 ||
        plan.drop_submaps.count(SubmapId{
            submap_trajectory, constraint.submap_id().submap_index()}) != 0) {
      continue;
    }
    auto* const copy = pose_graph.add_constraint();
    *copy = constraint;
    copy->mutable_node_id()->set_trajectory_id(
        plan.new_trajectory_id.at(node_trajectory));
    copy->mutable_submap_id()->set_trajectory_id(
        plan.new_trajectory_id.at(submap_trajectory));
  }
  mapping::proto::SerializedData options_data;
  auto& options = *options_data.mutable_all_trajectory_builder_options();
  for (int i = 0; i < input.trajectory_size(); ++i) {
    const auto& trajectory = input.trajectory(i);
    const int trajectory_id = trajectory.trajectory_id();
    if (!kept(trajectory_id)) continue;
    auto* const copy = pose_graph.add_trajectory();
    copy->set_trajectory_id(plan.new_trajectory_id.at(trajectory_id));
    if (with_nodes(trajectory_id)) {
      for (const auto& node : trajectory.node()) {
        if (plan.drop_node_ids.count(
                mapping::NodeId{trajectory_id, node.node_index()}) == 0) {
          *copy->add_node() = node;
        }
      }
    }
    for (const auto& submap : trajectory.submap()) {
      if (plan.drop_submaps.count(
              SubmapId{trajectory_id, submap.submap_index()}) == 0) {
        *copy->add_submap() = submap;
      }
    }
    auto* const options_copy = options.add_options_with_sensor_ids();
    *options_copy =
        deserializer.all_trajectory_builder_options().options_with_sensor_ids(
            i);
    const auto it = plan.metadata.find(trajectory_id);
    if (it != plan.metadata.end()) {
      *options_copy->mutable_map_merge_metadata() = it->second;
    }
    if (trajectory_id == plan.layer_after) {
      *pose_graph.add_trajectory() = plan.layer_trajectory;
      int from = -1;
      for (int j = 0; j < input.trajectory_size(); ++j) {
        if (input.trajectory(j).trajectory_id() == plan.layer_options_from) {
          from = j;
        }
      }
      CHECK_GE(from, 0);
      auto* const layer_options = options.add_options_with_sensor_ids();
      *layer_options =
          deserializer.all_trajectory_builder_options().options_with_sensor_ids(
              from);
      *layer_options->mutable_map_merge_metadata() = plan.layer_metadata;
    }
  }
  *pose_graph.mutable_landmark_poses() = input.landmark_poses();
  writer->WriteProto(pose_graph_data);
  writer->WriteProto(options_data);
  for (const auto& submap : plan.layer_submaps) writer->WriteProto(submap);

  mapping::proto::SerializedData proto;
  while (deserializer.ReadNextSerializedData(&proto)) {
    switch (proto.data_case()) {
      case mapping::proto::SerializedData::kSubmap: {
        auto* const submap = proto.mutable_submap();
        const int trajectory_id = submap->submap_id().trajectory_id();
        if (!kept(trajectory_id) ||
            plan.drop_submaps.count(SubmapId{
                trajectory_id, submap->submap_id().submap_index()}) != 0) {
          continue;
        }
        if (plan.edit_submap) plan.edit_submap(submap);
        submap->mutable_submap_id()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      case mapping::proto::SerializedData::kNode: {
        const int trajectory_id = proto.node().node_id().trajectory_id();
        if (!with_nodes(trajectory_id) ||
            plan.drop_node_ids.count(mapping::NodeId{
                trajectory_id, proto.node().node_id().node_index()}) != 0) {
          if (plan.node_bytes_dropped != nullptr) {
            *plan.node_bytes_dropped += proto.ByteSizeLong();
          }
          continue;
        }
        if (plan.node_bytes_written != nullptr) {
          *plan.node_bytes_written += proto.ByteSizeLong();
        }
        proto.mutable_node()->mutable_node_id()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      case mapping::proto::SerializedData::kTrajectoryData: {
        const int trajectory_id = proto.trajectory_data().trajectory_id();
        if (!kept(trajectory_id)) continue;
        proto.mutable_trajectory_data()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      case mapping::proto::SerializedData::kImuData: {
        const int trajectory_id = proto.imu_data().trajectory_id();
        if (!with_nodes(trajectory_id)) continue;
        proto.mutable_imu_data()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      case mapping::proto::SerializedData::kOdometryData: {
        const int trajectory_id = proto.odometry_data().trajectory_id();
        if (!with_nodes(trajectory_id)) continue;
        proto.mutable_odometry_data()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      case mapping::proto::SerializedData::kFixedFramePoseData: {
        const int trajectory_id = proto.fixed_frame_pose_data().trajectory_id();
        if (!with_nodes(trajectory_id)) continue;
        proto.mutable_fixed_frame_pose_data()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      case mapping::proto::SerializedData::kLandmarkData: {
        const int trajectory_id = proto.landmark_data().trajectory_id();
        if (!with_nodes(trajectory_id)) continue;
        proto.mutable_landmark_data()->set_trajectory_id(
            plan.new_trajectory_id.at(trajectory_id));
        break;
      }
      default:
        LOG(FATAL) << "Unexpected message in stream: " << proto.data_case();
    }
    writer->WriteProto(proto);
  }
  CHECK(reader->eof());
}

std::vector<uint32_t> DeltaEncode(const std::vector<int>& sorted_cells) {
  std::vector<uint32_t> deltas;
  int previous = 0;
  for (const int cell : sorted_cells) {
    deltas.push_back(cell - previous);
    previous = cell;
  }
  return deltas;
}

void RemoveTrajectory(const int trajectory_id,
                      const std::string& input_filename,
                      const std::string& output_filename) {
  const mapping::proto::PoseGraph pose_graph =
      DeserializePoseGraphFromFile(input_filename);
  RewritePlan plan;
  int next_id = 0;
  bool found = false;
  for (const auto& trajectory : pose_graph.trajectory()) {
    if (trajectory.trajectory_id() == trajectory_id) {
      found = true;
      continue;
    }
    plan.new_trajectory_id[trajectory.trajectory_id()] = next_id++;
  }
  CHECK(found) << "No trajectory " << trajectory_id << " in " << input_filename;
  ProtoStreamReader reader(input_filename);
  ProtoStreamWriter writer(output_filename);
  RewritePbstream(plan, &reader, &writer);
  CHECK(writer.Close()) << "Could not write " << output_filename;
}

int pbstream_remove_trajectory(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nRemoves one trajectory (nodes, submaps, constraints, sensor "
        "data) and renumbers the later ones."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " -id <trajectory_id> <input_filename> <output_filename>"
        "\n  -id=-1 removes the newest patch (by last node time).";
  google::SetUsageMessage(ss.str());
  if (argc < 4) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_rewrite");
    return EXIT_FAILURE;
  }
  int trajectory_id = FLAGS_id;
  if (trajectory_id < 0) {
    ProtoStreamReader reader(argv[2]);
    ProtoStreamDeserializer deserializer(&reader);
    const std::vector<MergeMetadata> metadata =
        GetMergeMetadata(deserializer.pose_graph(),
                         deserializer.all_trajectory_builder_options());
    std::pair<int64_t, int> newest{std::numeric_limits<int64_t>::min(), -1};
    for (size_t i = 0; i < metadata.size(); ++i) {
      if (metadata[i].role() != MergeMetadata::PATCH) continue;
      newest = std::max(
          newest, std::make_pair(
                      static_cast<int64_t>(metadata[i].last_node_timestamp()),
                      deserializer.pose_graph().trajectory(i).trajectory_id()));
    }
    CHECK_GE(newest.second, 0) << "No patch in " << argv[2];
    trajectory_id = newest.second;
  }
  LOG(INFO) << "Removing trajectory " << trajectory_id << " from \"" << argv[2]
            << "\" into \"" << argv[3] << "\"";
  RemoveTrajectory(trajectory_id, argv[2], argv[3]);
  return EXIT_SUCCESS;
}

}  // namespace io
}  // namespace cartographer
