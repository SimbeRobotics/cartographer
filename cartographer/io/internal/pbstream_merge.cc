/*
 * Copyright (c) 2026, Simbe Robotics, Inc.
 * Author: Akshay Prasad (akshay.prasad@simberobotics.com)
 */

#include "cartographer/io/internal/pbstream_merge.h"

#include <fstream>
#include <limits>
#include <set>
#include <sstream>

#include "absl/memory/memory.h"
#include "absl/strings/str_split.h"
#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/io/internal/pbstream_kofn.h"
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/mapping/id.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/mapping/proto/serialization.pb.h"
#include "cartographer/transform/transform.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

// Annotation metadata for annotate and the final input to merge.
DEFINE_string(annotate_role, "",
              "merge: role (base, patch or settled) written into the merge "
              "metadata of the last input's trajectories; annotate: of every "
              "trajectory. Empty leaves metadata as it is.");
DEFINE_string(annotate_traversal, "", "Traversal id for -annotate_role.");
DEFINE_string(annotate_metrics, "",
              "Alignment metrics 'key=value,key=value' for -annotate_role.");
DEFINE_string(annotate_gated_submaps, "",
              "File of gated submaps 'trajectory_id submap_index' (ids of "
              "the annotated input) that renders leave out.");

namespace cartographer {
namespace io {
namespace {

MergeMetadata::Role ParseRole(const std::string& role) {
  if (role == "base") return MergeMetadata::BASE;
  if (role == "patch") return MergeMetadata::PATCH;
  if (role == "settled") return MergeMetadata::SETTLED;
  LOG(FATAL) << "Unknown role: " << role;
  return MergeMetadata::ROLE_UNSPECIFIED;
}

AnnotationOptions AnnotationFromFlags() {
  return {FLAGS_annotate_role, FLAGS_annotate_traversal, FLAGS_annotate_metrics,
          FLAGS_annotate_gated_submaps};
}

MergeMetadata MakeAnnotation(const AnnotationOptions& annotation,
                             const mapping::proto::Trajectory& trajectory,
                             const int input_trajectory_id,
                             const int sequence) {
  MergeMetadata metadata;
  metadata.set_role(ParseRole(annotation.role));
  metadata.set_traversal_id(annotation.traversal);
  metadata.set_sequence(metadata.role() == MergeMetadata::BASE ? 0 : sequence);
  int64_t first = std::numeric_limits<int64_t>::max();
  int64_t last = std::numeric_limits<int64_t>::min();
  for (const auto& node : trajectory.node()) {
    first = std::min<int64_t>(first, node.timestamp());
    last = std::max<int64_t>(last, node.timestamp());
  }
  if (trajectory.node_size() > 0) {
    metadata.set_first_node_timestamp(first);
    metadata.set_last_node_timestamp(last);
  }
  if (!annotation.metrics.empty()) {
    for (const std::string& pair :
         std::vector<std::string>(absl::StrSplit(annotation.metrics, ','))) {
      const std::vector<std::string> parts =
          absl::StrSplit(pair, absl::MaxSplits('=', 1));
      CHECK_EQ(parts.size(), 2) << "Expected key=value, got: " << pair;
      auto* const entry = metadata.add_alignment_metric();
      entry->set_key(parts[0]);
      entry->set_value(parts[1]);
    }
  }
  if (!annotation.gated_submaps.empty()) {
    std::ifstream stream(annotation.gated_submaps);
    CHECK(stream) << "Could not open " << annotation.gated_submaps;
    std::string line;
    std::set<int> gated;
    while (std::getline(stream, line)) {
      const std::vector<std::string> parts = absl::StrSplit(
          line.substr(0, line.find('#')), ' ', absl::SkipWhitespace());
      if (parts.empty()) continue;
      CHECK_EQ(parts.size(), 2) << "Expected 'trajectory_id submap_index', "
                                   "got: "
                                << line;
      if (std::stoi(parts[0]) == input_trajectory_id) {
        gated.insert(std::stoi(parts[1]));
      }
    }
    for (const int index : gated) metadata.add_gated_submap_index(index);
  }
  return metadata;
}

// Only loading and serializing is needed, so the stock 2D options do.
mapping::proto::MapBuilderOptions Load2DMapBuilderOptions() {
  const std::string code = R"text(
    include "map_builder.lua"
    MAP_BUILDER.use_trajectory_builder_2d = true
    return MAP_BUILDER)text";
  common::LuaParameterDictionary parameter_dictionary(
      code, absl::make_unique<common::ConfigurationFileResolver>(
                std::vector<std::string>{}));
  return mapping::CreateMapBuilderOptions(&parameter_dictionary);
}

// What frozen loading does not carry through 'SerializeState' bit for bit.
struct InputPoseGraphData {
  std::vector<mapping::proto::PoseGraph::Constraint> constraints;
  // Submap poses go through a 2D round trip in 'PoseGraph2D'.
  std::map<mapping::SubmapId, transform::proto::Rigid3d> submap_poses;
  // Merge metadata to set, by output trajectory id (= index).
  std::map<int, MergeMetadata> metadata;
};

// Forwards to 'writer', restoring 'input' in the serialized PoseGraph.
class PoseGraphRestoringWriter : public ProtoStreamWriterInterface {
 public:
  PoseGraphRestoringWriter(const InputPoseGraphData* input,
                           ProtoStreamWriterInterface* writer)
      : input_(input), writer_(writer) {}

  void WriteProto(const google::protobuf::Message& proto) override {
    const auto* const data =
        dynamic_cast<const mapping::proto::SerializedData*>(&proto);
    if (data != nullptr && data->has_all_trajectory_builder_options() &&
        !input_->metadata.empty()) {
      mapping::proto::SerializedData options = *data;
      auto* const all = options.mutable_all_trajectory_builder_options();
      for (const auto& entry : input_->metadata) {
        CHECK_LT(entry.first, all->options_with_sensor_ids_size());
        *all->mutable_options_with_sensor_ids(entry.first)
             ->mutable_map_merge_metadata() = entry.second;
      }
      writer_->WriteProto(options);
      return;
    }
    if (data == nullptr || !data->has_pose_graph()) {
      writer_->WriteProto(proto);
      return;
    }
    mapping::proto::SerializedData pose_graph = *data;
    CHECK_EQ(pose_graph.pose_graph().constraint_size(), 0)
        << "Expected no constraints from frozen trajectories.";
    for (const auto& constraint : input_->constraints) {
      *pose_graph.mutable_pose_graph()->add_constraint() = constraint;
    }
    for (auto& trajectory :
         *pose_graph.mutable_pose_graph()->mutable_trajectory()) {
      for (auto& submap : *trajectory.mutable_submap()) {
        const transform::proto::Rigid3d& input_pose = input_->submap_poses.at(
            mapping::SubmapId{trajectory.trajectory_id(),
                              submap.submap_index()});
        const transform::Rigid3d difference =
            transform::ToRigid3(submap.pose()).inverse() *
            transform::ToRigid3(input_pose);
        CHECK_LT(difference.translation().norm(), 1e-6);
        CHECK_LT(transform::GetAngle(difference), 1e-6);
        *submap.mutable_pose() = input_pose;
      }
    }
    writer_->WriteProto(pose_graph);
  }

  bool Close() override { return writer_->Close(); }

 private:
  const InputPoseGraphData* const input_;
  ProtoStreamWriterInterface* const writer_;
};

}  // namespace

std::vector<std::map<int, int>> MergePbstreams(
    const std::vector<std::string>& input_filenames,
    const std::string& output_filename, const AnnotationOptions& annotation) {
  mapping::MapBuilder map_builder(Load2DMapBuilderOptions());
  std::vector<std::map<int, int>> remappings;
  InputPoseGraphData input;
  for (const std::string& filename : input_filenames) {
    ProtoStreamReader reader(filename);
    const std::map<int, int> remapping =
        map_builder.LoadState(&reader, /*load_frozen_state=*/true);
    for (const auto& entry : remapping) {
      LOG(INFO) << "\"" << filename << "\": trajectory " << entry.first
                << " -> " << entry.second;
    }
    const mapping::proto::PoseGraph pose_graph =
        DeserializePoseGraphFromFile(filename);
    for (mapping::proto::PoseGraph::Constraint constraint :
         pose_graph.constraint()) {
      constraint.mutable_submap_id()->set_trajectory_id(
          remapping.at(constraint.submap_id().trajectory_id()));
      constraint.mutable_node_id()->set_trajectory_id(
          remapping.at(constraint.node_id().trajectory_id()));
      input.constraints.push_back(constraint);
    }
    for (const auto& trajectory : pose_graph.trajectory()) {
      for (const auto& submap : trajectory.submap()) {
        input.submap_poses[mapping::SubmapId{
            remapping.at(trajectory.trajectory_id()), submap.submap_index()}] =
            submap.pose();
      }
    }
    remappings.push_back(remapping);
    if (&filename == &input_filenames.back() && !annotation.role.empty()) {
      // Sequence continues after the trajectories loaded so far.
      int sequence = 0;
      for (size_t i = 0; i + 1 < input_filenames.size(); ++i) {
        ProtoStreamReader stream(input_filenames[i]);
        ProtoStreamDeserializer deserializer(&stream);
        for (const MergeMetadata& m :
             GetMergeMetadata(deserializer.pose_graph(),
                              deserializer.all_trajectory_builder_options())) {
          sequence = std::max(sequence, m.sequence() + 1);
        }
      }
      for (const auto& trajectory : pose_graph.trajectory()) {
        const int new_id = remapping.at(trajectory.trajectory_id());
        input.metadata[new_id] = MakeAnnotation(
            annotation, trajectory, trajectory.trajectory_id(), sequence++);
        LOG(INFO) << "Trajectory " << new_id << ": " << annotation.role << " "
                  << annotation.traversal << ", sequence "
                  << input.metadata[new_id].sequence();
      }
    }
  }

  ProtoStreamWriter writer(output_filename);
  PoseGraphRestoringWriter restoring_writer(&input, &writer);
  map_builder.SerializeState(/*include_unfinished_submaps=*/true,
                             &restoring_writer);
  CHECK(restoring_writer.Close())
      << "Could not write pbstream file to: " << output_filename;
  return remappings;
}

void AnnotatePbstream(const std::string& input_filename,
                      const std::string& output_filename,
                      const AnnotationOptions& annotation) {
  ProtoStreamReader reader(input_filename);
  ProtoStreamWriter writer(output_filename);
  ProtoStreamDeserializer deserializer(&reader);
  writer.WriteProto(deserializer.header());
  mapping::proto::SerializedData pose_graph;
  *pose_graph.mutable_pose_graph() = deserializer.pose_graph();
  writer.WriteProto(pose_graph);
  mapping::proto::SerializedData options;
  *options.mutable_all_trajectory_builder_options() =
      deserializer.all_trajectory_builder_options();
  auto* const all = options.mutable_all_trajectory_builder_options();
  CHECK_EQ(all->options_with_sensor_ids_size(),
           pose_graph.pose_graph().trajectory_size());
  for (int i = 0; i < all->options_with_sensor_ids_size(); ++i) {
    const auto& trajectory = pose_graph.pose_graph().trajectory(i);
    *all->mutable_options_with_sensor_ids(i)->mutable_map_merge_metadata() =
        MakeAnnotation(annotation, trajectory, trajectory.trajectory_id(), i);
  }
  writer.WriteProto(options);
  mapping::proto::SerializedData proto;
  while (deserializer.ReadNextSerializedData(&proto)) {
    writer.WriteProto(proto);
  }
  CHECK(reader.eof());
  CHECK(writer.Close()) << "Could not write pbstream file to: "
                        << output_filename;
}

int pbstream_annotate(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nWrites merge metadata (role, traversal id, sequence, node "
        "times, alignment metrics, gated submaps) for every trajectory."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " -annotate_role base|patch|settled [-annotate_traversal <id>] "
        "[-annotate_metrics k=v,...] [-annotate_gated_submaps <file>] "
        "<input_filename> <output_filename>";
  google::SetUsageMessage(ss.str());
  if (argc < 4 || FLAGS_annotate_role.empty()) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_merge");
    return EXIT_FAILURE;
  }
  AnnotatePbstream(argv[2], argv[3], AnnotationFromFlags());
  return EXIT_SUCCESS;
}

int pbstream_merge(int argc, char** argv) {
  std::stringstream ss;
  ss << "\n\nLoads pbstreams frozen, in order, and writes them as one. "
        "Trajectory ids are renumbered in load order; the mapping is logged. "
        "The first input may already hold several trajectories. Merge "
        "metadata is carried through; -annotate_role (and the other "
        "-annotate_* flags) sets it for the last input's trajectories."
     << "\nUsage: " << argv[0] << " " << argv[1]
     << " [-annotate_role patch -annotate_traversal <id> ...] "
        "<input_filename> <input_filename> [...] <output_filename>";
  google::SetUsageMessage(ss.str());

  if (argc < 5) {
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_merge");
    return EXIT_FAILURE;
  }
  MergePbstreams(std::vector<std::string>(argv + 2, argv + argc - 1),
                 argv[argc - 1], AnnotationFromFlags());
  return EXIT_SUCCESS;
}

}  // namespace io
}  // namespace cartographer
