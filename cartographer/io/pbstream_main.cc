/*
 * Copyright 2018 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <string>

// Simbe Robotics, Inc. - Akshay Prasad (akshay.prasad@simberobotics.com)
#include "cartographer/io/internal/pbstream_align.h"
#include "cartographer/io/internal/pbstream_compact.h"
#include "cartographer/io/internal/pbstream_info.h"
#include "cartographer/io/internal/pbstream_inspect.h"
#include "cartographer/io/internal/pbstream_kofn.h"
#include "cartographer/io/internal/pbstream_merge.h"
#include "cartographer/io/internal/pbstream_migrate.h"
#include "cartographer/io/internal/pbstream_render.h"
#include "cartographer/io/internal/pbstream_rewrite.h"
#include "cartographer/io/internal/pbstream_transform.h"
#include "cartographer/io/internal/pbstream_trim.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

DECLARE_string(depth_csv);
DECLARE_string(trimmer_csv);
DECLARE_string(trim_submap_csv);
DECLARE_string(compact_submap_csv);
DECLARE_string(align_constraints_csv);

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);

  FLAGS_logtostderr = true;
  const std::string usage_message =
      "Swiss Army knife for pbstreams.\n\n"
      "Currently supported subcommands are:\n"
      "Stock\n"
      "\tinfo              - Prints summary of pbstream.\n"
      "\tmigrate           - Migrates pbstream to the new submap format.\n"
      "\nMap update pipeline\n"
      "\ttransform         - Applies a rigid 2D transform to all global poses.\n"
      "\talign             - Refines a patch against a frozen base by scan matching.\n"
      "\tmerge             - Loads pbstreams frozen and writes them as one.\n"
      "\tannotate          - Writes merge metadata (role, traversal id, ...).\n"
      "\trender            - Renders a map image with age and source layers.\n"
      "\ttrim              - Deletes submaps without needed cells.\n"
      "\tcompact           - Settles old patches and carves unused cells.\n"
      "\tremove-trajectory - Removes one trajectory.\n"
      "\nInspection\n"
      "\tfacts             - Prints node, submap, sensor data and constraint counts.\n"
      "\tfirst-pose        - Prints first node and submap poses per trajectory.\n"
      "\tposediff          - Compares global poses and constraints of two pbstreams.";
  google::ParseCommandLineFlags(&argc, &argv, true);

  if (!FLAGS_debug) {
    const auto ignore_csv = [](const char* flag, std::string* path) {
      if (path->empty()) return;
      LOG(WARNING) << "-" << flag << " ignored unless -debug is set.";
      path->clear();
    };
    ignore_csv("depth_csv", &FLAGS_depth_csv);
    ignore_csv("trimmer_csv", &FLAGS_trimmer_csv);
    ignore_csv("trim_submap_csv", &FLAGS_trim_submap_csv);
    ignore_csv("compact_submap_csv", &FLAGS_compact_submap_csv);
    ignore_csv("align_constraints_csv", &FLAGS_align_constraints_csv);
  }

  if (argc < 2) {
    google::SetUsageMessage(usage_message);
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_main");
    return EXIT_FAILURE;
  } else if (std::string(argv[1]) == "info") {
    return ::cartographer::io::pbstream_info(argc, argv);
  } else if (std::string(argv[1]) == "migrate") {
    return ::cartographer::io::pbstream_migrate(argc, argv);
  } else if (std::string(argv[1]) == "transform") {
    return ::cartographer::io::pbstream_transform(argc, argv);
  } else if (std::string(argv[1]) == "merge") {
    return ::cartographer::io::pbstream_merge(argc, argv);
  } else if (std::string(argv[1]) == "render") {
    return ::cartographer::io::pbstream_render(argc, argv);
  } else if (std::string(argv[1]) == "align") {
    return ::cartographer::io::pbstream_align(argc, argv);
  } else if (std::string(argv[1]) == "annotate") {
    return ::cartographer::io::pbstream_annotate(argc, argv);
  } else if (std::string(argv[1]) == "compact") {
    return ::cartographer::io::pbstream_compact(argc, argv);
  } else if (std::string(argv[1]) == "trim") {
    return ::cartographer::io::pbstream_trim(argc, argv);
  } else if (std::string(argv[1]) == "remove-trajectory") {
    return ::cartographer::io::pbstream_remove_trajectory(argc, argv);
  } else if (std::string(argv[1]) == "facts") {
    return ::cartographer::io::pbstream_facts(argc, argv);
  } else if (std::string(argv[1]) == "first-pose") {
    return ::cartographer::io::pbstream_first_pose(argc, argv);
  } else if (std::string(argv[1]) == "posediff") {
    return ::cartographer::io::pbstream_posediff(argc, argv);
  } else {
    LOG(INFO) << "Unknown subtool: \"" << argv[1];
    google::SetUsageMessage(usage_message);
    google::ShowUsageWithFlagsRestrict(argv[0], "pbstream_main");
    return EXIT_FAILURE;
  }
}
