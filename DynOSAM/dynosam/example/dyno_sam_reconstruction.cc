/*
 * dyno_sam_reconstruction.cc  —  DynOSAM Phase 2 Extraction Binary
 * ==================================================================
 * Runs the full DynOSAM KITTI pipeline (CPU-only, no CUDA/ROS) and
 * serialises per-frame signals to:
 *
 *   <output_path>/dynosam_output.json
 *
 * Captured signals (per frame):
 *   frame_id | timestamp
 *   T_world_camera (4×4 SE3)
 *   camera_pose_history (list of 4×4 SE3)
 *   object_poses   { obj_id -> 4×4 SE3 }
 *   object_motions { obj_id -> 4×4 SE3 }
 *   static_landmarks  { tracklet_id -> [x,y,z] }
 *   dynamic_landmarks { tracklet_id -> [x,y,z] }
 *
 * Usage:
 *   dyno_sam_reconstruction \
 *     --dataset_path /data/kitti/0004 \
 *     --params_path  dynosam/params   \
 *     --output_path  outputs          \
 *     --max_frames   0                (0 = all)
 *
 * Build target: dyno_sam_reconstruction (in dynosam/CMakeLists.txt)
 *
 * Key design decisions:
 *   - FLAGS_use_backend must be set true; done explicitly in main().
 *   - frontend_display cannot be nullptr (CHECK in DynoPipelineManager);
 *     we provide a no-op stub.
 *   - parallel_run must be false for headless/sequential operation.
 *   - BackendDisplay (pipeline-level) receives packets via BackendVizPipeline
 *     which is spun inside pipeline.spin() in sequential mode.
 */

#include <gflags/gflags.h>
#include <glog/logging.h>

#include <Eigen/Dense>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>

// DynOSAM core
#include "dynosam/backend/BackendFactory.hpp"
#include "dynosam/backend/BackendOutputPacket.hpp"
#include "dynosam/backend/RegularBackendDefinitions.hpp"
#include "dynosam/dataprovider/KittiDataProvider.hpp"
#include "dynosam/pipeline/PipelineManager.hpp"
#include "dynosam/pipeline/PipelineParams.hpp"
#include "dynosam/visualizer/Display.hpp"
#include "dynosam/visualizer/VisualizerPipelines.hpp"
#include "dynosam_cv/Camera.hpp"

namespace fs = std::filesystem;
using json   = nlohmann::json;
using namespace dyno;

// ─────────────────────────────────────────────────────────────────────────────
// CLI flags
// ─────────────────────────────────────────────────────────────────────────────
DEFINE_string(dataset_path, "",               "Path to KITTI sequence folder (required)");
DEFINE_string(params_path,  "dynosam/params", "Path to DynOSAM params folder");
DEFINE_string(output_path,  "outputs",        "Directory to write outputs into");
DEFINE_int32 (max_frames,   0,                "Maximum frames to process (0 = all)");

// ─────────────────────────────────────────────────────────────────────────────
// SE(3) → JSON 4×4 nested array
// ─────────────────────────────────────────────────────────────────────────────
static json pose3ToJson(const gtsam::Pose3& p) {
  const gtsam::Matrix4 m = p.matrix();
  json mat = json::array();
  for (int r = 0; r < 4; ++r) {
    json row = json::array();
    for (int c = 0; c < 4; ++c) row.push_back(m(r, c));
    mat.push_back(row);
  }
  return mat;
}

// ─────────────────────────────────────────────────────────────────────────────
// Per-frame data record
// ─────────────────────────────────────────────────────────────────────────────
struct FrameRecord {
  size_t frame_id{0};
  double timestamp{0.0};
  json   T_world_camera;
  json   camera_pose_history;
  json   object_poses;
  json   object_motions;
  json   static_landmarks;
  json   dynamic_landmarks;
};

// ─────────────────────────────────────────────────────────────────────────────
// Thread-safe collector
// ─────────────────────────────────────────────────────────────────────────────
class BackendDataCollector {
 public:
  void collect(const BackendOutputPacket& pkt) {
    std::lock_guard<std::mutex> lk(mu_);

    FrameRecord rec;
    rec.frame_id  = static_cast<size_t>(pkt.frame_id);
    rec.timestamp = pkt.timestamp;

    // Camera pose this frame
    rec.T_world_camera = pose3ToJson(pkt.T_world_camera);

    // Full optimised camera pose history
    rec.camera_pose_history = json::array();
    for (const auto& cp : pkt.optimized_camera_poses)
      rec.camera_pose_history.push_back(pose3ToJson(cp));

    // Object poses at this frame
    // optimized_object_poses : ObjectPoseMap = GenericObjectCentricMap<gtsam::Pose3>
    // Outer map: ObjectId -> gtsam::FastMap<FrameId, gtsam::Pose3>
    rec.object_poses = json::object();
    for (const auto& [obj_id, frame_map] : pkt.optimized_object_poses) {
      if (frame_map.exists(pkt.frame_id)) {
        rec.object_poses[std::to_string(obj_id)] =
            pose3ToJson(frame_map.at(pkt.frame_id));
      }
    }

    // Object motions (frame-to-frame) at this frame
    // optimized_object_motions : ObjectMotionMap = GenericObjectCentricMap<Motion3ReferenceFrame>
    // Motion3ReferenceFrame::estimate() returns const Motion3& (= gtsam::Pose3)
    rec.object_motions = json::object();
    for (const auto& [obj_id, frame_map] : pkt.optimized_object_motions) {
      if (frame_map.exists(pkt.frame_id)) {
        const Motion3ReferenceFrame& mrf = frame_map.at(pkt.frame_id);
        rec.object_motions[std::to_string(obj_id)] =
            pose3ToJson(mrf.estimate());
      }
    }

    // Static landmarks
    // StatusLandmarkVector = GenericTrackedStatusVector<LandmarkStatus>
    // LandmarkStatus = VisualMeasurementWithCovStatus<Landmark>
    //                  (derived from TrackedValueStatus<Landmark>)
    // .value()      → ReferenceFrameValue<Landmark>& which casts to Landmark&
    // .trackletId() → TrackletId (long int)
    rec.static_landmarks = json::object();
    for (const auto& lmk : pkt.static_landmarks) {
      const gtsam::Point3& p =
          static_cast<const gtsam::Point3&>(lmk.value());
      rec.static_landmarks[std::to_string(lmk.trackletId())] =
          json::array({p.x(), p.y(), p.z()});
    }

    // Dynamic landmarks
    rec.dynamic_landmarks = json::object();
    for (const auto& lmk : pkt.dynamic_landmarks) {
      const gtsam::Point3& p =
          static_cast<const gtsam::Point3&>(lmk.value());
      rec.dynamic_landmarks[std::to_string(lmk.trackletId())] =
          json::array({p.x(), p.y(), p.z()});
    }

    LOG(INFO) << "[Collector] frame=" << rec.frame_id
              << " ts=" << std::fixed << std::setprecision(4) << rec.timestamp
              << " cam_hist=" << pkt.optimized_camera_poses.size()
              << " static_lmks=" << pkt.static_landmarks.size()
              << " dynamic_lmks=" << pkt.dynamic_landmarks.size()
              << " objects=" << pkt.optimized_object_poses.size();

    records_.push_back(std::move(rec));
  }

  size_t size() const { return records_.size(); }
  const std::vector<FrameRecord>& records() const { return records_; }

 private:
  std::mutex mu_;
  std::vector<FrameRecord> records_;
};

// ─────────────────────────────────────────────────────────────────────────────
// BackendDisplay implementation that feeds our collector
// ─────────────────────────────────────────────────────────────────────────────
class ReconBackendDisplay : public BackendDisplay {
 public:
  explicit ReconBackendDisplay(std::shared_ptr<BackendDataCollector> col)
      : collector_(std::move(col)) {}

 protected:
  void spinOnceImpl(const BackendOutputPacket::ConstPtr& pkt) override {
    if (pkt) collector_->collect(*pkt);
  }

 private:
  std::shared_ptr<BackendDataCollector> collector_;
};

// ─────────────────────────────────────────────────────────────────────────────
// Stub FrontendDisplay — DynoPipelineManager CHECK-asserts frontend_display
// is non-null even in headless mode. Provide a no-op stub.
// ─────────────────────────────────────────────────────────────────────────────
class StubFrontendDisplay : public FrontendDisplay {
 protected:
  void spinOnceImpl(const VisionImuPacket::ConstPtr& /*pkt*/) override {
    // No-op: we only care about the backend output for extraction.
  }
};

// ─────────────────────────────────────────────────────────────────────────────
// NoViz policy for BackendFactory (no module-level display required;
// our signal extraction is done at the pipeline-level via ReconBackendDisplay)
// ─────────────────────────────────────────────────────────────────────────────
using ReconFactory = DefaultBackendFactory<RegularBackendModuleTraits::MapType>;

// ─────────────────────────────────────────────────────────────────────────────
// Write collected data to JSON
// ─────────────────────────────────────────────────────────────────────────────
static void writeJson(const BackendDataCollector& col,
                      const fs::path& out_dir,
                      const std::string& dataset_path_str) {
  fs::create_directories(out_dir);
  const fs::path out_file = out_dir / "dynosam_output.json";

  json root;
  root["schema_version"] = 2;
  root["dataset_path"]   = dataset_path_str;
  root["total_frames"]   = col.size();

  json frames = json::array();
  for (const auto& rec : col.records()) {
    json fr;
    fr["frame_id"]            = rec.frame_id;
    fr["timestamp"]           = rec.timestamp;
    fr["T_world_camera"]      = rec.T_world_camera;
    fr["camera_pose_history"] = rec.camera_pose_history;
    fr["object_poses"]        = rec.object_poses;
    fr["object_motions"]      = rec.object_motions;
    fr["static_landmarks"]    = rec.static_landmarks;
    fr["dynamic_landmarks"]   = rec.dynamic_landmarks;
    frames.push_back(fr);
  }
  root["frames"] = frames;

  std::ofstream ofs(out_file);
  LOG_IF(FATAL, !ofs.is_open())
      << "Cannot open output file for writing: " << out_file;
  ofs << std::setw(2) << root << "\n";
  ofs.close();
  LOG(INFO) << "[Writer] Wrote " << col.size() << " frames → " << out_file;
}

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {
  google::ParseCommandLineFlags(&argc, &argv, true);
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr      = 1;
  FLAGS_colorlogtostderr = 1;
  FLAGS_log_prefix       = 1;
  FLAGS_v                = 5;

  // ── CRITICAL: must be set before DynoPipelineManager constructs backend ──
  // DynoPipelineManager only creates the backend module if FLAGS_use_backend
  // is true. Without this flag, the BackendDisplay never receives any packets.
  // (Defined in dynosam/src/pipeline/PipelineManager.cc)
  // NOTE: pipeline.flags loads --use_backend=false; we must override it here.
  FLAGS_use_backend = true;

  // Disable OpenCV display windows (headless JupyterHub / server environment)
  // pipeline.flags sets --use_opencv_display=true which would crash on headless
  FLAGS_use_opencv_display = false;

  if (FLAGS_dataset_path.empty()) {
    std::cerr
        << "ERROR: --dataset_path is required.\n"
        << "  Usage: dyno_sam_reconstruction\n"
        << "           --dataset_path /data/kitti/0004\n"
        << "           [--params_path dynosam/params]\n"
        << "           [--output_path outputs]\n"
        << "           [--max_frames N]\n";
    return 1;
  }

  const fs::path dataset_path(FLAGS_dataset_path);
  const fs::path params_path(FLAGS_params_path);
  const fs::path output_path(FLAGS_output_path);

  if (!fs::exists(dataset_path)) {
    LOG(FATAL) << "Dataset path does not exist: " << dataset_path;
  }

  LOG(INFO) << "═══════════════════════════════════════════════";
  LOG(INFO) << "  DynOSAM Phase 2 Reconstruction";
  LOG(INFO) << "  dataset   : " << dataset_path;
  LOG(INFO) << "  params    : " << params_path;
  LOG(INFO) << "  output    : " << output_path;
  LOG(INFO) << "  max_frames: "
            << (FLAGS_max_frames == 0 ? "all" : std::to_string(FLAGS_max_frames));
  LOG(INFO) << "═══════════════════════════════════════════════";

  // ── Load params ───────────────────────────────────────────
  DynoParams dyno_params;
  try {
    dyno_params = DynoParams(params_path.string());
  } catch (const std::exception& ex) {
    LOG(FATAL) << "Failed to load params from " << params_path
               << ": " << ex.what();
  }

  // Force sequential mode (no parallel threads — safer for headless)
  dyno_params.pipeline_params_.parallel_run = false;

  // ── KITTI data loader ─────────────────────────────────────
  // Note: KittiDataLoader::setCameraParams uses
  //   dataset_path.parent_path().filename()
  // to determine the dataset id. Ensure dataset_path is e.g.:
  //   /data/kitti/0004   (parent="kitti", filename="0004" — wrong!)
  // Actually: parent_path() of /data/kitti/0004 is /data/kitti
  //           filename() of /data/kitti is "kitti"  — also wrong!
  // The code does: dataset_path.parent_path().filename()
  // which for /data/kitti/sequences/0004 gives "sequences" — also wrong!
  //
  // Looking at KittiDataLoader::setCameraParams source carefully:
  //   std::string end_folder = dataset_path.parent_path().filename();
  // So for dataset_path = /data/kitti/0004:
  //   parent_path() = /data/kitti
  //   filename()    = "kitti"  ← parsed as int → 0 (≤13 → uses seq00-13 params)
  // This is actually a bug in the original code but since any non-numeric
  // string parses to 0 via istringstream, it defaults to seq00-13 params.
  // This is acceptable for KITTI sequences 0000-0013.
  //
  // For sequences 18/20, the user must ensure the parent folder is named
  // appropriately (or intrinsics will be wrong — but a warning is issued).
  KittiDataLoader::Params kitti_params =
      KittiDataLoader::Params::fromYaml(params_path.string() + "/");
  auto data_loader =
      std::make_shared<KittiDataLoader>(dataset_path, kitti_params);

  const auto cam_params_opt = data_loader->getCameraParams();
  LOG_IF(WARNING, !cam_params_opt)
      << "KittiDataLoader returned no CameraParams. "
         "Will use CameraParams.yaml instead. "
         "Ensure dataset_path is a valid KITTI sequence directory.";

  // ── Collector + backend display ───────────────────────────
  auto collector     = std::make_shared<BackendDataCollector>();
  auto backend_disp  = std::make_shared<ReconBackendDisplay>(collector);

  // ── No-op stub frontend display (required by DynoPipelineManager CHECK) ──
  auto frontend_disp = std::make_shared<StubFrontendDisplay>();

  // ── Backend factory (NoViz policy — pipeline-level display is enough) ──
  auto factory = ReconFactory::Create(
      dyno_params.backend_type, NoVizPolicy{});

  // ── Pipeline (sequential, headless) ──────────────────────
  DynoPipelineManager pipeline(
      dyno_params,
      data_loader,
      /*frontend_display=*/frontend_disp,   // must be non-null (CHECK)
      /*backend_display=*/backend_disp,
      factory,
      /*external_hooks=*/nullptr);

  // ── Run ──────────────────────────────────────────────────
  LOG(INFO) << "[Pipeline] Starting sequential spin...";
  const size_t max_frames =
      (FLAGS_max_frames > 0) ? static_cast<size_t>(FLAGS_max_frames)
                             : std::numeric_limits<size_t>::max();
  size_t spins = 0;
  try {
    while (pipeline.spin()) {
      ++spins;
      if (spins >= max_frames) {
        LOG(INFO) << "[Pipeline] max_frames=" << max_frames << " reached.";
        break;
      }
    }
  } catch (const std::exception& ex) {
    LOG(ERROR) << "[Pipeline] Exception during spin: " << ex.what();
    LOG(WARNING) << "Saving partial results (" << collector->size()
                 << " frames collected so far)...";
  }

  LOG(INFO) << "[Pipeline] Done. spins=" << spins
            << "  collected=" << collector->size();

  // ── Write output ──────────────────────────────────────────
  if (collector->size() == 0) {
    LOG(WARNING) << "No backend frames were collected!";
    LOG(WARNING) << "Common causes:";
    LOG(WARNING) << "  1. FLAGS_use_backend was false (bug: should be fixed now)";
    LOG(WARNING) << "  2. Dataset missing required files under: " << dataset_path;
    LOG(WARNING) << "     Required: image_0/ depth/ flow/ motion/ or semantic/";
    LOG(WARNING) << "               pose_gt.txt  object_pose.txt  times.txt";
    LOG(WARNING) << "  3. Backend type mismatch (check backend.flags)";
    LOG(WARNING) << "  4. All frames filtered out (check FrontendParams)";
    return 1;
  }

  writeJson(*collector, output_path, FLAGS_dataset_path);

  LOG(INFO) << "═══════════════════════════════════════════════";
  LOG(INFO) << "  Phase 2 extraction COMPLETE";
  LOG(INFO) << "  Output: " << (output_path / "dynosam_output.json");
  LOG(INFO) << "  Frames: " << collector->size();
  LOG(INFO) << "";
  LOG(INFO) << "  Next step:";
  LOG(INFO) << "    python package_sequence.py \\";
  LOG(INFO) << "      --input  " << (output_path / "dynosam_output.json");
  LOG(INFO) << "      --output " << (output_path / "sequence.npz");
  LOG(INFO) << "═══════════════════════════════════════════════";
  return 0;
}
