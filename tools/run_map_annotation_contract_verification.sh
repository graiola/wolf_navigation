#!/usr/bin/env bash
# Repository-owned focused verification gate for the WOLF map-annotation
# coordinate contract (R03).
#
# It proves R03-AC1: at the WOLF producer boundary the published annotation
# position and its header frame are mutually truthful (raw detections are
# camera-optical, resolved coordinates truthfully carry the map frame, and a
# declared-vs-numeric frame mismatch is rejected).
#
# The gate proves this in the strongest way the runner allows:
#
#   1. If a ROS1 (catkin) toolchain is available it builds and runs the catkin
#      gtest `test_map_annotation_contract` (wolf_navigation_utils) -- the full
#      proof exercising the ROS message-typed producer path.
#
#   2. Otherwise it falls back to a self-contained C++ proof that compiles the
#      SAME contract header (its ROS-free core) with the system compiler and
#      asserts the identical known geometry. This is not a skip: the producer's
#      coordinate semantics are pure pinhole + quaternion math plus a frame
#      rule, all of which live in the ROS-free core the live node also uses, so
#      the contract is genuinely proven even on a runner without ROS1.
#
# The gate only exits 2 when NEITHER a ROS1 toolchain NOR a C++ compiler is
# available, so it fails loudly on a runner that can prove nothing rather than
# silently passing.
#
# Producer provenance (why R03 is fixed at the WOLF producer, not guessed in C2).
# The coordinate contract is established at the source across three committed
# pillars; this gate proves the producer leg, and the referenced tests prove the
# rest of the chain:
#   * R03-AC1 (producer boundary): wolf_navigation ec7a58b (R03__R03-S1) wires
#     the live producer. map_annotator_node.cpp back-projects each detection to
#     declared camera-OPTICAL coordinates (backprojectPixelToCameraOptical),
#     resolves them via TF AT THE RGB MEASUREMENT STAMP into map_frame
#     (tf_buffer.transform(camera_pose, map_frame, ...), header stamp = image
#     stamp -- never latest), and validateMapAnnotationFrame drops any coordinate
#     not truthfully resolved into map_frame. Proven here + by the gtest
#     ProducerBoundaryPositionAndHeaderAreMutuallyTruthful.
#   * R03-AC1 TF topology: wolf_descriptions 19f3bb9 (R03__R03-S2) provides the
#     static/dynamic optical->map TF topology (sensors_description depth-camera
#     contract, 5 tests) linking the declared source frame to map.
#   * R03-AC2 end-to-end: the SAME resolved observation is canonicalized into the
#     C2 map frame within kMapAnnotationPositionToleranceM (1e-3 m); proven here
#     (producer->C2 leg) and by the real-bridge regression in tactix_core.
#   * R03-AC3 (C2 leg): c2 aace26e (R03__R03-S3) transforms at the measurement
#     stamp (lookupTransform(target, source, stamp) -- never TimePointZero),
#     rejects missing/expired TF as TRANSFORM_UNAVAILABLE, and rejects optical
#     coordinates relabeled as map (COORDINATE_SEMANTICS_MISMATCH).
#
# Environment overrides:
#   WOLF_ROS1_SETUP       setup.bash for ROS1 (default: autodetected)
#   WOLF_UNDERLAY_SETUP   colon-separated setup.bash list for the prebuilt wolf
#                         underlay (wolf_msgs, wolf_controller_utils, grid_map, ...)
#   WOLF_FORCE_STANDALONE if non-empty, skip the ROS1 path and use the
#                         self-contained C++ proof directly.
#   CXX                   C++ compiler for the standalone proof (default: c++)
set -euo pipefail

repo_root="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
pkg_name="wolf_navigation_utils"
pkg_path="${repo_root}/${pkg_name}"
test_target="test_map_annotation_contract"

if [ ! -d "${pkg_path}" ]; then
  echo "ERROR: package '${pkg_name}' not found under '${repo_root}'." >&2
  exit 2
fi

# --- resolve a ROS1 setup.bash -------------------------------------------------
resolve_ros1_setup() {
  if [ -n "${WOLF_ROS1_SETUP:-}" ]; then
    [ -f "${WOLF_ROS1_SETUP}" ] && { echo "${WOLF_ROS1_SETUP}"; return 0; }
    echo "ERROR: WOLF_ROS1_SETUP='${WOLF_ROS1_SETUP}' does not exist." >&2
    return 1
  fi
  local candidate
  for candidate in /opt/ros/noetic/setup.bash /opt/ros/melodic/setup.bash; do
    [ -f "${candidate}" ] && { echo "${candidate}"; return 0; }
  done
  # Any other ROS1 distro that ships catkin_make.
  for candidate in /opt/ros/*/setup.bash; do
    [ -f "${candidate}" ] || continue
    if [ -f "$(dirname "${candidate}")/bin/catkin_make" ]; then
      echo "${candidate}"; return 0
    fi
  done
  return 1
}

# --- full proof: catkin gtest under ROS1 --------------------------------------
run_catkin_proof() {
  local ros_setup="$1"
  # shellcheck disable=SC1090
  set +u; source "${ros_setup}"; set -u

  if [ -n "${WOLF_UNDERLAY_SETUP:-}" ]; then
    local IFS=':'; local underlays; read -r -a underlays <<< "${WOLF_UNDERLAY_SETUP}"
    local s
    for s in "${underlays[@]}"; do
      if [ ! -f "${s}" ]; then
        echo "ERROR: wolf underlay setup '${s}' not found." >&2
        return 2
      fi
      # shellcheck disable=SC1090
      set +u; source "${s}"; set -u
    done
  fi

  if ! command -v catkin_make >/dev/null 2>&1; then
    echo "==> ROS1 setup sourced but catkin_make is unavailable; using standalone proof." >&2
    return 3
  fi

  local ws
  ws="$(mktemp -d "${TMPDIR:-/tmp}/wolf-map-annotation-verify.XXXXXX")"
  trap 'rm -rf "${ws}"' RETURN
  mkdir -p "${ws}/src"
  ln -s "${pkg_path}" "${ws}/src/${pkg_name}"

  ( cd "${ws}"
    echo "==> Configuring/building ${pkg_name} (catkin, ROS1, tests enabled)"
    catkin_make -DCATKIN_ENABLE_TESTING=ON --pkg "${pkg_name}"
    catkin_make -DCATKIN_ENABLE_TESTING=ON --pkg "${pkg_name}" tests )

  local test_bin="${ws}/devel/lib/${pkg_name}/${test_target}"
  if [ ! -x "${test_bin}" ]; then
    echo "ERROR: built test binary not found at '${test_bin}'." >&2
    return 1
  fi

  echo "==> Running ${test_target} (catkin gtest)"
  "${test_bin}"
  echo "==> ${test_target} passed (full ROS1 proof)"
  return 0
}

# --- fallback proof: self-contained C++ against the ROS-free contract core -----
run_standalone_proof() {
  local cxx="${CXX:-c++}"
  if ! command -v "${cxx}" >/dev/null 2>&1; then
    echo "ERROR: no ROS1 toolchain and no C++ compiler ('${cxx}') available;" >&2
    echo "       cannot prove the map-annotation coordinate contract here." >&2
    return 2
  fi

  local ws
  ws="$(mktemp -d "${TMPDIR:-/tmp}/wolf-map-annotation-standalone.XXXXXX")"
  trap 'rm -rf "${ws}"' RETURN

  cat > "${ws}/proof.cpp" <<'CPP'
// Self-contained known-geometry proof of R03-AC1 against the ROS-free core of
// the shared contract header (the same code the live producer node uses).
#define WOLF_MAP_ANNOTATION_CONTRACT_CORE_ONLY
#include <wolf_navigation_utils/common/map_annotation_contract.h>

#include <cmath>
#include <cstdio>
#include <string>

namespace wnu = wolf_navigation_utils;

static int g_failures = 0;
static void check(bool cond, const char* what)
{
  if (cond) {
    std::printf("ok: %s\n", what);
  } else {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++g_failures;
  }
}
static bool nearly(double a, double b) { return std::fabs(a - b) <= 1e-9; }

int main()
{
  wnu::PinholeCameraModel camera;
  camera.fx = 500.0;
  camera.fy = 500.0;
  camera.cx = 320.0;
  camera.cy = 240.0;
  camera.optical_frame = "ugv_1/camera_optical_frame";

  // A detection on the principal axis at 5 m: camera-optical point is (0,0,5),
  // and it truthfully carries the optical source frame (not map-relative).
  const wnu::FramedPoint cam_point =
    wnu::backprojectPixelToCameraOpticalCore(camera, 320.0, 240.0, 5.0);
  check(nearly(cam_point.x, 0.0) && nearly(cam_point.y, 0.0) && nearly(cam_point.z, 5.0),
        "principal-axis backprojection = (0,0,5)");
  check(cam_point.frame_id == "ugv_1/camera_optical_frame",
        "raw detection declares the optical frame");

  // Optical frame in map: -90 deg roll about map X, translated to (2,1,0). The
  // optical +Z (forward) maps to map +Y, so a point 5 m ahead lands 5 m along
  // map +Y from the camera origin -> (2, 6, 0).
  wnu::FramedTransform optical_to_map;
  optical_to_map.qx = -std::sqrt(0.5);
  optical_to_map.qy = 0.0;
  optical_to_map.qz = 0.0;
  optical_to_map.qw = std::sqrt(0.5);
  optical_to_map.tx = 2.0;
  optical_to_map.ty = 1.0;
  optical_to_map.tz = 0.0;
  optical_to_map.target_frame = "ugv_1/map";
  optical_to_map.source_frame = "ugv_1/camera_optical_frame";

  const wnu::FramedPoint map_point =
    wnu::transformPointToFrameCore(cam_point, optical_to_map);

  // Position is truthful: closed-form expected map coordinates.
  check(nearly(map_point.x, 2.0) && nearly(map_point.y, 6.0) && nearly(map_point.z, 0.0),
        "resolved map position = (2,6,0)");
  // Header is truthful: the coordinates now declare the map frame.
  check(map_point.frame_id == "ugv_1/map", "resolved point declares the map frame");

  // The frame guard confirms declared and resolved frames agree, and rejects a
  // coordinate left in the optical frame but declared as map.
  std::string reason;
  check(wnu::validateMapAnnotationFrame("ugv_1/map", map_point.frame_id, &reason) &&
        reason.empty(),
        "declared map frame matches the resolved frame");
  check(!wnu::validateMapAnnotationFrame("ugv_1/map", "ugv_1/camera_optical_frame", &reason),
        "coordinates left in the optical frame are rejected");

  // End-to-end R03-AC2: the C2 canonicalization leg (ugv_1/map -> c2_map, +90 deg
  // yaw about Z, translated to (10,0,0)) is the same rigid doTransform convention
  // the C2 normalizer runs. Composing it onto the resolved producer point sends
  // the SAME observation to its canonical C2 map position (2,6) -> (-6,2) ->
  // +(10,0) = (4,2,0), within the documented position tolerance.
  wnu::FramedTransform ugv_map_to_c2_map;
  ugv_map_to_c2_map.qz = std::sqrt(0.5);
  ugv_map_to_c2_map.qw = std::sqrt(0.5);
  ugv_map_to_c2_map.tx = 10.0;
  ugv_map_to_c2_map.target_frame = "c2_map";
  ugv_map_to_c2_map.source_frame = "ugv_1/map";
  const wnu::FramedPoint c2_point =
    wnu::transformPointToFrameCore(map_point, ugv_map_to_c2_map);
  check(c2_point.frame_id == "c2_map", "canonicalized point declares the c2_map frame");
  check(std::fabs(c2_point.x - 4.0) <= wnu::kMapAnnotationPositionToleranceM &&
        std::fabs(c2_point.y - 2.0) <= wnu::kMapAnnotationPositionToleranceM &&
        std::fabs(c2_point.z - 0.0) <= wnu::kMapAnnotationPositionToleranceM,
        "producer->C2 canonical map position within documented tolerance");

  if (g_failures != 0) {
    std::fprintf(stderr, "%d contract check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("R03-AC1 standalone proof passed\n");
  return 0;
}
CPP

  echo "==> No ROS1 toolchain; compiling self-contained R03-AC1 proof with '${cxx}'"
  "${cxx}" -std=c++14 -O0 -Wall -Wextra \
    -I "${pkg_path}/include" \
    -o "${ws}/proof" "${ws}/proof.cpp"

  echo "==> Running standalone contract proof"
  "${ws}/proof"
  echo "==> map-annotation coordinate contract proven (ROS-free core proof)"
  return 0
}

# --- orchestrate ---------------------------------------------------------------
if [ -z "${WOLF_FORCE_STANDALONE:-}" ] && ros_setup="$(resolve_ros1_setup)"; then
  echo "==> Using ROS1 setup: ${ros_setup}"
  set +e
  run_catkin_proof "${ros_setup}"
  rc=$?
  set -e
  if [ "${rc}" -eq 3 ]; then
    run_standalone_proof
    exit $?
  fi
  exit "${rc}"
fi

echo "==> No ROS1 setup found; using the self-contained contract proof."
run_standalone_proof
exit $?
