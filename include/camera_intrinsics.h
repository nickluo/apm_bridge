#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

namespace rclcpp { class Node; }

namespace apm_bridge
{
    // Camera intrinsics of the images the tracker measures its boxes in. The target line of sight
    // is derived from a box centre in pixels (target_los.h), so it needs the focal length and the
    // principal point. These are drone_interceptor's parameters and rules, unchanged
    // (InterceptorNode::resolve_camera_intrinsics): both nodes are configured the
    // same way and refuse the same mistakes.
    //   camera.width_px, camera.height_px   image size in px; both must be positive
    //   camera.fov_deg       horizontal field of view in degrees, in (0, 180):
    //                         fx = fy = (W / 2) / tan(fov / 2), principal point at the image
    //                         centre. 0.0 = unset.
    //   camera.intrinsics     the 9-element row-major K matrix [fx 0 cx; 0 fy cy; 0 0 1], used
    //                         directly. It takes precedence when both are set.
    // A nonzero skew entry and a last row other than [0 0 1] are ignored (reported in the notes).
    // There is no lens-distortion model. Neither source valid is an error - a guessed focal
    // would silently scale every line of sight - as is an invalid matrix.
    struct CameraIntrinsics
    {
        int width_px = 0, height_px = 0;
        double fx = 0.0, fy = 0.0;   // px, focal length
        double cx = 0.0, cy = 0.0;   // px, principal point
        bool from_matrix = false;    // resolved from camera.intrinsics
    };

    // What resolveCameraIntrinsics() ignored or overrode; the node logs these.
    struct CameraIntrinsicsNotes
    {
        bool skew_ignored = false;
        double skew = 0.0;
        bool last_row_ignored = false;
        double last_row[3] = {0.0, 0.0, 0.0};
        double overridden_fov_deg = 0.0;   // a valid camera.fov_deg that camera.intrinsics replaced
    };

    // Throws std::invalid_argument when neither source is valid or the matrix is not a pinhole
    // K inside the image. `notes` may be null.
    inline CameraIntrinsics resolveCameraIntrinsics(int width_px, int height_px, double fov_deg,
                                                    const std::vector<double> &K,
                                                    CameraIntrinsicsNotes *notes = nullptr)
    {
        CameraIntrinsicsNotes discarded;
        CameraIntrinsicsNotes &n = notes ? *notes : discarded;
        n = CameraIntrinsicsNotes();
        if (width_px <= 0 || height_px <= 0) {
            throw std::invalid_argument("camera.width_px and camera.height_px must be positive");
        }
        CameraIntrinsics c;
        c.width_px = width_px;
        c.height_px = height_px;
        if (!K.empty()) {
            if (K.size() != 9) {
                throw std::invalid_argument(
                    "camera.intrinsics must be the 9-element row-major K matrix [fx 0 cx; 0 fy cy; 0 0 1]");
            }
            if (std::abs(K[1]) > 1e-9) {
                n.skew_ignored = true;
                n.skew = K[1];
            }
            if (std::abs(K[6]) > 1e-9 || std::abs(K[7]) > 1e-9 || std::abs(K[8] - 1.0) > 1e-9) {
                n.last_row_ignored = true;
                n.last_row[0] = K[6];
                n.last_row[1] = K[7];
                n.last_row[2] = K[8];
            }
            c.fx = K[0];
            c.fy = K[4];
            c.cx = K[2];
            c.cy = K[5];
            if (!std::isfinite(c.fx) || !std::isfinite(c.fy) || c.fx <= 0.0 || c.fy <= 0.0) {
                throw std::invalid_argument("camera.intrinsics fx/fy must be finite and positive");
            }
            if (!std::isfinite(c.cx) || !std::isfinite(c.cy) ||
                c.cx <= 0.0 || c.cx >= width_px || c.cy <= 0.0 || c.cy >= height_px) {
                throw std::invalid_argument("camera.intrinsics cx/cy must be finite and inside the image");
            }
            c.from_matrix = true;
            if (std::isfinite(fov_deg) && fov_deg > 0.0 && fov_deg < 180.0) {
                n.overridden_fov_deg = fov_deg;
            }
        } else if (std::isfinite(fov_deg) && fov_deg > 0.0 && fov_deg < 180.0) {
            c.fx = c.fy = (width_px / 2.0) / std::tan(fov_deg * M_PI / 360.0);
            c.cx = width_px / 2.0;
            c.cy = height_px / 2.0;
        } else {
            throw std::invalid_argument(
                "camera intrinsics unresolved: set camera.fov_deg to a horizontal FOV in (0,180) or "
                "camera.intrinsics to the 9-element row-major K matrix [fx 0 cx; 0 fy cy; 0 0 1]");
        }
        return c;
    }

    // Declares camera.width_px / camera.height_px / camera.fov_deg / camera.intrinsics when the
    // node does not have them yet, with drone_interceptor's defaults (640 x 480, FoV unset, no
    // matrix). Definition: src/camera_intrinsics.cpp.
    void declareCameraParameters(rclcpp::Node &node);

    // Reads them, resolves them with resolveCameraIntrinsics() and logs the result and what was
    // ignored the way drone_interceptor does. An invalid configuration throws
    // std::invalid_argument, so the node does not start with it.
    CameraIntrinsics cameraIntrinsicsFromParameters(rclcpp::Node &node);
}
