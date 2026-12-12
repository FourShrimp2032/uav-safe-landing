#pragma once

#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace safe_landing {

struct LookParams {
    double cell_m = 0.25;
    double bad_cell_fraction = 0.10;
    double required_radius_m = 1.0;
    double distance_weight = 0.5;
    double clearance_credit_m = 3.0;
    int max_candidates = 3;
    double min_separation_m = 3.0;
    int min_saturation = 45;
    int min_value = 40;
    cv::Point2i green_hue = {30, 90};
    cv::Point2i brown_hue = {9, 30};
    double texture_sigma_m = 0.04;
    double edge_threshold = 6.0;
    double colour_edge_threshold = 2.0;

    // ---- Ground model -------------------------------------------------------
    // Summer: the original rules (green or brown, saturated, few edges). Unchanged.
    // Bare:   bare dirt / concrete / indoor floors (see look_bare.cpp): the ground
    //         colour is learned from the picture, and anything of another colour,
    //         much brighter or darker than the floor around it, or any compact
    //         object larger than min_object_m, makes its whole cell bad.
    // Auto:   Summer when enough of the picture is vegetation green, else Bare.
    enum class Ground { Summer, Bare, Auto };
    Ground ground = Ground::Summer;
    double auto_green_fraction = 0.35;    // Auto: this much green -> Summer
    double bare_background_m = 1.6;       // window of the "surrounding floor" brightness
    double bare_chroma_tolerance = 9.0;   // Lab a/b units from the floor colour, at least
    double bare_chroma_sigmas = 4.0;      // ... or this many robust spreads of the floor colour
    double bare_bright_ratio = 1.45;      // brighter than the surrounding floor by this -> object
    double bare_dark_ratio = 0.40;        // darker than this -> object (hole, gap); shadows and
                                          // wet patches are usually 0.5 to 0.9
    double bare_contrast_sigmas = 5.0;    // ... or this many robust spreads of the floor texture
    double bare_min_object_m = 0.035;     // smaller things are taken as floor texture (sand, grit)
    // Rocks and other small 3-D objects. Under lamps a rock is a lit top plus a shadow.
    double bare_rock_size_m = 0.10;       // largest "small object" the top-hat looks for
    double bare_rock_min_m = 0.04;        // whole object (top + shadow): longest side at least this;
                                          // a rock half the size of a fist is ~4-5 cm
    double bare_rock_part_m = 0.026;      // ... and its lit top or its shadow is at least this big
    double bare_rock_merge_m = 0.025;     // a rock's lit top and its shadow are at most this far apart
    double bare_rock_lone_m = 0.08;       // a lit top or shadow without the other half must be this big
    // Contrast must beat the floor's own texture nearby by this factor, and be at least
    // rock_min_contrast. Lower factor = more sensitive (the close look uses 2.0).
    double bare_rock_texture_factor = 2.5;
    double bare_rock_min_contrast = 0.25;
    double bare_rock_strong_contrast = 0.6;   // this bright/dark counts even without the other half
    double bare_near_window_m = 0.4;      // "the floor next to it", for rock and cable contrast
    // Cables, hoses, cracks: dark lines narrower than cable_width_m, at least cable_length_m long.
    double bare_cable_width_m = 0.03;
    double bare_cable_contrast = 0.30;
    double bare_cable_length_m = 0.10;
    double bare_min_ground_support = 0.30;  // floor colour must cover this much of the picture
};

// What Bare mode learned about the floor. valid == false: no plausible floor in view,
// so every cell is bad.
struct GroundModel {
    bool valid = false;
    double a = 0.0;          // Lab a and b of the floor (OpenCV 8-bit, 128 = neutral)
    double b = 0.0;
    double chroma_spread = 0.0;
    double support = 0.0;    // fraction of pixels with the floor colour
    double texture = 0.0;    // robust spread of brightness ratio over the floor
    LookParams::Ground used = LookParams::Ground::Summer;
    // Why each pixel is an object (bit flags, Bare only): 1 other colour,
    // 2 much brighter/darker, 4 rock (lit top), 8 rock (shadow), 16 cable/line.
    cv::Mat1b reasons;
};

struct Candidate {
    double u;
    double v;
    double clearance_m;
    double distance_m;
    double score;
};

struct BlockedCircle {
    double u;
    double v;
    double radius_px;
};

struct BlockedSide {
    double u;
    double v;
    double du;
    double dv;
};

struct LookResult {
    int cell_px = 0;
    cv::Mat1b cell_bad;
    cv::Mat1f clearance_m;
    std::vector<Candidate> candidates;
    GroundModel ground;

    double clearance_at(double u, double v) const;
};

cv::Mat1b bad_pixel_mask(const cv::Mat &bgr, double gsd_m, const LookParams &params);
// Bare mode: pixels of objects that each make their whole cell bad (already
// filtered to objects of at least min_object_m).
cv::Mat1b bare_hazard_mask(const cv::Mat &bgr, double gsd_m, const LookParams &params,
                           GroundModel *model = nullptr);
// Auto: which model fits this picture.
LookParams::Ground choose_ground(const cv::Mat &bgr, const LookParams &params);
LookResult find_spots(const cv::Mat &bgr, double gsd_m,
                      std::optional<cv::Point2d> center_uv = std::nullopt,
                      const std::vector<BlockedCircle> &blocked_uv = {},
                      const LookParams &params = {},
                      const std::vector<BlockedSide> &blocked_sides = {});
cv::Mat draw_debug(const cv::Mat &bgr, const LookResult &result,
                   std::optional<cv::Point2d> target_uv = std::nullopt,
                   const std::vector<BlockedCircle> &moving = {});

}
