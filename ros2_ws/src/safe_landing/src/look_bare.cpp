// LOOK on bare ground: dirt, concrete, indoor floors. The summer rules in look.cpp
// (green or brown, saturated, few edges) are left as they are; this is a second model.
//
// The idea: most of what the camera sees from look altitude is the floor. So the
// floor's colour is learned from the picture, and an object is anything that is
//   - a different colour from the floor (pool, cone, chair, cable, tape, plants), or
//   - much brighter than the floor around it (rocks, cardboard, paper, tiles), or
//   - much darker than the floor around it (black cables, holes, gaps),
// and at least min_object_m across. Each such object makes its whole 25 cm cell
// bad, however small a part of the cell it covers, so a 5 cm rock cannot hide under
// the "10 % of the cell" rule that the summer model uses.
//
// Soft shadows and wet patches are darker, but only by a factor of about 0.5 to 0.9
// and with the floor's colour, so they stay landable.
#include "safe_landing/look.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace safe_landing {

namespace {

double median_of(std::vector<float> &values) {
    if (values.empty()) {
        return 0.0;
    }
    auto middle = values.begin() + static_cast<long>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

int odd(int value) {
    return value % 2 == 0 ? value + 1 : value;
}

constexpr int kMinChromaL = 30;   // below this, Lab colour is mostly noise

// Median brightness over a window of window_m around each pixel (computed on a
// shrunken copy, so it is cheap for any window). Objects smaller than half the window
// do not move it, so it is "the floor around here".
cv::Mat1f floor_brightness(const cv::Mat1b &L, double gsd_m, double window_m) {
    double work_m = std::max(gsd_m, window_m / 31.0);
    double shrink = gsd_m / work_m;
    cv::Mat1b small;
    cv::resize(L, small, cv::Size(), shrink, shrink, cv::INTER_AREA);
    int kernel = odd(std::clamp(static_cast<int>(std::lround(window_m / work_m)), 3, 255));
    kernel = std::min(kernel, odd(std::max(3, std::min(small.rows, small.cols) - 2)));
    cv::Mat1b small_median;
    if (small.rows >= 3 && small.cols >= 3) {
        cv::medianBlur(small, small_median, kernel);
    } else {
        small_median = small.clone();
    }
    cv::Mat full;
    cv::resize(small_median, full, L.size(), 0, 0, cv::INTER_LINEAR);
    cv::Mat1f out;
    full.convertTo(out, CV_32F);
    return cv::max(out, 8.0f);
}

}  // namespace

LookParams::Ground choose_ground(const cv::Mat &bgr, const LookParams &params) {
    if (params.ground != LookParams::Ground::Auto || bgr.empty()) {
        return params.ground == LookParams::Ground::Auto ? LookParams::Ground::Bare
                                                         : params.ground;
    }
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    long green = 0;
    long total = 0;
    for (int row = 0; row < hsv.rows; row += 2) {
        const cv::Vec3b *line = hsv.ptr<cv::Vec3b>(row);
        for (int col = 0; col < hsv.cols; col += 2) {
            const cv::Vec3b &p = line[col];
            ++total;
            if (p[0] >= params.green_hue.x && p[0] <= params.green_hue.y &&
                p[1] >= params.min_saturation && p[2] >= params.min_value) {
                ++green;
            }
        }
    }
    double fraction = total > 0 ? static_cast<double>(green) / total : 0.0;
    return fraction >= params.auto_green_fraction ? LookParams::Ground::Summer
                                                  : LookParams::Ground::Bare;
}

cv::Mat1b bare_hazard_mask(const cv::Mat &bgr, double gsd_m, const LookParams &params,
                           GroundModel *model_out) {
    GroundModel model;
    model.used = LookParams::Ground::Bare;
    if (bgr.empty() || gsd_m <= 0.0) {
        if (model_out) *model_out = model;
        return {};
    }
    const int rows = bgr.rows;
    const int cols = bgr.cols;

    // Light denoise at about 1 cm, so sensor noise and sand grains are not objects.
    cv::Mat lab;
    cv::cvtColor(bgr, lab, cv::COLOR_BGR2Lab);
    cv::GaussianBlur(lab, lab, cv::Size(), std::max(0.6, 0.01 / gsd_m));
    std::vector<cv::Mat> channels;
    cv::split(lab, channels);
    const cv::Mat1b L = channels[0];
    const cv::Mat1b A = channels[1];
    const cv::Mat1b B = channels[2];
    // Brightness for everything below is the camera's own grey level, not Lab L: a shadow
    // or a wet patch multiplies the grey level, so ratios stay the same in it, while Lab L
    // has an offset that makes floor texture look stronger in the dark.
    cv::Mat1b gray_raw, gray;
    cv::cvtColor(bgr, gray_raw, cv::COLOR_BGR2GRAY);
    cv::GaussianBlur(gray_raw, gray, cv::Size(), std::max(0.6, 0.01 / gsd_m));

    // ---- 1. Floor colour: the most common chroma (Lab a, b) in the picture.
    cv::Mat1f histogram = cv::Mat1f::zeros(64, 64);
    for (int row = 0; row < rows; row += 2) {
        for (int col = 0; col < cols; col += 2) {
            int l = L(row, col);
            if (l < kMinChromaL || l > 245) continue;
            histogram(A(row, col) / 4, B(row, col) / 4) += 1.0f;
        }
    }
    cv::GaussianBlur(histogram, histogram, cv::Size(), 1.0);
    cv::Point peak;
    cv::minMaxLoc(histogram, nullptr, nullptr, nullptr, &peak);
    double a0 = peak.y * 4 + 2;
    double b0 = peak.x * 4 + 2;
    // Refine: mean of the pixels near the peak; spread from their distances.
    for (int pass = 0; pass < 2; ++pass) {
        double sum_a = 0, sum_b = 0;
        long count = 0;
        for (int row = 0; row < rows; row += 2) {
            for (int col = 0; col < cols; col += 2) {
                if (L(row, col) < kMinChromaL) continue;
                double da = A(row, col) - a0, db = B(row, col) - b0;
                if (da * da + db * db < 12.0 * 12.0) {
                    sum_a += A(row, col);
                    sum_b += B(row, col);
                    ++count;
                }
            }
        }
        if (count > 0) {
            a0 = sum_a / count;
            b0 = sum_b / count;
        }
    }
    std::vector<float> distances;
    distances.reserve(static_cast<size_t>(rows * cols / 16 + 1));
    for (int row = 0; row < rows; row += 4) {
        for (int col = 0; col < cols; col += 4) {
            if (L(row, col) < kMinChromaL) continue;
            double d = std::hypot(A(row, col) - a0, B(row, col) - b0);
            if (d < 20.0) distances.push_back(static_cast<float>(d));
        }
    }
    double spread = 1.4826 * median_of(distances);
    double tolerance = std::max(params.bare_chroma_tolerance, params.bare_chroma_sigmas * spread);

    cv::Mat1b foreign(rows, cols, static_cast<unsigned char>(0));
    long floor_pixels = 0;
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            if (L(row, col) < kMinChromaL) {
                continue;   // too dark to judge colour; brightness decides below
            }
            double d = std::hypot(A(row, col) - a0, B(row, col) - b0);
            if (d > tolerance) {
                foreign(row, col) = 255;
            } else {
                ++floor_pixels;
            }
        }
    }
    model.a = a0;
    model.b = b0;
    model.chroma_spread = spread;
    model.support = static_cast<double>(floor_pixels) / (static_cast<double>(rows) * cols);
    // A floor is not blue (water) and not a vivid colour, and covers enough of the view.
    double chroma = std::hypot(a0 - 128.0, b0 - 128.0);
    bool plausible = (b0 - 128.0) > -6.0 && chroma < 40.0 &&
                     model.support >= params.bare_min_ground_support;
    if (!plausible) {
        model.valid = false;
        if (model_out) *model_out = model;
        return cv::Mat1b(rows, cols, static_cast<unsigned char>(255));
    }
    model.valid = true;

    // ---- 2. Brightness against the floor around it (median over ~1.6 m).
    double work_m = std::max(gsd_m, params.bare_background_m / 101.0);
    double shrink = gsd_m / work_m;   // <= 1
    cv::Mat1b small;
    cv::resize(gray, small, cv::Size(), shrink, shrink, cv::INTER_AREA);
    int kernel = odd(std::clamp(static_cast<int>(std::lround(params.bare_background_m / work_m)),
                                3, 255));
    kernel = std::min(kernel, odd(std::min(small.rows, small.cols) - 2));
    cv::Mat1b small_background;
    if (kernel >= 3) {
        cv::medianBlur(small, small_background, kernel);
    } else {
        small_background = small.clone();
    }
    cv::Mat background;
    cv::resize(small_background, background, cv::Size(cols, rows), 0, 0, cv::INTER_LINEAR);
    cv::Mat1f ratio;
    gray.convertTo(ratio, CV_32F);
    cv::Mat1f background_f;
    background.convertTo(background_f, CV_32F);
    background_f = cv::max(background_f, 8.0f);
    cv::divide(ratio, background_f, ratio);

    std::vector<float> deviations;
    deviations.reserve(static_cast<size_t>(rows * cols / 16 + 1));
    for (int row = 0; row < rows; row += 4) {
        for (int col = 0; col < cols; col += 4) {
            if (!foreign(row, col)) deviations.push_back(std::abs(ratio(row, col) - 1.0f));
        }
    }
    model.texture = 1.4826 * median_of(deviations);
    double bright = std::max(params.bare_bright_ratio, 1.0 + params.bare_contrast_sigmas * model.texture);
    double dark = std::min(params.bare_dark_ratio, 1.0 - params.bare_contrast_sigmas * model.texture);

    cv::Mat1b hazard = foreign.clone();
    cv::Mat1b reasons(rows, cols, static_cast<unsigned char>(0));
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            float r = ratio(row, col);
            if (foreign(row, col)) reasons(row, col) |= 1;
            if (r > bright || r < dark) {
                hazard(row, col) = 255;
                reasons(row, col) |= 2;
            }
        }
    }

    // ---- 3. Small things, from a sharper picture (about 4 mm blur).
    cv::Mat1f fine;
    {
        gray_raw.convertTo(fine, CV_32F);
        cv::GaussianBlur(fine, fine, cv::Size(), std::max(0.5, 0.004 / gsd_m));
    }
    auto square = [&](double metres) {
        int size = odd(std::max(3, static_cast<int>(std::lround(metres / gsd_m))));
        return cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size));
    };
    // Rocks and other small 3-D objects: their lit top (white top-hat) or their shadow
    // (black top-hat) at up to rock_size_m, relative to the floor brightness...
    cv::Mat1f lit, shade;
    cv::morphologyEx(fine, lit, cv::MORPH_TOPHAT, square(params.bare_rock_size_m));
    cv::morphologyEx(fine, shade, cv::MORPH_BLACKHAT, square(params.bare_rock_size_m));
    // Relative to the floor within ~40 cm: a shadow or a wet patch darkens the rock and
    // the floor next to it alike, so it cancels out here.
    cv::Mat1f near_floor = floor_brightness(gray, gsd_m, params.bare_near_window_m);
    cv::divide(lit, near_floor, lit);
    cv::divide(shade, near_floor, shade);
    // ...compared with how busy the floor itself is around them (half a metre),
    // so mottled wet-and-dry dirt needs a stronger signal than smooth floor.
    cv::Mat1f busy = cv::min(cv::max(lit, shade), 0.5f);
    int window = odd(std::max(3, static_cast<int>(std::lround(0.5 / gsd_m))));
    cv::blur(busy, busy, cv::Size(window, window));
    busy = busy * 1.5f + 1e-3f;
    // Cables, hoses, cracks: dark and narrower than cable_width_m.
    cv::Mat1f line;
    cv::morphologyEx(fine, line, cv::MORPH_BLACKHAT, square(params.bare_cable_width_m));
    cv::divide(line, near_floor, line);

    const double side_px = params.bare_min_object_m / gsd_m;
    const double cable_px = params.bare_cable_length_m / gsd_m;
    // Rocks and cables have their own size rules, so they go straight to the result
    // and skip the plain size filter of step 4 (a rock's lit top and its shadow are two
    // pieces that are each smaller than min_object_m).
    cv::Mat1b sized(rows, cols, static_cast<unsigned char>(0));
    auto add_components = [&](const cv::Mat1b &mask, bool need_length, unsigned char why) {
        cv::Mat labels, stats, centroids;
        int n = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
        std::vector<unsigned char> keep(static_cast<size_t>(n), 0);
        for (int index = 1; index < n; ++index) {
            int area = stats.at<int>(index, cv::CC_STAT_AREA);
            int longest = std::max(stats.at<int>(index, cv::CC_STAT_WIDTH),
                                   stats.at<int>(index, cv::CC_STAT_HEIGHT));
            bool ok = need_length ? longest >= cable_px
                                  : area >= std::max(3.0, 0.5 * side_px * side_px);
            keep[static_cast<size_t>(index)] = ok ? 255 : 0;
        }
        for (int row = 0; row < rows; ++row) {
            const int *label = labels.ptr<int>(row);
            unsigned char *out = sized.ptr<unsigned char>(row);
            unsigned char *reason = reasons.ptr<unsigned char>(row);
            for (int col = 0; col < cols; ++col) {
                if (keep[static_cast<size_t>(label[col])]) {
                    out[col] = 255;
                    reason[col] |= why;
                }
            }
        }
    };
    cv::Mat1b rock_lit(rows, cols), rock_shade(rows, cols), cable(rows, cols);
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            float need = std::max(static_cast<float>(params.bare_rock_min_contrast),
                                  static_cast<float>(params.bare_rock_texture_factor) * busy(row, col));
            float strong = static_cast<float>(params.bare_rock_strong_contrast);
            rock_lit(row, col) = (lit(row, col) > need || lit(row, col) > strong) ? 255 : 0;
            rock_shade(row, col) = (shade(row, col) > need || shade(row, col) > strong) ? 255 : 0;
            cable(row, col) = line(row, col) > params.bare_cable_contrast ? 255 : 0;
        }
    }
    // A rock is its lit top and its shadow together, with the dimmer middle of the rock
    // between them: merge pieces up to bare_rock_merge_m apart and judge the size of the
    // whole. One without the other (a light flake, a dark stain or pit) only counts if
    // it is very strong or big.
    {
        cv::Mat1b both = rock_lit | rock_shade;
        cv::Mat1b merged;
        int grow = odd(std::max(3, static_cast<int>(std::lround(params.bare_rock_merge_m / gsd_m))));
        cv::dilate(both, merged, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(grow, grow)));
        cv::Mat labels, stats, centroids;
        int n = cv::connectedComponentsWithStats(merged, labels, stats, centroids, 8, CV_32S);
        std::vector<int> lit_count(static_cast<size_t>(n), 0), shade_count(static_cast<size_t>(n), 0);
        std::vector<float> peak(static_cast<size_t>(n), 0.0f);
        // bounding boxes of the lit part and of the shadow part of each merged object
        std::vector<cv::Rect> lit_box(static_cast<size_t>(n)), shade_box(static_cast<size_t>(n));
        auto grow_box = [](cv::Rect &box, int col, int row) {
            box = box.area() == 0 ? cv::Rect(col, row, 1, 1) : (box | cv::Rect(col, row, 1, 1));
        };
        for (int row = 0; row < rows; ++row) {
            const int *label = labels.ptr<int>(row);
            for (int col = 0; col < cols; ++col) {
                size_t id = static_cast<size_t>(label[col]);
                if (!id) continue;
                if (rock_lit(row, col)) { ++lit_count[id]; grow_box(lit_box[id], col, row); }
                if (rock_shade(row, col)) { ++shade_count[id]; grow_box(shade_box[id], col, row); }
                peak[id] = std::max({peak[id], lit(row, col) * (rock_lit(row, col) ? 1.0f : 0.0f),
                                     shade(row, col) * (rock_shade(row, col) ? 1.0f : 0.0f)});
            }
        }
        std::vector<unsigned char> keep(static_cast<size_t>(n), 0);
        for (int index = 1; index < n; ++index) {
            double extent_m = (std::max(stats.at<int>(index, cv::CC_STAT_WIDTH),
                                        stats.at<int>(index, cv::CC_STAT_HEIGHT)) - grow + 1) * gsd_m;
            size_t id = static_cast<size_t>(index);
            bool pair = lit_count[id] > 0 && shade_count[id] > 0;
            // A rock's lit top or its shadow is itself a couple of centimetres; a fleck of
            // grit next to a dark speck is not, even when the two merge into 4 cm.
            double part_m = std::max({lit_box[id].width, lit_box[id].height,
                                      shade_box[id].width, shade_box[id].height}) * gsd_m;
            bool big_part = part_m >= params.bare_rock_part_m;
            bool strong = peak[id] > params.bare_rock_strong_contrast &&
                          extent_m >= 0.75 * params.bare_rock_min_m;
            bool ok = extent_m >= params.bare_rock_min_m && big_part &&
                      (pair || strong || extent_m >= params.bare_rock_lone_m);
            keep[id] = ok ? 255 : 0;
        }
        for (int row = 0; row < rows; ++row) {
            const int *label = labels.ptr<int>(row);
            for (int col = 0; col < cols; ++col) {
                if (!keep[static_cast<size_t>(label[col])]) continue;
                if (rock_lit(row, col)) { sized(row, col) = 255; reasons(row, col) |= 4; }
                if (rock_shade(row, col)) { sized(row, col) = 255; reasons(row, col) |= 8; }
            }
        }
    }
    add_components(cable, true, 16);

    // ---- 4. Colour and brightness objects: keep only those of at least min_object_m.
    double min_area = std::max(3.0, 0.6 * side_px * side_px);
    cv::Mat labels, stats, centroids;
    int count = cv::connectedComponentsWithStats(hazard, labels, stats, centroids, 8, CV_32S);
    std::vector<unsigned char> keep(static_cast<size_t>(count), 0);
    for (int index = 1; index < count; ++index) {
        int area = stats.at<int>(index, cv::CC_STAT_AREA);
        int longest = std::max(stats.at<int>(index, cv::CC_STAT_WIDTH),
                               stats.at<int>(index, cv::CC_STAT_HEIGHT));
        keep[static_cast<size_t>(index)] =
            (area >= min_area || (longest >= 3.0 * side_px && area >= 0.25 * min_area)) ? 255 : 0;
    }
    cv::Mat1b objects(rows, cols, static_cast<unsigned char>(0));
    for (int row = 0; row < rows; ++row) {
        const int *label = labels.ptr<int>(row);
        unsigned char *out = objects.ptr<unsigned char>(row);
        for (int col = 0; col < cols; ++col) {
            out[col] = keep[static_cast<size_t>(label[col])];
        }
    }
    objects |= sized;
    reasons.setTo(0, objects == 0);
    model.reasons = reasons;
    if (model_out) *model_out = model;
    return objects;
}

}  // namespace safe_landing
