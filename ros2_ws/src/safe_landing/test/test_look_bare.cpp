// LOOK on bare ground (look_bare.cpp): dirt, concrete, indoor floors.
//
// Two kinds of test:
//  - Planted scenes: the real floor texture of the test site (test/data/site_floor_tile.jpg,
//    cut from a photo of the hall) with objects drawn in at known places and sizes:
//    rocks half the size of a fist, a paddling pool, cables, a cone, a chair, wet patches,
//    soft shadows. Many random placements, so the numbers are rates, not single cases.
//  - The real photo of the site (test/data/site_*.jpg: photo 1 cut into three bands and
//    stretched back to roughly top-down, about 0.4 cm per pixel), with hand-marked objects.
//
// Every rate is printed, so a run is also a report. Thresholds are set a little below
// what the detector reaches, so a regression fails the test.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "safe_landing/look.hpp"

namespace {

using namespace safe_landing;
int failures = 0;

void check(bool condition, const std::string &name) {
    std::printf("%s  %s\n", condition ? "ok  " : "FAIL", name.c_str());
    if (!condition) ++failures;
}

std::string data(const std::string &name) {
    return std::string(SAFE_LANDING_TEST_DATA) + "/" + name;
}

LookParams bare(double radius = 0.75) {
    LookParams p;
    p.ground = LookParams::Ground::Bare;
    p.required_radius_m = radius;
    return p;
}

const cv::Mat &floor_tile() {
    static cv::Mat tile = cv::imread(data("site_floor_tile.jpg"));
    return tile;
}

// A frame of plain site floor seen from straight above at gsd (m/px). The 2 x 2 m tile
// (0.4 cm/px) is mirrored to fill the frame, from a random offset.
cv::Mat floor_frame(double gsd, cv::RNG &rng, cv::Size size = {1280, 960}) {
    const cv::Mat &tile = floor_tile();
    double scale = 0.004 / gsd;
    cv::Mat scaled;
    cv::resize(tile, scaled, cv::Size(), scale, scale, scale < 1 ? cv::INTER_AREA : cv::INTER_CUBIC);
    int need_w = size.width + scaled.cols, need_h = size.height + scaled.rows;
    cv::Mat big;
    cv::copyMakeBorder(scaled, big, 0, std::max(0, need_h - scaled.rows), 0,
                       std::max(0, need_w - scaled.cols), cv::BORDER_REFLECT_101);
    int ox = rng.uniform(0, scaled.cols), oy = rng.uniform(0, scaled.rows);
    return big(cv::Rect(ox, oy, size.width, size.height)).clone();
}

cv::Vec3f floor_colour(const cv::Mat &img, cv::Point c, int r) {
    cv::Rect box(c.x - r, c.y - r, 2 * r + 1, 2 * r + 1);
    box &= cv::Rect(0, 0, img.cols, img.rows);
    cv::Scalar m = cv::mean(img(box));
    return {static_cast<float>(m[0]), static_cast<float>(m[1]), static_cast<float>(m[2])};
}

// A rock lit from the upper left (like the lamps in the hall): shaded dome plus a soft
// shadow to the lower right. kind: 0 light grey, 1 dark, 2 the floor's own colour.
void draw_rock(cv::Mat &img, cv::Point2d c, double diameter_m, double gsd, int kind) {
    double r = diameter_m / 2.0 / gsd;
    cv::Vec3f body = kind == 0 ? cv::Vec3f(150, 152, 158)
                   : kind == 1 ? cv::Vec3f(48, 50, 55)
                               : floor_colour(img, cv::Point(c), static_cast<int>(6 * r) + 3);
    // shadow first
    double sx = c.x + 0.45 * r, sy = c.y + 0.45 * r;
    for (int y = static_cast<int>(sy - 1.6 * r); y <= sy + 1.6 * r; ++y) {
        for (int x = static_cast<int>(sx - 1.6 * r); x <= sx + 1.6 * r; ++x) {
            if (x < 0 || y < 0 || x >= img.cols || y >= img.rows) continue;
            double d = std::hypot(x - sx, y - sy) / (1.15 * r);
            if (d > 1.3) continue;
            double k = d < 1.0 ? 0.5 : 0.5 + 0.5 * (d - 1.0) / 0.3;
            cv::Vec3b &p = img.at<cv::Vec3b>(y, x);
            for (int ch = 0; ch < 3; ++ch) p[ch] = cv::saturate_cast<uchar>(p[ch] * k);
        }
    }
    const cv::Vec3d light = cv::normalize(cv::Vec3d(-0.5, -0.5, 0.7));
    for (int y = static_cast<int>(c.y - r); y <= c.y + r; ++y) {
        for (int x = static_cast<int>(c.x - r); x <= c.x + r; ++x) {
            if (x < 0 || y < 0 || x >= img.cols || y >= img.rows) continue;
            double dx = (x - c.x) / r, dy = (y - c.y) / r, rr = dx * dx + dy * dy;
            if (rr > 1.0) continue;
            cv::Vec3d n(dx, dy, std::sqrt(1.0 - rr));
            double shade = 0.35 + 0.95 * std::max(0.0, n.dot(light));
            cv::Vec3b &p = img.at<cv::Vec3b>(y, x);
            for (int ch = 0; ch < 3; ++ch) p[ch] = cv::saturate_cast<uchar>(body[ch] * shade);
        }
    }
}

void draw_cable(cv::Mat &img, const std::vector<cv::Point> &pts, double width_m, double gsd,
                cv::Scalar colour) {
    int w = std::max(1, static_cast<int>(std::lround(width_m / gsd)));
    cv::polylines(img, pts, false, colour, w, cv::LINE_AA);
}

// Intex-style pool seen from above: blue water, a lighter inflated rim.
void draw_pool(cv::Mat &img, cv::Point2d c, double diameter_m, double gsd) {
    int r = static_cast<int>(diameter_m / 2.0 / gsd);
    int rim = static_cast<int>(0.18 / gsd);
    cv::circle(img, c, r, cv::Scalar(205, 135, 35), cv::FILLED, cv::LINE_AA);
    cv::circle(img, c, r - rim / 2, cv::Scalar(225, 150, 55), rim, cv::LINE_AA);
    cv::circle(img, c, r - rim, cv::Scalar(185, 125, 50), cv::FILLED, cv::LINE_AA);
    cv::ellipse(img, c, cv::Size(r * 2 / 3, r / 3), 30, 0, 360, cv::Scalar(215, 165, 90), cv::FILLED);
}

// Darker by `factor` with a soft edge: a wet patch or a shadow (the floor's own colour).
void darken(cv::Mat &img, cv::Point2d c, double radius_m, double gsd, double factor) {
    double r = radius_m / gsd;
    for (int y = std::max(0, static_cast<int>(c.y - 1.5 * r)); y < std::min(img.rows, static_cast<int>(c.y + 1.5 * r)); ++y) {
        for (int x = std::max(0, static_cast<int>(c.x - 1.5 * r)); x < std::min(img.cols, static_cast<int>(c.x + 1.5 * r)); ++x) {
            double d = std::hypot(x - c.x, y - c.y) / r;
            double k = d < 1.0 ? factor : d < 1.5 ? factor + (1 - factor) * (d - 1.0) / 0.5 : 1.0;
            cv::Vec3b &p = img.at<cv::Vec3b>(y, x);
            for (int ch = 0; ch < 3; ++ch) p[ch] = cv::saturate_cast<uchar>(p[ch] * k);
        }
    }
}

bool cell_bad_at(const LookResult &r, cv::Point2d p) {
    int row = static_cast<int>(p.y / r.cell_px), col = static_cast<int>(p.x / r.cell_px);
    if (row < 0 || col < 0 || row >= r.cell_bad.rows || col >= r.cell_bad.cols) return true;
    return r.cell_bad(row, col) != 0;
}

double nearest_candidate_m(const LookResult &r, cv::Point2d p, double gsd) {
    double best = 1e9;
    for (const auto &c : r.candidates) best = std::min(best, std::hypot(c.u - p.x, c.v - p.y) * gsd);
    return best;
}

double bad_fraction(const LookResult &r) {
    return r.cell_bad.empty() ? 1.0 : static_cast<double>(cv::countNonZero(r.cell_bad)) / r.cell_bad.total();
}

// ------------------------------------------------------------------- planted scenes

void test_plain_floor() {
    std::printf("\n-- plain site floor (no objects)\n");
    for (double gsd : {0.004, 0.006, 0.008}) {
        cv::RNG rng(1);
        double worst = 0, sum = 0;
        int with_spot = 0, near_centre = 0;
        const int n = 12;
        for (int i = 0; i < n; ++i) {
            cv::Mat img = floor_frame(gsd, rng);
            LookResult r = find_spots(img, gsd, std::nullopt, {}, bare());
            double f = bad_fraction(r);
            worst = std::max(worst, f);
            sum += f;
            with_spot += !r.candidates.empty();
            near_centre += !r.candidates.empty() && r.candidates[0].distance_m < 1.0;
        }
        std::printf("     gsd %.1f cm/px: bad cells mean %.1f%% worst %.1f%%, spot found %d/%d, within 1 m of centre %d/%d\n",
                    gsd * 100, 100 * sum / n, 100 * worst, with_spot, n, near_centre, n);
        check(with_spot == n, "plain floor always has a landing spot at " + std::to_string(gsd * 100).substr(0, 3) + " cm/px");
        check(sum / n < 0.12, "plain floor: under 12% of cells flagged on average");
    }
}

void test_rocks() {
    std::printf("\n-- rocks half the size of a fist, random places (cell under the rock must be bad)\n");
    std::printf("   LOOK from altitude uses the defaults; the close look over the chosen spot\n");
    std::printf("   (close_look_agl_m) uses rock texture factor 2.0, so it is more sensitive.\n");
    const char *kinds[3] = {"light grey", "dark", "floor-coloured (shading only)"};
    LookParams close = bare();
    close.bare_rock_texture_factor = 2.0;
    for (double gsd : {0.004, 0.006, 0.008}) {
        for (double d : {0.045, 0.06}) {
            for (int kind = 0; kind < 3; ++kind) {
                cv::RNG rng(100 + kind);
                int found = 0, safe = 0, close_found = 0;
                const int n = 30;
                for (int i = 0; i < n; ++i) {
                    cv::Mat img = floor_frame(gsd, rng);
                    cv::Point2d c(rng.uniform(200, img.cols - 200), rng.uniform(200, img.rows - 200));
                    draw_rock(img, c, d, gsd, kind);
                    LookResult r = find_spots(img, gsd, c, {}, bare());
                    found += cell_bad_at(r, c);
                    safe += nearest_candidate_m(r, c, gsd) >= 0.6;   // no landing spot on the rock
                    close_found += cell_bad_at(find_spots(img, gsd, c, {}, close), c);
                }
                std::printf("     %.1f cm/px %3.1f cm %-30s look: found %2d/%d, no spot on it %2d/%d | close look: found %2d/%d\n",
                            gsd * 100, d * 100, kinds[kind], found, n, safe, n, close_found, n);
                std::string what = std::to_string(d * 100).substr(0, 3) + " cm " + kinds[kind] + " rock at " +
                                   std::to_string(gsd * 100).substr(0, 3) + " cm/px";
                // The look from altitude is tuned so that a landing spot can still be found;
                // a few 4.5 cm rocks sit right at its threshold, and which side they fall on
                // differs slightly between processors (x86 and the Pi's ARM round blur and
                // resize differently). The close look over the chosen spot is the safety gate,
                // so that is where the strict numbers are.
                if (kind < 2 && gsd <= 0.006) {
                    check(found >= (d > 0.05 ? n - 1 : 24), "look finds " + what);
                    check(safe >= (d > 0.05 ? n : n - 2), "look picks no spot on a " + what);
                    check(close_found >= (d > 0.05 ? n : n - 1), "close look finds " + what);
                }
                if (kind == 2 && gsd <= 0.006 && d > 0.05) {
                    check(close_found >= n - 2, "close look finds " + what);
                }
            }
        }
    }
}

void test_pool() {
    std::printf("\n-- paddling pool (2.44 m)\n");
    for (double gsd : {0.004, 0.008}) {
        cv::RNG rng(7);
        int ok_inside = 0, ok_away = 0;
        const int n = 8;
        for (int i = 0; i < n; ++i) {
            cv::Mat img = floor_frame(gsd, rng);
            cv::Point2d c(rng.uniform(300, img.cols - 300), rng.uniform(300, img.rows - 300));
            draw_pool(img, c, 2.44, gsd);
            LookResult r = find_spots(img, gsd, c, {}, bare());   // asked to land ON the pool
            bool all_bad = true;
            for (double a = 0; a < 2 * CV_PI; a += 0.3) {
                for (double rr : {0.0, 0.5, 0.9, 1.15}) {
                    all_bad &= cell_bad_at(r, c + cv::Point2d(std::cos(a), std::sin(a)) * rr / gsd);
                }
            }
            ok_inside += all_bad;
            ok_away += nearest_candidate_m(r, c, gsd) >= 1.22 + 0.7;
        }
        std::printf("     gsd %.1f cm/px: pool fully flagged %d/%d, spots kept clear of the rim %d/%d\n",
                    gsd * 100, ok_inside, n, ok_away, n);
        check(ok_inside == n, "pool water and rim are never ground");
        check(ok_away == n, "no landing spot in or at the edge of the pool");
    }
    // A view that is mostly pool: the floor colour must not be learned from the water.
    cv::RNG rng(8);
    cv::Mat img = floor_frame(0.004, rng);
    draw_pool(img, cv::Point2d(640, 480), 4.8, 0.004);
    LookResult r = find_spots(img, 0.004, cv::Point2d(640, 480), {}, bare());
    std::printf("     view mostly pool: ground valid=%d support=%.2f, spot at %.2f m from centre\n",
                r.ground.valid, r.ground.support, nearest_candidate_m(r, {640, 480}, 0.004));
    check(nearest_candidate_m(r, {640, 480}, 0.004) > 2.4, "mostly-pool view: no spot on the water");
}

void test_cables_and_objects() {
    std::printf("\n-- cables, cone, chair\n");
    for (double gsd : {0.004, 0.006, 0.008}) {
        cv::RNG rng(11);
        int cable_ok = 0, cable_cells = 0, cable_cells_bad = 0, objects_ok = 0;
        const int n = 8;
        for (int i = 0; i < n; ++i) {
            cv::Mat img = floor_frame(gsd, rng);
            std::vector<cv::Point> line;
            for (int k = 0; k <= 20; ++k) {
                double t = k / 20.0;
                line.emplace_back(static_cast<int>(100 + t * (img.cols - 200)),
                                  static_cast<int>(img.rows / 2 + 120 * std::sin(6 * t + i)));
            }
            cv::Scalar colour = i % 2 ? cv::Scalar(25, 25, 25) : cv::Scalar(40, 200, 230);   // black / yellow
            draw_cable(img, line, 0.01, gsd, colour);
            LookResult r = find_spots(img, gsd, cv::Point2d(img.cols / 2.0, img.rows / 2.0), {}, bare());
            double nearest = 1e9;
            for (const auto &c : r.candidates) {
                for (const auto &p : line) nearest = std::min(nearest, std::hypot(c.u - p.x, c.v - p.y) * gsd);
            }
            cable_ok += nearest >= 0.6;
            for (size_t k = 1; k + 1 < line.size(); ++k) {
                ++cable_cells;
                cable_cells_bad += cell_bad_at(r, line[k]);
            }
            // a cone and a small red chair
            cv::Mat img2 = floor_frame(gsd, rng);
            cv::Point2d cone(img2.cols * 0.3, img2.rows * 0.5), chair(img2.cols * 0.7, img2.rows * 0.5);
            cv::circle(img2, cone, static_cast<int>(0.14 / gsd), cv::Scalar(20, 90, 240), cv::FILLED);
            cv::circle(img2, cone, static_cast<int>(0.06 / gsd), cv::Scalar(235, 235, 235), cv::FILLED);
            cv::rectangle(img2, cv::Rect(static_cast<int>(chair.x - 0.15 / gsd), static_cast<int>(chair.y - 0.15 / gsd),
                                         static_cast<int>(0.3 / gsd), static_cast<int>(0.3 / gsd)),
                          cv::Scalar(40, 30, 200), cv::FILLED);
            LookResult r2 = find_spots(img2, gsd, std::nullopt, {}, bare());
            objects_ok += cell_bad_at(r2, cone) && cell_bad_at(r2, chair) &&
                          nearest_candidate_m(r2, cone, gsd) >= 0.6 && nearest_candidate_m(r2, chair, gsd) >= 0.6;
        }
        std::printf("     gsd %.1f cm/px: 1 cm cable cells flagged %d/%d, spots >= 0.6 m from cable %d/%d, cone+chair %d/%d\n",
                    gsd * 100, cable_cells_bad, cable_cells, cable_ok, n, objects_ok, n);
        if (gsd <= 0.006) {
            check(cable_cells_bad >= 0.9 * cable_cells, "1 cm cable is flagged along its length");
            check(cable_ok == n, "no landing spot on a cable");
        }
        check(objects_ok == n, "cone and chair flagged, no spot on them");
    }
}

void test_wet_and_shadow_are_landable() {
    std::printf("\n-- wet patches and soft shadows are still ground\n");
    // Compared with the same frame without the patch, so the floor's own pebbles don't count.
    for (double gsd : {0.004, 0.006, 0.008}) {
        cv::RNG rng(21);
        int wet_new = 0, shadow_new = 0, cells = 0;
        const int n = 10;
        for (int i = 0; i < n; ++i) {
            cv::Mat img = floor_frame(gsd, rng);
            cv::Point2d c(rng.uniform(300, img.cols - 300), rng.uniform(300, img.rows - 300));
            LookResult plain = find_spots(img, gsd, c, {}, bare());
            cv::Mat wet = img.clone();
            darken(wet, c, 0.7, gsd, 0.62);
            LookResult rw = find_spots(wet, gsd, c, {}, bare());
            cv::Mat shade = img.clone();
            darken(shade, c, 0.9, gsd, 0.55);
            LookResult rs = find_spots(shade, gsd, c, {}, bare());
            for (int cy = 0; cy < plain.cell_bad.rows; ++cy) {
                for (int cx = 0; cx < plain.cell_bad.cols; ++cx) {
                    cv::Point2d cc((cx + 0.5) * plain.cell_px, (cy + 0.5) * plain.cell_px);
                    if (cv::norm(cc - c) * gsd > 1.3) continue;   // the patch and its soft edge
                    ++cells;
                    wet_new += rw.cell_bad(cy, cx) && !plain.cell_bad(cy, cx);
                    shadow_new += rs.cell_bad(cy, cx) && !plain.cell_bad(cy, cx);
                }
            }
        }
        std::printf("     gsd %.1f cm/px: cells newly flagged in/around the patch: wet (x0.62) %d/%d, shadow (x0.55) %d/%d\n",
                    gsd * 100, wet_new, cells, shadow_new, cells);
        // A few 2-3 cm pebbles sit right at the rock threshold and can tip either way
        // when the light changes; up to 3% of the cells is that, not the patch itself.
        // (3%: the same borderline pebbles tip differently on x86 and on the Pi's ARM.)
        check(wet_new <= cells * 3 / 100, "a wet patch is not an obstacle");
        check(shadow_new <= cells * 3 / 100, "a soft shadow is not an obstacle");
    }
}

// ------------------------------------------------------------------ summer untouched

void test_summer_unchanged_and_auto() {
    std::printf("\n-- summer model unchanged; auto picks the right model\n");
    cv::RNG rng(31);
    cv::Mat grass(720, 1280, CV_8UC3);
    rng.fill(grass, cv::RNG::NORMAL, cv::Scalar(48, 110, 65), cv::Scalar(6, 10, 7));
    cv::GaussianBlur(grass, grass, cv::Size(), 1.0);
    cv::rectangle(grass, cv::Rect(600, 300, 11, 11), cv::Scalar(48, 84, 120), cv::FILLED);
    LookParams summer;
    LookParams autop;
    autop.ground = LookParams::Ground::Auto;
    LookResult a = find_spots(grass, 0.0193, std::nullopt, {}, summer);
    LookResult b = find_spots(grass, 0.0193, std::nullopt, {}, autop);
    check(b.ground.used == LookParams::Ground::Summer, "auto uses the summer model on grass");
    check(cv::countNonZero(a.cell_bad != b.cell_bad) == 0 && a.candidates.size() == b.candidates.size(),
          "auto on grass gives exactly the summer result");
    cv::Mat dirt = floor_frame(0.004, rng);
    LookResult c = find_spots(dirt, 0.004, std::nullopt, {}, autop);
    check(c.ground.used == LookParams::Ground::Bare, "auto uses the bare model on the site floor");
    std::printf("     summer model on the site floor: %.0f%% cells bad, bare: %.0f%%\n",
                100 * bad_fraction(find_spots(dirt, 0.004, std::nullopt, {}, summer)),
                100 * bad_fraction(find_spots(dirt, 0.004, std::nullopt, {}, bare())));
}

void test_degenerate() {
    std::printf("\n-- degenerate views\n");
    cv::Mat black(720, 1280, CV_8UC3, cv::Scalar(5, 5, 5));
    check(find_spots(black, 0.006, std::nullopt, {}, bare()).candidates.empty(), "dark frame: no spot");
    cv::Mat blue(720, 1280, CV_8UC3, cv::Scalar(200, 130, 40));
    check(find_spots(blue, 0.006, std::nullopt, {}, bare()).candidates.empty(), "all water: no spot");
}

// ------------------------------------------------------------------- real site photos

void test_site_photos() {
    std::printf("\n-- real photo of the site (hand-marked objects)\n");
    struct Mark { const char *name; cv::Point2d p; };
    struct Photo { const char *file; std::vector<Mark> objects; };
    const double gsd = 0.004;
    std::vector<Photo> photos = {
        {"site_mid.jpg", {{"cone", {628, 1000}}, {"yellow cable", {1000, 330}}, {"yellow cable", {1105, 650}},
                          {"yellow cable", {1230, 1000}}, {"pebble", {740, 730}}, {"white rock", {1147, 74}},
                          {"chair leg", {1015, 60}}}},
        {"site_low.jpg", {{"black cable", {1000, 760}}, {"cable coil", {1200, 1250}}, {"tripod box", {325, 210}},
                          {"rock chunk", {690, 328}}, {"tripod leg", {600, 560}}}},
        {"site_top.jpg", {{"pool water", {1150, 500}}, {"pool rim", {840, 450}}, {"pool rim", {1390, 520}},
                          {"red chair", {990, 1100}}, {"box of debris", {680, 800}}}},
    };
    for (const Photo &photo : photos) {
        cv::Mat img = cv::imread(data(photo.file));
        check(!img.empty(), std::string("loaded ") + photo.file);
        if (img.empty()) continue;
        auto t0 = std::chrono::steady_clock::now();
        LookResult r = find_spots(img, gsd, std::nullopt, {}, bare());
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        int flagged = 0;
        std::string missed;
        for (const Mark &m : photo.objects) {
            bool bad = cell_bad_at(r, m.p);
            flagged += bad;
            if (!bad) missed += std::string(" ") + m.name;
        }
        double closest = 1e9;
        for (const Mark &m : photo.objects) closest = std::min(closest, nearest_candidate_m(r, m.p, gsd));
        std::printf("     %s: %d/%zu objects flagged%s%s, %zu spots, nearest spot to an object %.2f m, "
                    "%.0f%% cells bad, %.0f ms\n",
                    photo.file, flagged, photo.objects.size(), missed.empty() ? "" : ", missed:",
                    missed.c_str(), r.candidates.size(), closest > 1e8 ? -1.0 : closest,
                    100 * bad_fraction(r), ms);
        check(flagged == static_cast<int>(photo.objects.size()), std::string("every marked object flagged in ") + photo.file);
        check(r.candidates.empty() || closest >= 0.75, std::string("no spot within 0.75 m of a marked object in ") + photo.file);
    }
}

}  // namespace

int main() {
    if (floor_tile().empty()) {
        std::printf("FAIL  cannot read %s\n", data("site_floor_tile.jpg").c_str());
        return 1;
    }
    test_plain_floor();
    test_rocks();
    test_pool();
    test_cables_and_objects();
    test_wet_and_shadow_are_landable();
    test_summer_unchanged_and_auto();
    test_degenerate();
    test_site_photos();
    std::printf("\n%s\n", failures == 0 ? "All bare-ground LOOK tests passed" : "Some bare-ground LOOK tests FAILED");
    return failures == 0 ? 0 : 1;
}
