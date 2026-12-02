#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace line_follower
{

struct DigitBoxObs
{
  double stamp_sec{0.0};
  int x{0};
  int y{0};
  int w{0};
  int h{0};
  double conf{0.0};
};

struct RedDigitFilterConfig
{
  bool enable{false};
  double box_ttl_sec{0.35};
  double min_conf{0.22};
  int min_component_area{15};
  int pure_cone_s85_min{195};
  double pure_cone_h50_max{5.5};
  double min_card_fill{0.30};
  double orange_h50_min{6.5};
  int orange_s85_max{190};
  double flat_aspect_min{1.55};
  double flat_h50_min{4.5};
  int flat_s85_max{192};
  double flat_very_low_sat_aspect_min{2.50};
  int flat_very_low_sat_s85_max{145};
  int top_border_margin_px{4};
  int pad_x_min{20};
  double pad_x_ratio{0.25};
  int pad_y_top_min{12};
  double pad_y_top_ratio{0.15};
  int pad_y_bot_min{56};
  double pad_y_bot_ratio{0.65};
};

struct RedDigitFilterStats
{
  int components_checked{0};
  int suppressed_yolo{0};
  int suppressed_orange{0};
  int suppressed_flat{0};
  int protected_cone{0};
};

template <typename BoxContainer>
inline RedDigitFilterStats filter_colored_digits_from_red_mask(
  cv::Mat & red_mask,
  const cv::Mat & hsv_ext,
  int roi_top,
  int img_width,
  int img_height,
  const BoxContainer & recent_boxes,
  double now_sec,
  const RedDigitFilterConfig & cfg)
{
  RedDigitFilterStats out{};
  if (!cfg.enable || red_mask.empty() || hsv_ext.empty() ||
      red_mask.size() != hsv_ext.size() ||
      red_mask.type() != CV_8UC1 || hsv_ext.type() != CV_8UC3)
  {
    return out;
  }
  if (cv::countNonZero(red_mask) < cfg.min_component_area) {
    return out;
  }

  std::vector<cv::Rect> padded_boxes;
  for (const auto & b : recent_boxes) {
    const double age = now_sec - b.stamp_sec;
    if (age < -0.05 || age > cfg.box_ttl_sec || b.conf < cfg.min_conf ||
        b.w <= 0 || b.h <= 0)
    {
      continue;
    }
    const int px = std::max(cfg.pad_x_min, static_cast<int>(std::round(b.w * cfg.pad_x_ratio)));
    const int py_top =
      std::max(cfg.pad_y_top_min, static_cast<int>(std::round(b.h * cfg.pad_y_top_ratio)));
    const int py_bot =
      std::max(cfg.pad_y_bot_min, static_cast<int>(std::round(b.h * cfg.pad_y_bot_ratio)));
    const int x0 = std::clamp(b.x - px, 0, img_width);
    const int y0 = std::clamp(b.y - py_top, 0, img_height);
    const int x1 = std::clamp(b.x + b.w + px, 0, img_width);
    const int y1 = std::clamp(b.y + b.h + py_bot, 0, img_height);
    if (x1 > x0 && y1 > y0) {
      padded_boxes.emplace_back(x0, y0, x1 - x0, y1 - y0);
    }
  }

  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int num_lbl = cv::connectedComponentsWithStats(
    red_mask, labels, stats, centroids, 8, CV_32S);

  for (int k = 1; k < num_lbl; ++k) {
    const int area = stats.at<int>(k, cv::CC_STAT_AREA);
    if (area < cfg.min_component_area) {
      continue;
    }
    ++out.components_checked;

    const int x = stats.at<int>(k, cv::CC_STAT_LEFT);
    const int y = stats.at<int>(k, cv::CC_STAT_TOP);
    const int w = stats.at<int>(k, cv::CC_STAT_WIDTH);
    const int h = stats.at<int>(k, cv::CC_STAT_HEIGHT);
    if (w <= 0 || h <= 0) {
      continue;
    }

    int h_hist[181]{};
    int s_hist[256]{};
    int count = 0;
    const int x_end = std::min(red_mask.cols, x + w);
    const int y_end = std::min(red_mask.rows, y + h);
    for (int ry = y; ry < y_end; ++ry) {
      const int * lbl_ptr = labels.ptr<int>(ry);
      const cv::Vec3b * hsv_ptr = hsv_ext.ptr<cv::Vec3b>(ry);
      for (int rx = x; rx < x_end; ++rx) {
        if (lbl_ptr[rx] != k) {
          continue;
        }
        const cv::Vec3b & px = hsv_ptr[rx];
        int hw = static_cast<int>(px[0]);
        if (hw > 90) {
          hw -= 180;
        }
        hw = std::clamp(hw, -90, 90);
        ++h_hist[hw + 90];
        ++s_hist[px[1]];
        ++count;
      }
    }
    if (count <= 0) {
      continue;
    }

    auto hist_quantile_h = [&](int rank) -> int {
      int acc = 0;
      for (int i = 0; i <= 180; ++i) {
        acc += h_hist[i];
        if (acc > rank) {
          return i - 90;
        }
      }
      return 0;
    };
    double h50 = 0.0;
    if ((count & 1) != 0) {
      h50 = static_cast<double>(hist_quantile_h(count / 2));
    } else {
      h50 = 0.5 * static_cast<double>(
        hist_quantile_h(count / 2 - 1) + hist_quantile_h(count / 2));
    }

    const int s85_rank = static_cast<int>(std::floor(0.85 * static_cast<double>(count - 1)));
    int s85 = 0;
    {
      int acc = 0;
      for (int i = 0; i <= 255; ++i) {
        acc += s_hist[i];
        if (acc > s85_rank) {
          s85 = i;
          break;
        }
      }
    }

    // Hard-protect pure high-saturation real red cones even if overlapped by a YOLO box.
    if (s85 >= cfg.pure_cone_s85_min && h50 <= cfg.pure_cone_h50_max) {
      ++out.protected_cone;
      continue;
    }

    const cv::Rect full_box(x, y + roi_top, w, h);
    bool yolo_hit = false;
    for (const auto & rb : padded_boxes) {
      if ((full_box & rb).area() > 0) {
        yolo_hit = true;
        break;
      }
    }

    const double fill = static_cast<double>(area) / std::max(1.0, static_cast<double>(w * h));
    const double aspect = static_cast<double>(w) / std::max(1.0, static_cast<double>(h));
    const bool is_orange_card =
      (fill >= cfg.min_card_fill) && (h50 >= cfg.orange_h50_min) && (s85 < cfg.orange_s85_max);
    const bool is_flat_card =
      (fill >= cfg.min_card_fill) &&
      (y > cfg.top_border_margin_px) &&
      ((aspect >= cfg.flat_aspect_min && h50 >= cfg.flat_h50_min && s85 < cfg.flat_s85_max) ||
       (aspect >= cfg.flat_very_low_sat_aspect_min && s85 < cfg.flat_very_low_sat_s85_max));

    if (yolo_hit || is_orange_card || is_flat_card) {
      for (int ry = y; ry < y_end; ++ry) {
        const int * lbl_ptr = labels.ptr<int>(ry);
        unsigned char * mask_ptr = red_mask.ptr<unsigned char>(ry);
        for (int rx = x; rx < x_end; ++rx) {
          if (lbl_ptr[rx] == k) {
            mask_ptr[rx] = 0;
          }
        }
      }
      if (yolo_hit) {
        ++out.suppressed_yolo;
      } else if (is_orange_card) {
        ++out.suppressed_orange;
      } else {
        ++out.suppressed_flat;
      }
    }
  }

  return out;
}

}  // namespace line_follower
