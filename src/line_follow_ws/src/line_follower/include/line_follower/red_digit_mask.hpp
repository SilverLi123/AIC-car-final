#ifndef LINE_FOLLOWER_RED_DIGIT_MASK_HPP_
#define LINE_FOLLOWER_RED_DIGIT_MASK_HPP_

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <vector>

namespace line_follower
{

struct DigitMaskRect
{
  int x{0};
  int y{0};
  int width{0};
  int height{0};
};

struct RawDigitDetection
{
  std::string label;
  double confidence{0.0};
  int x{0};
  int y{0};
  int width{0};
  int height{0};
};

struct RedDigitMaskConfig
{
  double min_confidence{0.30};
  double timeout_sec{0.30};
  int pad_px{12};
  int pad_bottom_px{28};
  double max_box_ratio{0.45};
};

inline int parse_digit_label(const std::string & label)
{
  if (label.empty()) {
    return -1;
  }
  const size_t start = (label[0] == 'd' || label[0] == 'D') ? 1U : 0U;
  if (start >= label.size()) {
    return -1;
  }
  for (size_t i = start; i < label.size(); ++i) {
    if (!std::isdigit(static_cast<unsigned char>(label[i]))) {
      return -1;
    }
  }
  int value = -1;
  try {
    value = std::stoi(label.substr(start));
  } catch (...) {
    return -1;
  }
  return (value >= 1 && value <= 8) ? value : -1;
}

class RedDigitMaskFilter
{
public:
  void set_config(const RedDigitMaskConfig & cfg) { cfg_ = cfg; }
  const RedDigitMaskConfig & config() const { return cfg_; }

  void reset()
  {
    entries_.clear();
    has_last_update_ = false;
    last_update_sec_ = 0.0;
  }

  void update(
    double now_sec,
    const std::vector<RawDigitDetection> & detections,
    int frame_w,
    int frame_h)
  {
    if (!std::isfinite(now_sec)) {
      return;
    }
    if (has_last_update_ && (now_sec < last_update_sec_ - 0.1 || now_sec - last_update_sec_ > 2.0)) {
      entries_.clear();
    }
    has_last_update_ = true;
    last_update_sec_ = now_sec;

    prune(now_sec);

    for (const auto & det : detections) {
      if (parse_digit_label(det.label) < 1) {
        continue;
      }
      if (!std::isfinite(det.confidence) || det.confidence < cfg_.min_confidence) {
        continue;
      }
      if (det.width <= 0 || det.height <= 0) {
        continue;
      }
      if (frame_w > 0 && frame_h > 0) {
        if (static_cast<double>(det.width) > static_cast<double>(frame_w) * cfg_.max_box_ratio ||
          static_cast<double>(det.height) > static_cast<double>(frame_h) * cfg_.max_box_ratio)
        {
          continue;
        }
      }

      const DigitMaskRect padded = pad_and_clamp(det, frame_w, frame_h);
      if (padded.width <= 0 || padded.height <= 0) {
        continue;
      }

      const double raw_cx = static_cast<double>(det.x) + 0.5 * static_cast<double>(det.width);
      const double raw_cy = static_cast<double>(det.y) + 0.5 * static_cast<double>(det.height);
      bool matched = false;
      for (auto & entry : entries_) {
        if (std::hypot(raw_cx - entry.raw_cx, raw_cy - entry.raw_cy) <= 40.0) {
          entry.rect = padded;
          entry.raw_cx = raw_cx;
          entry.raw_cy = raw_cy;
          entry.seen_sec = now_sec;
          matched = true;
          break;
        }
      }
      if (!matched) {
        if (entries_.size() >= kMaxEntries) {
          entries_.erase(entries_.begin());
        }
        entries_.push_back(Entry{padded, raw_cx, raw_cy, now_sec});
      }
    }
  }

  std::vector<DigitMaskRect> active_boxes(double now_sec, int frame_w, int frame_h) const
  {
    std::vector<DigitMaskRect> out;
    if (!std::isfinite(now_sec)) {
      return out;
    }
    const double timeout = std::max(0.0, cfg_.timeout_sec);
    for (const auto & entry : entries_) {
      const double age = now_sec - entry.seen_sec;
      if (age < -0.1 || age > timeout) {
        continue;
      }
      const DigitMaskRect clamped = clamp_rect(entry.rect, frame_w, frame_h);
      if (clamped.width > 0 && clamped.height > 0) {
        out.push_back(clamped);
      }
    }
    return out;
  }

private:
  struct Entry
  {
    DigitMaskRect rect{};
    double raw_cx{0.0};
    double raw_cy{0.0};
    double seen_sec{0.0};
  };

  static constexpr size_t kMaxEntries = 16;

  void prune(double now_sec)
  {
    const double timeout = std::max(0.0, cfg_.timeout_sec);
    entries_.erase(
      std::remove_if(
        entries_.begin(), entries_.end(),
        [now_sec, timeout](const Entry & e) {
          const double age = now_sec - e.seen_sec;
          return age < -0.1 || age > timeout;
        }),
      entries_.end());
  }

  DigitMaskRect pad_and_clamp(const RawDigitDetection & det, int frame_w, int frame_h) const
  {
    const int px = std::max(cfg_.pad_px, static_cast<int>(std::round(0.20 * det.width)));
    const int pt = std::max(cfg_.pad_px / 2, static_cast<int>(std::round(0.15 * det.height)));
    const int pb = std::max(cfg_.pad_bottom_px, static_cast<int>(std::round(0.45 * det.height)));
    const DigitMaskRect expanded{
      det.x - px,
      det.y - pt,
      det.width + 2 * px,
      det.height + pt + pb};
    return clamp_rect(expanded, frame_w, frame_h);
  }

  static DigitMaskRect clamp_rect(const DigitMaskRect & r, int frame_w, int frame_h)
  {
    if (frame_w <= 0 || frame_h <= 0) {
      return (r.width > 0 && r.height > 0) ? r : DigitMaskRect{};
    }
    const int x0 = std::clamp(r.x, 0, frame_w);
    const int y0 = std::clamp(r.y, 0, frame_h);
    const int x1 = std::clamp(r.x + r.width, 0, frame_w);
    const int y1 = std::clamp(r.y + r.height, 0, frame_h);
    return DigitMaskRect{x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0)};
  }

  RedDigitMaskConfig cfg_{};
  std::vector<Entry> entries_{};
  bool has_last_update_{false};
  double last_update_sec_{0.0};
};

}  // namespace line_follower

#endif  // LINE_FOLLOWER_RED_DIGIT_MASK_HPP_
