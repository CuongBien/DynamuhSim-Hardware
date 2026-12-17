#include "dynamuhsim_perception/human_localizer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace dynamuhsim_perception
{
namespace
{

float compute_iou(const RawBboxDetection & a, const RawBboxDetection & b)
{
  const float ix1 = std::max(a.xmin, b.xmin);
  const float iy1 = std::max(a.ymin, b.ymin);
  const float ix2 = std::min(a.xmax, b.xmax);
  const float iy2 = std::min(a.ymax, b.ymax);
  const float iw = std::max(0.0F, ix2 - ix1);
  const float ih = std::max(0.0F, iy2 - iy1);
  const float inter = iw * ih;
  if (inter <= 0.0F) {
    return 0.0F;
  }
  const float area_a = std::max(0.0F, a.xmax - a.xmin) * std::max(0.0F, a.ymax - a.ymin);
  const float area_b = std::max(0.0F, b.xmax - b.xmin) * std::max(0.0F, b.ymax - b.ymin);
  const float denom = area_a + area_b - inter;
  return denom > 0.0F ? (inter / denom) : 0.0F;
}

RawBboxDetection unletterbox_xyxy(
  float x1,
  float y1,
  float x2,
  float y2,
  float conf,
  std::uint32_t class_id,
  const LetterboxInfo & letterbox,
  int image_width,
  int image_height)
{
  RawBboxDetection det;
  det.xmin = std::clamp((x1 - static_cast<float>(letterbox.pad_x)) / letterbox.scale,
                        0.0F, static_cast<float>(image_width));
  det.ymin = std::clamp((y1 - static_cast<float>(letterbox.pad_y)) / letterbox.scale,
                        0.0F, static_cast<float>(image_height));
  det.xmax = std::clamp((x2 - static_cast<float>(letterbox.pad_x)) / letterbox.scale,
                        0.0F, static_cast<float>(image_width));
  det.ymax = std::clamp((y2 - static_cast<float>(letterbox.pad_y)) / letterbox.scale,
                        0.0F, static_cast<float>(image_height));
  det.confidence = conf;
  det.class_id = class_id;
  return det;
}

double sorted_median(const std::vector<double> & sorted_values)
{
  const std::size_t n = sorted_values.size();
  if (n == 0U) {
    return 0.0;
  }
  if ((n % 2U) == 1U) {
    return sorted_values[n / 2U];
  }
  return 0.5 * (sorted_values[(n / 2U) - 1U] + sorted_values[n / 2U]);
}

}  // namespace

LetterboxInfo compute_letterbox(
  int src_width,
  int src_height,
  int target_width,
  int target_height)
{
  if (src_width <= 0 || src_height <= 0 || target_width <= 0 || target_height <= 0) {
    throw std::invalid_argument("Image and target dimensions must be positive");
  }
  LetterboxInfo info;
  info.input_width = target_width;
  info.input_height = target_height;
  info.scale = std::min(
    static_cast<float>(target_width) / static_cast<float>(src_width),
    static_cast<float>(target_height) / static_cast<float>(src_height));
  const int resized_w = static_cast<int>(std::round(static_cast<float>(src_width) * info.scale));
  const int resized_h = static_cast<int>(std::round(static_cast<float>(src_height) * info.scale));
  info.pad_x = (target_width - resized_w) / 2;
  info.pad_y = (target_height - resized_h) / 2;
  return info;
}

void letterbox_and_normalize_rgb(
  const cv::Mat & rgb_image,
  int target_width,
  int target_height,
  std::vector<float> & nchw_buffer,
  LetterboxInfo & info)
{
  if (rgb_image.empty() || rgb_image.type() != CV_8UC3) {
    throw std::invalid_argument("Expected non-empty CV_8UC3 RGB image");
  }
  info = compute_letterbox(rgb_image.cols, rgb_image.rows, target_width, target_height);
  const int resized_w = std::clamp(
    static_cast<int>(std::round(static_cast<float>(rgb_image.cols) * info.scale)),
    1, target_width);
  const int resized_h = std::clamp(
    static_cast<int>(std::round(static_cast<float>(rgb_image.rows) * info.scale)),
    1, target_height);

  cv::Mat resized;
  cv::resize(rgb_image, resized, cv::Size(resized_w, resized_h), 0.0, 0.0, cv::INTER_LINEAR);

  cv::Mat canvas(target_height, target_width, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(canvas(cv::Rect(info.pad_x, info.pad_y, resized_w, resized_h)));

  const std::size_t plane_size = static_cast<std::size_t>(target_width) * target_height;
  nchw_buffer.resize(3U * plane_size);
  float * dst_r = nchw_buffer.data();
  float * dst_g = dst_r + plane_size;
  float * dst_b = dst_g + plane_size;

  constexpr float kInv255 = 1.0F / 255.0F;
  for (int y = 0; y < target_height; ++y) {
    const std::uint8_t * row = canvas.ptr<std::uint8_t>(y);
    const std::size_t row_offset = static_cast<std::size_t>(y) * target_width;
    for (int x = 0; x < target_width; ++x) {
      const std::size_t px = row_offset + static_cast<std::size_t>(x);
      const std::size_t src_idx = static_cast<std::size_t>(x) * 3U;
      dst_r[px] = static_cast<float>(row[src_idx]) * kInv255;
      dst_g[px] = static_cast<float>(row[src_idx + 1U]) * kInv255;
      dst_b[px] = static_cast<float>(row[src_idx + 2U]) * kInv255;
    }
  }
}

std::vector<RawBboxDetection> decode_yolo_detections(
  const float * output_data,
  const std::vector<std::int64_t> & shape,
  int target_class_id,
  float conf_threshold,
  float nms_iou_threshold,
  const LetterboxInfo & letterbox,
  int image_width,
  int image_height)
{
  if (output_data == nullptr || shape.size() != 3U || shape[0] != 1 ||
      shape[1] <= 0 || shape[2] <= 0 || letterbox.scale <= 0.0F)
  {
    return {};
  }

  std::vector<RawBboxDetection> candidates;
  const std::int64_t d1 = shape[1];
  const std::int64_t d2 = shape[2];

  if (d2 == 6) {
    // End-to-end YOLO format: [1, K, 6] with rows [x1, y1, x2, y2, score, class_id].
    for (std::int64_t i = 0; i < d1; ++i) {
      const float * row = output_data + (i * 6);
      const float conf = row[4];
      const int cls = static_cast<int>(std::lround(row[5]));
      if (conf < conf_threshold || (target_class_id >= 0 && cls != target_class_id)) {
        continue;
      }
      auto det = unletterbox_xyxy(
        row[0], row[1], row[2], row[3], conf, static_cast<std::uint32_t>(std::max(0, cls)),
        letterbox, image_width, image_height);
      if ((det.xmax - det.xmin) >= 2.0F && (det.ymax - det.ymin) >= 2.0F) {
        candidates.push_back(det);
      }
    }
  } else {
    // Standard YOLO detect head: either [1, 4+C, N] (e.g. [1, 84, 8400]) or [1, N, 4+C].
    // Any valid [1, N, 4+C] layout has at least 5 channels (4 box + >=1 class).
    const bool channels_first = (d1 < d2) || (d2 < 5);
    const std::int64_t channels = channels_first ? d1 : d2;
    const std::int64_t num_boxes = channels_first ? d2 : d1;
    if (channels <= 4) {
      return {};
    }
    const std::int64_t num_classes = channels - 4;
    if (target_class_id >= num_classes) {
      return {};
    }

    auto read_val = [&](std::int64_t box_idx, std::int64_t ch_idx) -> float {
        return channels_first ? output_data[ch_idx * num_boxes + box_idx]
                              : output_data[box_idx * channels + ch_idx];
      };

    for (std::int64_t i = 0; i < num_boxes; ++i) {
      int best_cls = target_class_id;
      float best_conf = 0.0F;
      if (target_class_id >= 0) {
        best_conf = read_val(i, 4 + target_class_id);
      } else {
        best_cls = 0;
        for (std::int64_t c = 0; c < num_classes; ++c) {
          const float s = read_val(i, 4 + c);
          if (s > best_conf) {
            best_conf = s;
            best_cls = static_cast<int>(c);
          }
        }
      }
      if (best_conf < conf_threshold || !std::isfinite(best_conf)) {
        continue;
      }

      const float cx = read_val(i, 0);
      const float cy = read_val(i, 1);
      const float w = read_val(i, 2);
      const float h = read_val(i, 3);
      if (w <= 0.0F || h <= 0.0F || !std::isfinite(cx) || !std::isfinite(cy)) {
        continue;
      }
      auto det = unletterbox_xyxy(
        cx - (0.5F * w), cy - (0.5F * h), cx + (0.5F * w), cy + (0.5F * h),
        best_conf, static_cast<std::uint32_t>(best_cls),
        letterbox, image_width, image_height);
      if ((det.xmax - det.xmin) >= 2.0F && (det.ymax - det.ymin) >= 2.0F) {
        candidates.push_back(det);
      }
    }
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [](const RawBboxDetection & a, const RawBboxDetection & b) {
      return a.confidence > b.confidence;
    });

  std::vector<RawBboxDetection> kept;
  std::vector<bool> suppressed(candidates.size(), false);
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (suppressed[i]) {
      continue;
    }
    kept.push_back(candidates[i]);
    for (std::size_t j = i + 1U; j < candidates.size(); ++j) {
      if (!suppressed[j] && compute_iou(candidates[i], candidates[j]) > nms_iou_threshold) {
        suppressed[j] = true;
      }
    }
  }
  return kept;
}

std::optional<DepthEstimate> estimate_robust_foreground_depth(
  const cv::Mat & aligned_depth,
  const RawBboxDetection & bbox,
  const DepthLocalizationConfig & config)
{
  if (aligned_depth.empty() ||
      (aligned_depth.type() != CV_16UC1 && aligned_depth.type() != CV_32FC1))
  {
    return std::nullopt;
  }

  const float bw = bbox.xmax - bbox.xmin;
  const float bh = bbox.ymax - bbox.ymin;
  if (bw <= 2.0F || bh <= 2.0F) {
    return std::nullopt;
  }

  const float margin_x = 0.5F * (1.0F - static_cast<float>(config.roi_width_ratio)) * bw;
  const int x0 = std::clamp(
    static_cast<int>(std::floor(bbox.xmin + margin_x)), 0, aligned_depth.cols - 1);
  const int x1 = std::clamp(
    static_cast<int>(std::ceil(bbox.xmax - margin_x)), 0, aligned_depth.cols);
  const int y0 = std::clamp(
    static_cast<int>(std::floor(bbox.ymin + static_cast<float>(config.roi_y_start_ratio) * bh)),
    0, aligned_depth.rows - 1);
  const int y1 = std::clamp(
    static_cast<int>(std::ceil(bbox.ymin + static_cast<float>(config.roi_y_end_ratio) * bh)),
    0, aligned_depth.rows);
  if (x1 <= x0 || y1 <= y0) {
    return std::nullopt;
  }

  const int stride = std::max(1, config.sample_stride_px);
  std::vector<double> samples;
  samples.reserve(
    static_cast<std::size_t>(((x1 - x0 + stride - 1) / stride) * ((y1 - y0 + stride - 1) / stride)));

  if (aligned_depth.type() == CV_16UC1) {
    for (int y = y0; y < y1; y += stride) {
      const std::uint16_t * row = aligned_depth.ptr<std::uint16_t>(y);
      for (int x = x0; x < x1; x += stride) {
        const std::uint16_t raw = row[x];
        if (raw == 0U) {
          continue;
        }
        const double d = static_cast<double>(raw) * config.depth_scale_16u_to_m;
        if (d >= config.min_depth_m && d <= config.max_depth_m) {
          samples.push_back(d);
        }
      }
    }
  } else {
    for (int y = y0; y < y1; y += stride) {
      const float * row = aligned_depth.ptr<float>(y);
      for (int x = x0; x < x1; x += stride) {
        const double d = static_cast<double>(row[x]);
        if (std::isfinite(d) && d >= config.min_depth_m && d <= config.max_depth_m) {
          samples.push_back(d);
        }
      }
    }
  }

  if (samples.size() < config.min_valid_samples) {
    return std::nullopt;
  }

  std::sort(samples.begin(), samples.end());
  const double q = std::clamp(config.foreground_quantile, 0.05, 0.50);
  const std::size_t anchor_idx = static_cast<std::size_t>(
    std::floor(q * static_cast<double>(samples.size() - 1U)));
  const double fg_anchor = samples[anchor_idx];
  const double fg_low = std::max(config.min_depth_m, fg_anchor - 0.25);
  const double fg_high = fg_anchor + config.foreground_band_m;

  std::vector<double> foreground;
  foreground.reserve(samples.size());
  for (const double d : samples) {
    if (d >= fg_low && d <= fg_high) {
      foreground.push_back(d);
    }
  }
  if (foreground.size() < config.min_valid_samples) {
    return std::nullopt;
  }

  const double m1 = sorted_median(foreground);
  std::vector<double> deviations;
  deviations.reserve(foreground.size());
  for (const double d : foreground) {
    deviations.push_back(std::abs(d - m1));
  }
  std::sort(deviations.begin(), deviations.end());
  const double mad = 1.4826 * sorted_median(deviations);
  const double half_band = std::max(config.min_band_half_width_m, config.mad_sigma_scale * mad);

  std::vector<double> inliers;
  inliers.reserve(foreground.size());
  for (const double d : foreground) {
    if (std::abs(d - m1) <= half_band) {
      inliers.push_back(d);
    }
  }

  if (inliers.size() >= config.min_valid_samples) {
    return DepthEstimate{sorted_median(inliers), inliers.size()};
  }
  return DepthEstimate{m1, foreground.size()};
}

Point3D deproject_pixel_to_camera(
  double u,
  double v,
  double depth_m,
  const CameraIntrinsics & intrinsics)
{
  if (!intrinsics.valid() || !std::isfinite(depth_m) || depth_m <= 0.0) {
    throw std::invalid_argument("Invalid camera intrinsics or depth");
  }
  Point3D pt;
  pt.x = ((u - intrinsics.cx) * depth_m) / intrinsics.fx;
  pt.y = ((v - intrinsics.cy) * depth_m) / intrinsics.fy;
  pt.z = depth_m;
  return pt;
}

std::vector<LocalizedHuman> localize_humans_rgbd(
  const cv::Mat & aligned_depth,
  const std::vector<RawBboxDetection> & detections,
  const CameraIntrinsics & intrinsics,
  const DepthLocalizationConfig & config)
{
  std::vector<LocalizedHuman> results;
  results.reserve(detections.size());
  if (!intrinsics.valid()) {
    return results;
  }

  const double torso_v_ratio = 0.5 * (config.roi_y_start_ratio + config.roi_y_end_ratio);
  for (const auto & det : detections) {
    LocalizedHuman human;
    human.bbox = det;
    const auto depth_est = estimate_robust_foreground_depth(aligned_depth, det, config);
    if (depth_est) {
      const double u = 0.5 * (static_cast<double>(det.xmin) + static_cast<double>(det.xmax));
      const double v = static_cast<double>(det.ymin) +
        torso_v_ratio * (static_cast<double>(det.ymax) - static_cast<double>(det.ymin));
      human.position_camera = deproject_pixel_to_camera(u, v, depth_est->depth_m, intrinsics);
      human.depth_m = depth_est->depth_m;
      human.valid_depth_samples = depth_est->valid_samples;
      human.has_depth = true;
    }
    results.push_back(human);
  }
  return results;
}

}  // namespace dynamuhsim_perception
