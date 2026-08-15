/*
Vendored (and trimmed) image utilities of rpg_vikit.
*/

#ifndef VIKIT_VISION_H_
#define VIKIT_VISION_H_

#include <opencv2/core/core.hpp>

namespace vk
{

/// Bilinear interpolation of a CV_8U single channel image.
float interpolateMat_8u(const cv::Mat &mat, float u, float v);

/// Bilinear interpolation of a CV_32F single channel image.
float interpolateMat_32f(const cv::Mat &mat, float u, float v);

/// Shi-Tomasi corner score of a 4x4 neighbourhood around (u, v).
float shiTomasiScore(const cv::Mat &img, int u, int v);

/// Half-sample a CV_8U image (out is allocated by the caller or by this function).
void halfSample(const cv::Mat &in, cv::Mat &out);

} // namespace vk

#endif // VIKIT_VISION_H_
