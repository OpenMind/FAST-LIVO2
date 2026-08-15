/*
Vendored (and trimmed) image utilities of rpg_vikit.
*/

#include <vikit/vision.h>
#include <cassert>

namespace vk
{

float interpolateMat_8u(const cv::Mat &mat, float u, float v)
{
  assert(mat.type() == CV_8U);
  const int x = std::floor(u);
  const int y = std::floor(v);
  const float subpix_x = u - x;
  const float subpix_y = v - y;

  const float w00 = (1.0f - subpix_x) * (1.0f - subpix_y);
  const float w01 = (1.0f - subpix_x) * subpix_y;
  const float w10 = subpix_x * (1.0f - subpix_y);
  const float w11 = 1.0f - w00 - w01 - w10;

  const int stride = mat.step.p[0];
  const unsigned char *ptr = mat.data + y * stride + x;
  return w00 * ptr[0] + w01 * ptr[stride] + w10 * ptr[1] + w11 * ptr[stride + 1];
}

float interpolateMat_32f(const cv::Mat &mat, float u, float v)
{
  assert(mat.type() == CV_32F);
  const float x = std::floor(u);
  const float y = std::floor(v);
  const float subpix_x = u - x;
  const float subpix_y = v - y;
  const float wx0 = 1.0f - subpix_x;
  const float wx1 = subpix_x;
  const float wy0 = 1.0f - subpix_y;
  const float wy1 = subpix_y;

  const float val00 = mat.at<float>(y, x);
  const float val10 = mat.at<float>(y, x + 1);
  const float val01 = mat.at<float>(y + 1, x);
  const float val11 = mat.at<float>(y + 1, x + 1);
  return (wx0 * val00 + wx1 * val10) * wy0 + (wx0 * val01 + wx1 * val11) * wy1;
}

float shiTomasiScore(const cv::Mat &img, int u, int v)
{
  assert(img.type() == CV_8UC1);

  float dXX = 0.0f;
  float dYY = 0.0f;
  float dXY = 0.0f;
  const int halfbox_size = 4;
  const int box_size = 2 * halfbox_size;
  const int box_area = box_size * box_size;
  const int x_min = u - halfbox_size;
  const int x_max = u + halfbox_size;
  const int y_min = v - halfbox_size;
  const int y_max = v + halfbox_size;

  if (x_min < 1 || x_max >= img.cols - 1 || y_min < 1 || y_max >= img.rows - 1) return 0.0f; // patch is too close to the boundary

  const int stride = img.step.p[0];
  for (int y = y_min; y < y_max; ++y)
  {
    const uint8_t *ptr_left = img.data + stride * y + x_min - 1;
    const uint8_t *ptr_right = img.data + stride * y + x_min + 1;
    const uint8_t *ptr_top = img.data + stride * (y - 1) + x_min;
    const uint8_t *ptr_bottom = img.data + stride * (y + 1) + x_min;
    for (int x = 0; x < box_size; ++x, ++ptr_left, ++ptr_right, ++ptr_top, ++ptr_bottom)
    {
      float dx = *ptr_right - *ptr_left;
      float dy = *ptr_bottom - *ptr_top;
      dXX += dx * dx;
      dYY += dy * dy;
      dXY += dx * dy;
    }
  }

  // Find and return smaller eigenvalue:
  dXX = dXX / (2.0f * box_area);
  dYY = dYY / (2.0f * box_area);
  dXY = dXY / (2.0f * box_area);
  return 0.5f * (dXX + dYY - std::sqrt((dXX + dYY) * (dXX + dYY) - 4.0f * (dXX * dYY - dXY * dXY)));
}

void halfSample(const cv::Mat &in, cv::Mat &out)
{
  assert(in.rows / 2 == out.rows && in.cols / 2 == out.cols);
  assert(in.type() == CV_8U && out.type() == CV_8U);

  const int stride = in.step.p[0];
  uint8_t *top = (uint8_t *)in.data;
  uint8_t *bottom = top + stride;
  uint8_t *end = top + stride * in.rows;
  const int out_width = out.cols;
  uint8_t *p = (uint8_t *)out.data;
  while (bottom < end)
  {
    for (int j = 0; j < out_width; j++)
    {
      *p = static_cast<uint8_t>((uint16_t(top[0]) + top[1] + bottom[0] + bottom[1]) / 4);
      p++;
      top += 2;
      bottom += 2;
    }
    top += stride;
    bottom += stride;
  }
}

} // namespace vk
