/*
Vendored (and trimmed) pinhole camera model of rpg_vikit.
*/

#include <vikit/pinhole_camera.h>
#include <opencv2/calib3d/calib3d.hpp>

namespace vk
{

PinholeCamera::PinholeCamera(double width, double height, double scale, double fx, double fy, double cx, double cy, double d0, double d1, double d2,
                             double d3, double d4)
    : AbstractCamera(static_cast<int>(width * scale), static_cast<int>(height * scale)), fx_(fx * scale), fy_(fy * scale), cx_(cx * scale),
      cy_(cy * scale), distortion_(fabs(d0) > 1e-8)
{
  scale_ = scale;
  d_[0] = d0;
  d_[1] = d1;
  d_[2] = d2;
  d_[3] = d3;
  d_[4] = d4;
  cvK_ = (cv::Mat_<float>(3, 3) << fx_, 0.0, cx_, 0.0, fy_, cy_, 0.0, 0.0, 1.0);
  cvD_ = (cv::Mat_<float>(1, 5) << d_[0], d_[1], d_[2], d_[3], d_[4]);
  cv::initUndistortRectifyMap(cvK_, cvD_, cv::Mat_<double>::eye(3, 3), cvK_, cv::Size(width_, height_), CV_16SC2, undist_map1_, undist_map2_);
}

PinholeCamera::~PinholeCamera() {}

Vector3d PinholeCamera::cam2world(const double &u, const double &v) const
{
  Vector3d xyz;
  if (!distortion_)
  {
    xyz[0] = (u - cx_) / fx_;
    xyz[1] = (v - cy_) / fy_;
    xyz[2] = 1.0;
  }
  else
  {
    cv::Point2f uv(static_cast<float>(u), static_cast<float>(v)), px;
    const cv::Mat src_pt(1, 1, CV_32FC2, &uv.x);
    cv::Mat dst_pt(1, 1, CV_32FC2, &px.x);
    cv::undistortPoints(src_pt, dst_pt, cvK_, cvD_);
    xyz[0] = px.x;
    xyz[1] = px.y;
    xyz[2] = 1.0;
  }
  return xyz.normalized();
}

Vector3d PinholeCamera::cam2world(const Vector2d &uv) const { return cam2world(uv[0], uv[1]); }

Vector2d PinholeCamera::world2cam(const Vector3d &xyz) const { return world2cam(Vector2d(xyz[0] / xyz[2], xyz[1] / xyz[2])); }

Vector2d PinholeCamera::world2cam(const Vector2d &uv) const
{
  Vector2d px;
  if (!distortion_)
  {
    px[0] = fx_ * uv[0] + cx_;
    px[1] = fy_ * uv[1] + cy_;
  }
  else
  {
    const double x = uv[0], y = uv[1], r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
    const double cdist = 1.0 + d_[0] * r2 + d_[1] * r4 + d_[4] * r6;
    const double a1 = 2.0 * x * y, a2 = r2 + 2.0 * x * x, a3 = r2 + 2.0 * y * y;
    const double xd = x * cdist + d_[2] * a1 + d_[3] * a2;
    const double yd = y * cdist + d_[2] * a3 + d_[3] * a1;
    px[0] = xd * fx_ + cx_;
    px[1] = yd * fy_ + cy_;
  }
  return px;
}

void PinholeCamera::undistortImage(const cv::Mat &raw, cv::Mat &rectified) const
{
  if (distortion_)
    cv::remap(raw, rectified, undist_map1_, undist_map2_, cv::INTER_LINEAR);
  else
    rectified = raw.clone();
}

} // namespace vk
