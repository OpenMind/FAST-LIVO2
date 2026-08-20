/*
Equidistant (fisheye, KB4) camera model, matching the `EquidistantCamera`
model FAST-LIVO2 configs refer to (e.g. config/camera_fisheye_HILTI22.yaml).
*/

#ifndef VIKIT_EQUIDISTANT_CAMERA_H_
#define VIKIT_EQUIDISTANT_CAMERA_H_

#include <vikit/abstract_camera.h>
#include <opencv2/imgproc/imgproc.hpp>

namespace vk
{

class EquidistantCamera : public AbstractCamera
{
public:
  /// The intrinsics are given in raw image resolution and are scaled internally
  /// by `scale` (which is also the factor the input image is resized with).
  EquidistantCamera(double width, double height, double scale, double fx, double fy, double cx, double cy, double k1 = 0.0, double k2 = 0.0,
                    double k3 = 0.0, double k4 = 0.0);

  ~EquidistantCamera();

  virtual Vector3d cam2world(const double &x, const double &y) const override;
  virtual Vector3d cam2world(const Vector2d &px) const override;
  virtual Vector2d world2cam(const Vector3d &xyz_c) const override;
  virtual Vector2d world2cam(const Vector2d &uv) const override;

  virtual double errorMultiplier2() const override { return fabs(fx_); }
  virtual double errorMultiplier() const override { return fabs(4.0 * fx_ * fy_); }

  virtual double fx() const override { return fx_; }
  virtual double fy() const override { return fy_; }
  virtual double cx() const override { return cx_; }
  virtual double cy() const override { return cy_; }

  void undistortImage(const cv::Mat &raw, cv::Mat &rectified) const override;

private:
  double fx_, fy_;
  double cx_, cy_;
  double k_[4];
  bool distortion_;
  cv::Mat cvK_, cvD_;
  cv::Mat undist_map1_, undist_map2_;
};

} // namespace vk

#endif // VIKIT_EQUIDISTANT_CAMERA_H_
