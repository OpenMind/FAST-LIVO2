/*
Vendored (and trimmed) pinhole camera model of rpg_vikit.
*/

#ifndef VIKIT_PINHOLE_CAMERA_H_
#define VIKIT_PINHOLE_CAMERA_H_

#include <vikit/abstract_camera.h>
#include <opencv2/imgproc/imgproc.hpp>

namespace vk
{

class PinholeCamera : public AbstractCamera
{
public:
  /// The intrinsics are given in raw image resolution and are scaled internally
  /// by `scale` (which is also the factor the input image is resized with).
  PinholeCamera(double width, double height, double scale, double fx, double fy, double cx, double cy, double d0 = 0.0, double d1 = 0.0,
                double d2 = 0.0, double d3 = 0.0, double d4 = 0.0);

  ~PinholeCamera();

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

  inline const cv::Mat &cvK() const { return cvK_; }
  inline const cv::Mat &cvD() const { return cvD_; }

private:
  double fx_, fy_;
  double cx_, cy_;
  bool distortion_; //!< is it pure pinhole model or has it radial distortion?
  double d_[5];     //!< distortion parameters, see http://docs.opencv.org/modules/calib3d/doc/camera_calibration_and_3d_reconstruction.html
  cv::Mat cvK_, cvD_;
  cv::Mat undist_map1_, undist_map2_;
};

} // namespace vk

#endif // VIKIT_PINHOLE_CAMERA_H_
