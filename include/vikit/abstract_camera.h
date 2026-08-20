/*
Vendored (and trimmed) camera interface of rpg_vikit, which is a catkin-only
package. Only the API used by FAST-LIVO2 is kept.
*/

#ifndef VIKIT_ABSTRACT_CAMERA_H_
#define VIKIT_ABSTRACT_CAMERA_H_

#include <Eigen/Core>
#include <opencv2/core/core.hpp>

namespace vk
{

using Eigen::Vector2d;
using Eigen::Vector2i;
using Eigen::Vector3d;

class AbstractCamera
{
public:
  AbstractCamera() : width_(0), height_(0), scale_(1.0) {}
  AbstractCamera(int width, int height) : width_(width), height_(height), scale_(1.0) {}
  virtual ~AbstractCamera() {}

  /// Project from pixel coordinates to unit-plane / bearing vector.
  virtual Vector3d cam2world(const double &x, const double &y) const = 0;
  virtual Vector3d cam2world(const Vector2d &px) const = 0;

  /// Project a 3D point (camera frame) to pixel coordinates.
  virtual Vector2d world2cam(const Vector3d &xyz_c) const = 0;

  /// Project a point given on the unit plane to pixel coordinates.
  virtual Vector2d world2cam(const Vector2d &uv) const = 0;

  virtual double errorMultiplier2() const = 0;
  virtual double errorMultiplier() const = 0;

  virtual double fx() const = 0;
  virtual double fy() const = 0;
  virtual double cx() const = 0;
  virtual double cy() const = 0;

  /// Remove lens distortion, mapping `raw` (this camera's own frame, same
  /// resolution as width()/height()) into `rectified`.
  virtual void undistortImage(const cv::Mat &raw, cv::Mat &rectified) const = 0;

  inline int width() const { return width_; }
  inline int height() const { return height_; }

  /// Image resize factor applied to the raw camera image (1.0 = none).
  inline double scale() const { return scale_; }
  inline void setScale(double scale) { scale_ = scale; }

  inline bool isInFrame(const Vector2i &obs, int boundary = 0) const
  {
    if (obs[0] >= boundary && obs[0] < width() - boundary && obs[1] >= boundary && obs[1] < height() - boundary) return true;
    return false;
  }

  inline bool isInFrame(const Vector2i &obs, int boundary, int level) const
  {
    if (obs[0] >= boundary && obs[0] < (width() >> level) - boundary && obs[1] >= boundary && obs[1] < (height() >> level) - boundary) return true;
    return false;
  }

protected:
  int width_;
  int height_;
  double scale_;
};

} // namespace vk

#endif // VIKIT_ABSTRACT_CAMERA_H_
