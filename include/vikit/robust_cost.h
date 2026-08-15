/*
Vendored (and trimmed) robust cost functions of rpg_vikit.
*/

#ifndef VIKIT_ROBUST_COST_H_
#define VIKIT_ROBUST_COST_H_

#include <algorithm>
#include <cmath>
#include <vector>

namespace vk
{
namespace robust_cost
{

class WeightFunction
{
public:
  virtual ~WeightFunction() {}
  virtual float value(const float &x) const = 0;
};

class UnitWeightFunction : public WeightFunction
{
public:
  virtual float value(const float &) const override { return 1.0f; }
};

class TukeyWeightFunction : public WeightFunction
{
public:
  explicit TukeyWeightFunction(const float b = 4.6851f) : b_square_(b * b) {}
  virtual float value(const float &x) const override
  {
    const float x_square = x * x;
    if (x_square <= b_square_)
    {
      const float tmp = 1.0f - x_square / b_square_;
      return tmp * tmp;
    }
    return 0.0f;
  }

private:
  float b_square_;
};

class HuberWeightFunction : public WeightFunction
{
public:
  explicit HuberWeightFunction(const float k = 1.345f) : k_(k) {}
  virtual float value(const float &x) const override
  {
    const float abs_x = std::fabs(x);
    return (abs_x < k_) ? 1.0f : k_ / abs_x;
  }

private:
  float k_;
};

/// Median absolute deviation scale estimator.
class MADScaleEstimator
{
public:
  static float compute(std::vector<float> &errors)
  {
    if (errors.empty()) return 0.0f;
    auto it = errors.begin() + std::floor(errors.size() / 2);
    std::nth_element(errors.begin(), it, errors.end());
    return 1.48f * (*it); // 1.48f for a normal distribution
  }
};

} // namespace robust_cost
} // namespace vk

#endif // VIKIT_ROBUST_COST_H_
