#pragma once
#include "native.h"
#include <Eigen/Geometry>
namespace native
{
using V = Eigen::Vector3d;
using R = Eigen::Matrix3d;
using Pose = Eigen::Isometry3d;
constexpr double deg = 180. / 3.14159265358979323846;
inline J vec(const V& v)
{
  return J::array({v[0], v[1], v[2]});
}
inline string cam(int i)
{
  return "cam" + std::to_string(i);
}
Pose pose(YAML::Node node);
struct Camera
{
  Pose T;
  double w, h, fx, fy, cx, cy, limit = 0;
  vector<double> k;
  string kind;
  Camera(YAML::Node c, Pose p, bool kalibr);
  double radius(double a) const;
  V ray(double u, double v) const;
  bool sees(const V& dir) const;
  string notes() const;
  string model() const;
  J describe(int id, YAML::Node block, string temp) const;
};
inline double angle(const Camera& a, const Camera& b)
{
  return deg * std::acos(std::clamp(a.T.linear().col(2).dot(b.T.linear().col(2)), -1., 1.));
}
J models(const string& file);
struct Paths
{
  string prefix, stage, chain, results, file;
  explicit Paths(const string& path);
  J load() const;
  string hash() const
  {
    return digest(read(chain) + char(0) + read(results));
  }
};
} // namespace native
