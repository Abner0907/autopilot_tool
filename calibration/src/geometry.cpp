#include "geometry.h"
#include <Eigen/SVD>
namespace native
{
Pose pose(YAML::Node a)
{
  Pose T;
  require(a.size() == 4, "Expected 4x4 transform");
  for (int i = 0; i < 4; i++)
  {
    require(a[i].size() == 4, "Expected 4x4 transform");
    for (int j = 0; j < 4; j++)
      T(i, j) = a[i][j].as<double>();
  }
  R m = T.linear();
  require(T.matrix().allFinite() && (T.matrix().row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() < 1e-8 &&
              m.determinant() > 0 && (m.transpose() * m - R::Identity()).cwiseAbs().maxCoeff() < 1e-4,
          "Invalid rigid transform");
  Eigen::JacobiSVD<R> svd(m, Eigen::ComputeFullU | Eigen::ComputeFullV);
  T.linear() = svd.matrixU() * svd.matrixV().transpose();
  return T;
}
Camera::Camera(YAML::Node c, Pose p, bool kalibr) : T(p)
{
  auto a = c["intrinsics"].as<vector<double>>();
  auto res = c["resolution"].as<vector<int>>();
  kind = c["distortion_model"].as<string>("pinhole");
  k = c["distortion_coeffs"].as<vector<double>>(vector<double>{});
  if (kalibr && c["camera_model"].as<string>() == "ds")
  {
    require(a.size() == 6 && kind == "none", "Invalid double sphere model");
    kind = "ds";
    k = {a[0], a[1]};
    a.erase(a.begin(), a.begin() + 2);
  }
  else if (kalibr)
    require(c["camera_model"].as<string>() == "pinhole", "Unknown camera model");
  if (kind == "equidistant" || kind == "equi" || kind == "kb4" || kind == "kannala_brandt")
    kind = "fisheye";
  if (kind == "double_sphere" || kind == "doublesphere")
    kind = "ds";
  if (kind == "none" || kind == "rectified")
    kind = "pinhole";
  require(kind == "fisheye" || kind == "pinhole" || kind == "ds" || kind == "radial",
          "Unsupported distortion " + kind);
  require(a.size() == 4 && res.size() == 2 && k.size() <= 6 &&
              std::all_of(a.begin(), a.end(), [](double x) { return std::isfinite(x); }) &&
              std::all_of(k.begin(), k.end(), [](double x) { return std::isfinite(x); }),
          "Invalid camera parameters");
  w = res[0];
  h = res[1];
  fx = a[0];
  fy = a[1];
  cx = a[2];
  cy = a[3];
  k.resize(6);
  require(w > 0 && h > 0 && fx > 0 && fy > 0, "Invalid camera resolution or focal");
  if (kind == "fisheye" || kind == "radial")
  {
    double max = kind == "fisheye" ? CV_PI : 10;
    for (int i = 1; i <= 4000; i++)
    {
      double x = max * i / 4000;
      if (radius(x) <= radius(limit))
        break;
      limit = x;
    }
  }
}
string Camera::model() const
{
  return kind == "ds"        ? "ds-none"
         : kind == "fisheye" ? "pinhole-equi"
         : kind == "radial"  ? "pinhole-radial"
                             : "pinhole-none";
}
double Camera::radius(double x) const
{
  double y = x * x;
  return x * (1 + y * (k[0] + y * (k[1] + y * (k[2] + (kind == "fisheye" ? y * k[3] : 0)))));
}
V Camera::ray(double u, double v) const
{
  double x = (u - cx) / fx, y = (v - cy) / fy, r = hypot(x, y), phi = atan2(y, x), a = atan(r);
  if (limit)
  {
    double l = 0, h = limit;
    for (int i = 0; i < 54; i++)
    {
      double m = (l + h) * .5;
      if (radius(m) < r)
        l = m;
      else
        h = m;
    }
    a = kind == "radial" ? atan(h) : h;
  }
  else if (kind == "ds")
  {
    double xi = k[0], b = k[1], rr = b > .5 ? std::min(r * r, (1 - 1e-9) / (2 * b - 1)) : r * r;
    double z = (1 - b * b * rr) / (b * sqrt(std::max(0., 1 - (2 * b - 1) * rr)) + 1 - b);
    double s = (z * xi + sqrt(std::max(0., z * z + (1 - xi * xi) * rr))) / std::max(z * z + rr, 1e-12);
    a = atan2(s * sqrt(rr), s * z - xi);
  }
  return {sin(a) * cos(phi), sin(a) * sin(phi), cos(a)};
}
bool Camera::sees(const V& dir) const
{
  V d = T.linear().transpose() * dir;
  double z = d.z(), den = z;
  if (kind == "ds")
  {
    double xi = k[0], a = k[1], t = a <= .5 ? a / (1 - a) : (1 - a) / a;
    if (z <= -(t + xi) / sqrt(2 * t * xi + xi * xi + 1))
      return false;
    den = a * sqrt(d.head<2>().squaredNorm() + (xi + z) * (xi + z)) + (1 - a) * (xi + z);
  }
  else if (limit)
  {
    if (kind == "radial" && z <= 1e-9)
      return false;
    double a = acos(std::clamp(z, -1., 1.));
    if (kind == "radial")
      a = tan(a);
    if (a > limit)
      return false;
    den = a < 1e-12 ? 1 : d.head<2>().norm() / radius(a);
  }
  else if (z <= 1e-9)
    return false;
  double u = fx * d.x() / den + cx, v = fy * d.y() / den + cy;
  return u >= -.5 && u <= w - .5 && v >= -.5 && v <= h - .5;
}
string Camera::notes() const
{
  string out;
  if (!limit)
    return out;
  int i = 0;
  for (auto v : {ray(-.5, cy), ray(w - .5, cy), ray(cx, -.5), ray(cx, h - .5)})
  {
    string side(1, "LRTB"[i++]);
    double a = acos(v.z());
    if (kind == "radial")
      a = tan(a);
    if (a >= limit * (1 - 1e-6))
      out += side + " past projection limit. ";
    else if (kind == "fisheye" && radius(a + 1e-6) - radius(a - 1e-6) < 1e-6)
      out += side + " extrapolated. ";
  }
  return out;
}
static J euler(R r)
{
  double d = hypot(r(0, 0), r(1, 0));
  return {(d < 1e-8 ? 0 : atan2(r(2, 1), r(2, 2))) * deg, atan2(-r(2, 0), d) * deg,
          (d < 1e-8 ? atan2(-r(0, 1), r(1, 1)) : atan2(r(1, 0), r(0, 0))) * deg};
}
static J transform(Pose p)
{
  R m = p.linear();
  return {
      {"R", {vec(m.row(0)), vec(m.row(1)), vec(m.row(2))}}, {"t", vec(p.translation())}, {"euler", euler(m)}};
}
// RFU mounting angles of the optical frame in the IMU. Heading turns from
// +Y toward +X. Positive roll tilts the image top toward the camera's right.
static J mountAngles(const R& imuFromCamera)
{
  const V forward = imuFromCamera.col(2), top = -imuFromCamera.col(1);
  V right(forward.y(), -forward.x(), 0);
  const double horizontal = right.norm();
  const double elevation = atan2(forward.z(), horizontal) * deg;
  if (horizontal < 1e-8)
    return {nullptr, elevation, nullptr};
  right /= horizontal;
  return {atan2(forward.x(), forward.y()) * deg, elevation,
          atan2(top.dot(right), top.dot(right.cross(forward))) * deg};
}

J Camera::describe(int id, YAML::Node c, string temp) const
{
  auto o = transform(T);
  auto b = J::array();
  for (int k = 0; k < 4; k++)
  {
    J edge = J::array();
    for (int i = 0; i <= 16; i++)
    {
      double a = i / 16.;
      edge.push_back(vec(T.linear() * ray(w * (k == 0   ? a
                                               : k == 1 ? 1
                                               : k == 2 ? 1 - a
                                                        : 0) -
                                              .5,
                                          h * (k == 0   ? 0
                                               : k == 1 ? a
                                               : k == 2 ? 1
                                                        : 1 - a) -
                                              .5)));
    }
    b.push_back(edge);
  }
  auto off = [&](double u, double v) { return acos(ray(u, v).z()) * deg; };
  string file = temp + "/visible-" + std::to_string(id) + ".bin", mask;
  for (int y = 0; y < 360; y++)
  {
    double e = (89.75 - y * .5) / deg;
    for (int x = 0; x < 720; x++)
    {
      double a = (-179.75 + x * .5) / deg;
      mask.push_back(sees(V(cos(e) * sin(a), cos(e) * cos(a), sin(e))));
    }
  }
  save(file, mask);
  o.update({{"slot", id},
            {"enabled", c["enabled"].as<bool>(true)},
            {"estimator", c["use_in_estimator"].as<bool>(true)},
            {"model", kind},
            {"size", {w, h}},
            {"intrinsics", {fx, fy, cx, cy}},
            {"coeffs", k},
            {"fov",
             {off(-.5, cy) + off(w - .5, cy), off(cx, -.5) + off(cx, h - .5),
              off(-.5, -.5) + off(w - .5, h - .5)}},
            {"mask", file},
            {"notes", notes()},
            {"border", b}});
  return o;
}
J models(const string& file)
{
  J out = J::object();
  try
  {
    auto cameras = YAML::Load(read(file))["cameras"];
    for (int i = 0; i < 4; i++)
      if (auto c = cameras[cam(i)]; c && c["intrinsics"])
        out[std::to_string(i)] = Camera(c, Pose::Identity(), false).model();
  }
  catch (std::exception& e)
  {
    std::cerr << e.what() << std::endl;
  }
  return out;
}
J rig(const J& q)
{
  string path = str(q, "config");
  auto root = YAML::Load(read(path));
  auto m = root["imu"]["T_B_I"];
  Pose imu = m ? pose(m) : Pose::Identity();
  J data = {
      {"imu", transform(imu)}, {"cameras", J::array()}, {"pairs", J::array()}, {"models", models(path)}};
  data["imu"]["assumedBody"] = !m;
  data["imu"]["body"] = (imu.matrix() - Eigen::Matrix4d::Identity()).cwiseAbs().maxCoeff() < 1e-9;
  std::map<int, Camera> cameras;
  for (int i = 0; i < 4; i++)
    if (auto c = root["cameras"][cam(i)]; c && !c["calibration_pending"].as<bool>(false))
    {
      Camera a(c, pose(c["T_B_C"]), false);
      auto camera = a.describe(i, c, str(q, "temp"));
      const Pose imuFromCamera = imu.inverse() * a.T;
      camera["T_I_C"] = transform(imuFromCamera);
      camera["angles"] = mountAngles(imuFromCamera.linear());
      data["cameras"].push_back(std::move(camera));
      cameras.emplace(i, a);
    }
  require(!cameras.empty(), "No complete pair yet. Import a Camera-IMU chain to view body geometry.");
  auto pair = [&](int i, int j)
  {
    auto& a = cameras.at(i);
    auto& b = cameras.at(j);
    Pose delta = a.T.inverse() * b.T;
    data["pairs"].push_back({i, j, 1000 * delta.translation().norm(), angle(a, b), vec(delta.translation()),
                             euler(delta.linear())});
  };
  if (root["stereo_pairs"])
  {
    for (auto p : root["stereo_pairs"])
      if (cameras.count(p["left"].as<int>()) && cameras.count(p["right"].as<int>()))
        pair(p["left"].as<int>(), p["right"].as<int>());
  }
  else
    for (int i : {0, 2})
      if (cameras.count(i) && cameras.count(i + 1))
        pair(i, i + 1);
  return data;
}
} // namespace native
