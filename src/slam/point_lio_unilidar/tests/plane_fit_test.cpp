#include "plane_fit.hpp"
#include <cassert>
#include <limits>
#include <vector>

struct Point { float x, y, z; };
int main() {
    std::vector<Point> points{{2.03f,-.5f,0},{1.97f,-.25f,0},{2,0,0},
                              {1.97f,.25f,0},{2.03f,.5f,0}};
    Eigen::Vector4f plane;
    assert(point_lio::fitPlane<5>(plane, points, .1f));
    assert(std::abs(plane[2]) > .99999 && std::abs(plane[3]) < 1.e-6);
    for (auto &p : points) p.z = 1;
    assert(point_lio::fitPlane<5>(plane, points, .1f));
    assert(plane[2] < -.99999 && std::abs(plane[3] - 1) < 1.e-6);
    for (auto &p : points) p.z = p.x + 2*p.y;
    assert(point_lio::fitPlane<5>(plane, points, .0001f));
    assert(std::abs(plane.head<3>().dot(Eigen::Vector3f(1,2,-1).normalized())) > .99999);
    points[2].z += 1;
    assert(!point_lio::fitPlane<5>(plane, points, .001f));
    points[2].x = std::numeric_limits<float>::quiet_NaN();
    assert(!point_lio::fitPlane<5>(plane, points, .1f));
    for (auto &p : points) p.x = p.z = 0;
    assert(!point_lio::fitPlane<5>(plane, points, .1f));
    for (auto &p : points) p.y = 0;
    assert(!point_lio::fitPlane<5>(plane, points, .1f));
    points.pop_back();
    assert(!point_lio::fitPlane<5>(plane, points, .1f));
}
