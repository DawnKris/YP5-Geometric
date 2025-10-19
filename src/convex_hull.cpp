#include "convex_hull.hpp"
#include <algorithm>

namespace geometry::convex_hull {

inline constexpr double EPS = 1e-12;

static inline double cross(const Point2D &a, const Point2D &b) noexcept { return a.Cross(b); }

[[nodiscard]] inline double CrossProduct(const Point2D &p1, const Point2D &m, const Point2D &p2) noexcept {
    return (p1 - m).Cross(p2 - m);
}

static inline double dist2(const Point2D &a, const Point2D &b) noexcept {
    const double dx = a.x - b.x, dy = a.y - b.y;
    return dx * dx + dy * dy;
}

[[nodiscard]] GeometryResult<std::vector<Point2D>> GrahamScan(PointsView points) noexcept {
    if (points.size() < 2)
        return std::unexpected{GeometryError::InsufficientPoints};

    std::vector<Point2D> pts(points.begin(), points.end());
    std::ranges::sort(pts, [](const Point2D &a, const Point2D &b) { return (a.x < b.x) || (a.x == b.x && a.y < b.y); });
    pts.erase(std::unique(pts.begin(), pts.end(),
                          [](const Point2D &a, const Point2D &b) {
                              return std::abs(a.x - b.x) < EPS && std::abs(a.y - b.y) < EPS;
                          }),
              pts.end());
    if (pts.size() < 2)
        return std::unexpected{GeometryError::InsufficientPoints};

    auto p0_it = std::ranges::min_element(
        pts, [](const Point2D &a, const Point2D &b) { return (a.y < b.y) || (a.y == b.y && a.x < b.x); });
    const Point2D p0 = *p0_it;
    std::swap(*p0_it, pts.front());

    std::ranges::sort(pts.begin() + 1, pts.end(), [&](const Point2D &a, const Point2D &b) {
        const double c = cross(a - p0, b - p0);
        if (std::abs(c) < EPS) {
            return dist2(a, p0) < dist2(b, p0);
        }
        return c > 0;
    });

    StackForGrahamScan st;
    st.Push(pts[0]);
    st.Push(pts[1]);

    for (size_t i = 2; i < pts.size(); ++i) {
        while (st.Size() > 1) {
            const Point2D a = st.NextToTop();
            const Point2D b = st.Top();
            const Point2D c = pts[i];
            const double turn = (b - a).Cross(c - b);
            if (turn <= EPS)
                st.Pop();
            else
                break;
        }
        st.Push(pts[i]);
    }

    if (st.Size() < 2)
        return std::unexpected{GeometryError::DegenrateCase};

    return std::move(st).Extract();
}

}  // namespace geometry::convex_hull
