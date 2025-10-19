#pragma once
#include "geometry.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <variant>

namespace geometry::queries {

template <class... Ts>
struct Multilambda : Ts... {
    using Ts::operator()...;
};

inline double Dot(const geometry::Point2D &a, const geometry::Point2D &b) noexcept { return a.x * b.x + a.y * b.y; }
inline geometry::Point2D Sub(const geometry::Point2D &a, const geometry::Point2D &b) noexcept {
    return {a.x - b.x, a.y - b.y};
}
inline double Len2(const geometry::Point2D &v) noexcept { return v.x * v.x + v.y * v.y; }
inline double Len(const geometry::Point2D &v) noexcept { return std::sqrt(Len2(v)); }

inline double PointToSegment(const Point2D &p, const Point2D &a, const Point2D &b) {
    const auto ab = Sub(b, a);
    const auto ap = Sub(p, a);
    const double ab2 = Len2(ab);
    if (ab2 == 0.0)
        return Len(Sub(p, a));
    double t = Dot(ap, ab) / ab2;
    t = std::clamp(t, 0.0, 1.0);
    const geometry::Point2D proj{a.x + t * ab.x, a.y + t * ab.y};
    return Len(Sub(p, proj));
}

inline bool PointInPolygon(const Point2D &p, const std::vector<Point2D> &poly) {
    bool inside = false;
    const size_t n = poly.size();
    if (n < 3)
        return false;
    for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const auto &pi = poly[i];
        const auto &pj = poly[j];
        const bool inter =
            ((pi.y > p.y) != (pj.y > p.y)) && (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y + 0.0) + pi.x);
        if (inter)
            inside = !inside;
    }
    return inside;
}

inline double PointToPolyline(const Point2D &p, const std::vector<Point2D> &v) {
    if (v.empty())
        return 0.0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0, n = v.size(); i < n; ++i) {
        const auto &a = v[i];
        const auto &b = v[(i + 1) % n];
        best = std::min(best, PointToSegment(p, a, b));
    }
    return best;
}

struct PointToShapeDistanceVisitor {
    Point2D point;

    explicit PointToShapeDistanceVisitor(const Point2D &p) : point(p) {}

    double operator()(const Line &l) const { return PointToSegment(point, l.start, l.end); }
    double operator()(const Triangle &t) const {
        const std::vector<Point2D> verts = {t.a, t.b, t.c};
        if (PointInPolygon(point, verts))
            return 0.0;
        return PointToPolyline(point, verts);
    }
    double operator()(const Rectangle &r) const {
        const double minx = r.bottom_left.x, miny = r.bottom_left.y;
        const double maxx = r.bottom_left.x + r.width, maxy = r.bottom_left.y + r.height;
        const double dx = (point.x < minx) ? (minx - point.x) : (point.x > maxx ? point.x - maxx : 0.0);
        const double dy = (point.y < miny) ? (miny - point.y) : (point.y > maxy ? point.y - maxy : 0.0);
        if (dx == 0.0 && dy == 0.0)
            return 0.0;
        return std::sqrt(dx * dx + dy * dy);
    }
    double operator()(const RegularPolygon &rp) const {
        auto verts = rp.Vertices();
        if (PointInPolygon(point, verts))
            return 0.0;
        return PointToPolyline(point, verts);
    }
    double operator()(const Circle &c) const {
        const double d = point.DistanceTo(c.center_p);
        return std::max(0.0, d - c.radius);
    }
    double operator()(const Polygon &poly) const {
        const auto verts = poly.Vertices();
        if (verts.empty())
            return 0.0;
        if (PointInPolygon(point, verts))
            return 0.0;
        return PointToPolyline(point, verts);
    }
};

struct ShapeToShapeDistanceVisitor {
    std::optional<double> operator()(const Line &s, const Point2D &p) const {
        return PointToShapeDistanceVisitor{p}(s);
    }
    std::optional<double> operator()(const Triangle &s, const Point2D &p) const {
        return PointToShapeDistanceVisitor{p}(s);
    }
    std::optional<double> operator()(const Rectangle &s, const Point2D &p) const {
        return PointToShapeDistanceVisitor{p}(s);
    }
    std::optional<double> operator()(const RegularPolygon &s, const Point2D &p) const {
        return PointToShapeDistanceVisitor{p}(s);
    }
    std::optional<double> operator()(const Circle &s, const Point2D &p) const {
        return PointToShapeDistanceVisitor{p}(s);
    }
    std::optional<double> operator()(const Polygon &s, const Point2D &p) const {
        return PointToShapeDistanceVisitor{p}(s);
    }

    std::optional<double> operator()(const Point2D &p, const Line &s) const { return (*this)(s, p); }
    std::optional<double> operator()(const Point2D &p, const Triangle &s) const { return (*this)(s, p); }
    std::optional<double> operator()(const Point2D &p, const Rectangle &s) const { return (*this)(s, p); }
    std::optional<double> operator()(const Point2D &p, const RegularPolygon &s) const { return (*this)(s, p); }
    std::optional<double> operator()(const Point2D &p, const Circle &s) const { return (*this)(s, p); }
    std::optional<double> operator()(const Point2D &p, const Polygon &s) const { return (*this)(s, p); }

    std::optional<double> operator()(const Line &a, const Line &b) const {
        auto orient = [](const Point2D &p, const Point2D &q, const Point2D &r) {
            const double v = (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
            if (v > 0)
                return 1;
            if (v < 0)
                return -1;
            return 0;
        };
        auto onSeg = [](const Point2D &p, const Point2D &q, const Point2D &r) {
            return std::min(p.x, r.x) - 1e-12 <= q.x && q.x <= std::max(p.x, r.x) + 1e-12 &&
                   std::min(p.y, r.y) - 1e-12 <= q.y && q.y <= std::max(p.y, r.y) + 1e-12;
        };
        int o1 = orient(a.start, a.end, b.start);
        int o2 = orient(a.start, a.end, b.end);
        int o3 = orient(b.start, b.end, a.start);
        int o4 = orient(b.start, b.end, a.end);
        bool inter = (o1 * o2 < 0 && o3 * o4 < 0) || (o1 == 0 && onSeg(a.start, b.start, a.end)) ||
                     (o2 == 0 && onSeg(a.start, b.end, a.end)) || (o3 == 0 && onSeg(b.start, a.start, b.end)) ||
                     (o4 == 0 && onSeg(b.start, a.end, b.end));
        if (inter)
            return 0.0;

        double d = std::min({PointToSegment(a.start, b.start, b.end), PointToSegment(a.end, b.start, b.end),
                             PointToSegment(b.start, a.start, a.end), PointToSegment(b.end, a.start, a.end)});
        return d;
    }

    std::optional<double> operator()(const Circle &c1, const Circle &c2) const {
        const double d = c1.center_p.DistanceTo(c2.center_p);
        return std::optional<double>{std::max(0.0, d - (c1.radius + c2.radius))};
    }

    template <class T, class U>
    std::optional<double> operator()(const T &, const U &) const {
        return std::nullopt;
    }
};

inline double DistanceToPoint(const Shape &shape, const Point2D &point) {
    return std::visit(PointToShapeDistanceVisitor{point}, shape);
}

inline BoundingBox GetBoundBox(const Shape &shape) {
    return std::visit(
        Multilambda{[](const Line &s) { return s.BoundBox(); }, [](const Triangle &s) { return s.BoundBox(); },
                    [](const Rectangle &s) { return s.BoundBox(); },
                    [](const RegularPolygon &s) { return s.BoundBox(); }, [](const Circle &s) { return s.BoundBox(); },
                    [](const Polygon &s) { return s.BoundBox(); }},
        shape);
}

inline double GetHeight(const Shape &shape) {
    return std::visit(
        Multilambda{[](const Line &s) { return s.Height(); }, [](const Triangle &s) { return s.Height(); },
                    [](const Rectangle &s) { return s.Height(); }, [](const RegularPolygon &s) { return s.Height(); },
                    [](const Circle &s) { return s.Height(); }, [](const Polygon &s) { return s.Height(); }},
        shape);
}

inline bool BoundingBoxesOverlap(const Shape &shape1, const Shape &shape2) {
    const auto b1 = GetBoundBox(shape1);
    const auto b2 = GetBoundBox(shape2);
    return b1.Overlaps(b2);
}

inline std::optional<double> DistanceBetweenShapes(const Shape &shape1, const Shape &shape2) {
    return std::visit(ShapeToShapeDistanceVisitor{}, shape1, shape2);
}

}  // namespace geometry::queries
