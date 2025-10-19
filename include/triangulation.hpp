#pragma once
#include "geometry.hpp"
#include <algorithm>
#include <format>
#include <map>
#include <set>
#include <vector>

namespace geometry::triangulation {

inline constexpr double EPS = 1e-12;

struct DelaunayTriangle {
    Point2D a, b, c;

    DelaunayTriangle(Point2D a, Point2D b, Point2D c) : a(a), b(b), c(c) {}

    [[nodiscard]] Point2D Circumcenter() const noexcept {
        const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
        if (std::abs(d) < EPS) {
            return {(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0};
        }
        const double ax2ay2 = a.x * a.x + a.y * a.y;
        const double bx2by2 = b.x * b.x + b.y * b.y;
        const double cx2cy2 = c.x * c.x + c.y * c.y;

        const double ux = (ax2ay2 * (b.y - c.y) + bx2by2 * (c.y - a.y) + cx2cy2 * (a.y - b.y)) / d;
        const double uy = (ax2ay2 * (c.x - b.x) + bx2by2 * (a.x - c.x) + cx2cy2 * (b.x - a.x)) / d;
        return {ux, uy};
    }

    [[nodiscard]] double Circumradius() const noexcept {
        const Point2D center = Circumcenter();
        return center.DistanceTo(a);
    }

    [[nodiscard]] bool ContainsPoint(const Point2D &p) const noexcept {
        const Point2D center = Circumcenter();
        const double r = Circumradius();
        return center.DistanceTo(p) < r - EPS;
    }

    [[nodiscard]] std::array<Point2D, 3> vertices() const noexcept { return {a, b, c}; }
};

struct Edge {
    Point2D p1, p2;
    Edge(Point2D u, Point2D v) : p1(u), p2(v) {
        if ((p2.x < p1.x) || (p2.x == p1.x && p2.y < p1.y))
            std::swap(p1, p2);
    }
};
struct EdgeLess {
    bool operator()(const Edge &e1, const Edge &e2) const noexcept {
        if (e1.p1.x != e2.p1.x)
            return e1.p1.x < e2.p1.x;
        if (e1.p1.y != e2.p1.y)
            return e1.p1.y < e2.p1.y;
        if (e1.p2.x != e2.p2.x)
            return e1.p2.x < e2.p2.x;
        return e1.p2.y < e2.p2.y;
    }
};

inline GeometryResult<std::vector<DelaunayTriangle>> DelaunayTriangulation(std::span<const Point2D> points) {
    if (points.size() < 3)
        return std::unexpected(GeometryError::InsufficientPoints);

    double min_x = points[0].x, max_x = points[0].x;
    double min_y = points[0].y, max_y = points[0].y;
    for (const auto &p : points) {
        min_x = std::min(min_x, p.x);
        max_x = std::max(max_x, p.x);
        min_y = std::min(min_y, p.y);
        max_y = std::max(max_y, p.y);
    }
    const double delta_max = std::max(max_x - min_x, max_y - min_y);
    const double mid_x = (min_x + max_x) / 2.0;
    const double mid_y = (min_y + max_y) / 2.0;

    const Point2D s1{mid_x - 20.0 * delta_max, mid_y - 1.0 * delta_max};
    const Point2D s2{mid_x + 0.0 * delta_max, mid_y + 20.0 * delta_max};
    const Point2D s3{mid_x + 20.0 * delta_max, mid_y - 1.0 * delta_max};

    std::vector<DelaunayTriangle> tris;
    tris.emplace_back(s1, s2, s3);

    for (const Point2D &pt : points) {
        std::vector<DelaunayTriangle> bad;
        bad.reserve(tris.size());
        for (const auto &t : tris)
            if (t.ContainsPoint(pt))
                bad.push_back(t);

        std::map<Edge, int, EdgeLess> edge_count;
        for (const auto &t : bad) {
            const auto vs = t.vertices();
            ++edge_count[Edge{vs[0], vs[1]}];
            ++edge_count[Edge{vs[1], vs[2]}];
            ++edge_count[Edge{vs[2], vs[0]}];
        }

        std::vector<Edge> boundary;
        boundary.reserve(edge_count.size());
        for (auto &[e, cnt] : edge_count)
            if (cnt == 1)
                boundary.push_back(e);

        std::vector<DelaunayTriangle> kept;
        kept.reserve(tris.size());
        for (const auto &t : tris) {
            if (!t.ContainsPoint(pt))
                kept.push_back(t);
        }
        tris.swap(kept);

        for (const auto &e : boundary) {
            tris.emplace_back(e.p1, e.p2, pt);
        }
    }

    std::erase_if(tris, [&](const DelaunayTriangle &t) {
        return (t.a == s1 || t.a == s2 || t.a == s3 || t.b == s1 || t.b == s2 || t.b == s3 || t.c == s1 || t.c == s2 ||
                t.c == s3);
    });

    return tris;
}
}  // namespace geometry::triangulation

template <>
struct std::formatter<geometry::triangulation::DelaunayTriangle> {
    constexpr auto parse(std::format_parse_context &ctx) { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::triangulation::DelaunayTriangle &t, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "DelaunayTriangle({}, {}, {})", t.a, t.b, t.c);
    }
};
