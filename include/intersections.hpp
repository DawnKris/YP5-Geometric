#pragma once
#include "geometry.hpp"
#include <cmath>
#include <optional>
#include <stdexcept>

namespace geometry::intersections {

/*
 * Класс для поиска пересечений между двумя фигурами
 *
 * Требуется организовать возможность нахождения пересечений только для следующих комбинаций фигур:
 *    - Line   & Line
 *    - Circle & Circle
 *
 * Для всех остальных требуется вернуть std::nullopt
 */
class IntersectionVisitor {
    static constexpr Point2D LexiMin(const Point2D &a, const Point2D &b) noexcept {
        return (a.x < b.x) || (a.x == b.x && a.y < b.y) ? a : b;
    }

public:
    [[nodiscard]] std::optional<Point2D> operator()(const Line &l1, const Line &l2) const noexcept {
        const double x1 = l1.start.x, y1 = l1.start.y;
        const double x2 = l1.end.x, y2 = l1.end.y;
        const double x3 = l2.start.x, y3 = l2.start.y;
        const double x4 = l2.end.x, y4 = l2.end.y;

        const double dx1 = x2 - x1, dy1 = y2 - y1;
        const double dx2 = x4 - x3, dy2 = y4 - y3;
        const double denom = dx1 * dy2 - dy1 * dx2;

        if (std::abs(denom) < 1e-12)
            return std::nullopt;

        const double t = ((x3 - x1) * dy2 - (y3 - y1) * dx2) / denom;
        const double u = ((x3 - x1) * dy1 - (y3 - y1) * dx1) / denom;

        if (t < 0.0 || t > 1.0 || u < 0.0 || u > 1.0)
            return std::nullopt;

        return Point2D{x1 + t * dx1, y1 + t * dy1};
    }

    [[nodiscard]] std::optional<Point2D> operator()(const Line &l, const Circle &c) const noexcept {
        const Point2D A = l.start;
        const Point2D d = Point2D{l.end.x - l.start.x, l.end.y - l.start.y};
        const Point2D f = Point2D{A.x - c.center_p.x, A.y - c.center_p.y};

        const double a = d.Dot(d);
        const double b = 2.0 * f.Dot(d);
        const double cc = f.Dot(f) - c.radius * c.radius;

        const double disc = b * b - 4.0 * a * cc;
        if (disc < 0.0)
            return std::nullopt;

        const double sqrtD = std::sqrt(std::max(0.0, disc));
        const double t1 = (-b - sqrtD) / (2.0 * a);
        const double t2 = (-b + sqrtD) / (2.0 * a);

        std::optional<Point2D> ans;
        auto make_point = [&](double t) -> std::optional<Point2D> {
            if (t < 0.0 || t > 1.0)
                return std::nullopt;
            return Point2D{A.x + t * d.x, A.y + t * d.y};
        };

        auto p1 = make_point(t1);
        auto p2 = make_point(t2);

        if (p1 && p2)
            ans = LexiMin(*p1, *p2);
        else if (p1)
            ans = *p1;
        else if (p2)
            ans = *p2;
        return ans;
    }
    [[nodiscard]] std::optional<Point2D> operator()(const Circle &c, const Line &l) const noexcept {
        return (*this)(l, c);
    }

    [[nodiscard]] std::optional<Point2D> operator()(const Circle &c1, const Circle &c2) const noexcept {
        const Point2D p0 = c1.center_p;
        const Point2D p1 = c2.center_p;

        const double dx = p1.x - p0.x;
        const double dy = p1.y - p0.y;
        const double d = std::sqrt(dx * dx + dy * dy);

        const double r0 = c1.radius;
        const double r1 = c2.radius;

        if (d > r0 + r1 || d < std::abs(r0 - r1) || (d == 0.0 && r0 == r1))
            return std::nullopt;

        const double a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d);
        const double h_sq = r0 * r0 - a * a;
        const double h = (h_sq <= 0.0) ? 0.0 : std::sqrt(h_sq);

        const double xm = p0.x + a * dx / d;
        const double ym = p0.y + a * dy / d;

        if (h == 0.0) {
            return Point2D{xm, ym};
        } else {
            Point2D pA{xm + (-dy) * (h / d), ym + (dx) * (h / d)};
            Point2D pB{xm - (-dy) * (h / d), ym - (dx) * (h / d)};
            return LexiMin(pA, pB);
        }
    }

    template <class T, class U>
    [[nodiscard]] std::optional<Point2D> operator()(const T &, const U &) const {
        throw std::logic_error("Unsupported shapes for intersection");
    }
};

inline std::optional<Point2D> GetIntersectPoint(const Shape &shape1, const Shape &shape2) {
    return std::visit(IntersectionVisitor{}, shape1, shape2);
}

}  // namespace geometry::intersections
