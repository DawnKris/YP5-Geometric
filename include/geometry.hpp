#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <expected>
#include <format>
#include <numbers>
#include <numeric>
#include <optional>
#include <print>
#include <ranges>
#include <variant>
#include <vector>

namespace geometry {

/*
 * Добавьте к методам класса Point2D и Lines2DDyn все необходимые аттрибуты и спецификаторы
 * Важно: Возвращаемый тип и принимаемые аргументы менять не нужно
 */
struct Point2D {
    double x, y;

    constexpr Point2D() noexcept : x(0), y(0) {}
    constexpr Point2D(double x, double y) noexcept : x(x), y(y) {}

    // Comparison
    [[nodiscard]] constexpr bool operator<(const Point2D &other) const noexcept {
        return (x < other.x) || (x == other.x && y < other.y);
    }
    [[nodiscard]] constexpr bool operator==(const Point2D &other) const noexcept {
        return x == other.x && y == other.y;
    }

    // Binary math operators
    [[nodiscard]] constexpr Point2D operator+(const Point2D &other) const noexcept {
        return {x + other.x, y + other.y};
    }
    [[nodiscard]] constexpr Point2D operator-(const Point2D &other) const noexcept {
        return {x - other.x, y - other.y};
    }
    [[nodiscard]] constexpr Point2D operator*(double value) const noexcept { return {x * value, y * value}; }
    [[nodiscard]] constexpr Point2D operator/(double value) const noexcept { return {x / value, y / value}; }

    // Binary geometry operations
    [[nodiscard]] constexpr double Dot(const Point2D &other) const noexcept { return x * other.x + y * other.y; }
    [[nodiscard]] constexpr double Cross(const Point2D &other) const noexcept { return x * other.y - y * other.x; }
    [[nodiscard]] double Length() const noexcept { return std::sqrt(x * x + y * y); }
    [[nodiscard]] double DistanceTo(const Point2D &other) const noexcept { return (*this - other).Length(); }

    [[nodiscard]] Point2D Normalize() const noexcept {
        const double len = Length();
        return (len > 0.0) ? Point2D{x / len, y / len} : Point2D{0.0, 0.0};
    }
};

template <size_t N>
struct Lines2D {
    std::array<double, N> x;
    std::array<double, N> y;
};

struct Lines2DDyn {
    std::vector<double> x;
    std::vector<double> y;

    void Reserve(size_t n) noexcept {
        x.reserve(n);
        y.reserve(n);
    }
    void PushBack(Point2D p) noexcept {
        x.push_back(p.x);
        y.push_back(p.y);
    }
    void PushBack(double px, double py) noexcept {
        x.push_back(px);
        y.push_back(py);
    }
    [[nodiscard]] Point2D Front() const noexcept { return {x.front(), y.front()}; }
};

struct BoundingBox {
    double min_x{}, min_y{}, max_x{}, max_y{};

    [[nodiscard]] constexpr double Width() const noexcept { return max_x - min_x; }

    [[nodiscard]] constexpr double Height() const noexcept { return max_y - min_y; }

    [[nodiscard]] constexpr Point2D Center() const noexcept { return {(min_x + max_x) / 2.0, (min_y + max_y) / 2.0}; }

    [[nodiscard]] constexpr bool Overlaps(const BoundingBox &other) const noexcept {
        return !(max_x < other.min_x || other.max_x < min_x || max_y < other.min_y || other.max_y < min_y);
    }
};

struct Line {
    Point2D start, end;

    [[nodiscard]] constexpr double Length() const noexcept {
        const double dx = end.x - start.x;
        const double dy = end.y - start.y;
        return std::sqrt(dx * dx + dy * dy);
    }

    [[nodiscard]] constexpr Point2D Direction() const noexcept {
        const double dx = end.x - start.x;
        const double dy = end.y - start.y;
        const double len = std::sqrt(dx * dx + dy * dy);
        return (len > 0.0) ? Point2D{dx / len, dy / len} : Point2D{0.0, 0.0};
    }

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        const double minx = std::min(start.x, end.x);
        const double maxx = std::max(start.x, end.x);
        const double miny = std::min(start.y, end.y);
        const double maxy = std::max(start.y, end.y);
        return {minx, miny, maxx, maxy};
    }

    [[nodiscard]] constexpr double Height() const noexcept { return std::max(start.y, end.y); }

    [[nodiscard]] constexpr Point2D Center() const noexcept {
        return {(start.x + end.x) * 0.5, (start.y + end.y) * 0.5};
    }

    [[nodiscard]] constexpr std::array<Point2D, 2> Vertices() const noexcept { return {start, end}; }
    Lines2D<2> Lines() const { return {{start.x, end.x}, {start.y, end.y}}; }
};

struct Triangle {
    Point2D a, b, c;

    [[nodiscard]] constexpr double Area() const noexcept {
        return std::abs((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)) * 0.5;
    }

    [[nodiscard]] constexpr double Height() const noexcept { return std::max({a.y, b.y, c.y}); }

    [[nodiscard]] constexpr Point2D Center() const noexcept {
        return {(a.x + b.x + c.x) / 3.0, (a.y + b.y + c.y) / 3.0};
    }

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        const double minx = std::min({a.x, b.x, c.x});
        const double maxx = std::max({a.x, b.x, c.x});
        const double miny = std::min({a.y, b.y, c.y});
        const double maxy = std::max({a.y, b.y, c.y});
        return {minx, miny, maxx, maxy};
    }

    [[nodiscard]] constexpr std::array<Point2D, 3> Vertices() const noexcept { return {a, b, c}; }

    [[nodiscard]] constexpr Lines2D<4> Lines() const noexcept { return {{a.x, b.x, c.x, a.x}, {a.y, b.y, c.y, a.y}}; }
};

struct Rectangle {
    Point2D bottom_left;
    double width{}, height{};

    [[nodiscard]] constexpr double Area() const noexcept { return width * height; }

    [[nodiscard]] constexpr double Height() const noexcept { return bottom_left.y + height; }

    [[nodiscard]] constexpr Point2D Center() const noexcept {
        return {bottom_left.x + width / 2.0, bottom_left.y + height / 2.0};
    }

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {bottom_left.x, bottom_left.y, bottom_left.x + width, bottom_left.y + height};
    }

    [[nodiscard]] constexpr std::array<Point2D, 4> Vertices() const noexcept {
        return {bottom_left,
                {bottom_left.x + width, bottom_left.y},
                {bottom_left.x + width, bottom_left.y + height},
                {bottom_left.x, bottom_left.y + height}};
    }

    [[nodiscard]] constexpr Lines2D<5> Lines() const noexcept {
        const auto verts = Vertices();
        return {{verts[0].x, verts[1].x, verts[2].x, verts[3].x, verts[0].x},
                {verts[0].y, verts[1].y, verts[2].y, verts[3].y, verts[0].y}};
    }
};

struct RegularPolygon {
    Point2D center_p;
    double radius;
    int sides;

    constexpr RegularPolygon(Point2D center, double radius, int sides)
        : center_p(center), radius(radius), sides(sides) {}

    [[nodiscard]] constexpr Point2D Center() const noexcept { return center_p; }
    [[nodiscard]] constexpr double Height() const noexcept { return center_p.y + radius; }

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {center_p.x - radius, center_p.y - radius, center_p.x + radius, center_p.y + radius};
    }

    [[nodiscard]] std::vector<Point2D> Vertices() const {
        std::vector<Point2D> points;
        points.reserve(sides);

        for (int i = 0; i < sides; ++i) {
            const double angle = 2 * std::numbers::pi * i / sides;
            points.emplace_back(center_p.x + radius * std::cos(angle), center_p.y + radius * std::sin(angle));
        }
        return points;
    }

    [[nodiscard]] Lines2DDyn Lines() const {
        Lines2DDyn lines;
        lines.Reserve(static_cast<size_t>(sides) + 1);
        for (int i = 0; i < sides; ++i) {
            const double angle = 2 * std::numbers::pi * i / sides;
            lines.PushBack(center_p.x + radius * std::cos(angle), center_p.y + radius * std::sin(angle));
        }
        if (sides > 0) {
            lines.PushBack(lines.Front());
        }
        return lines;
    }
};

struct Circle {
    Point2D center_p;
    double radius;

    constexpr Circle(Point2D center, double radius) : center_p(center), radius(radius) {}

    [[nodiscard]] constexpr BoundingBox BoundBox() const noexcept {
        return {center_p.x - radius, center_p.y - radius, center_p.x + radius, center_p.y + radius};
    }

    [[nodiscard]] constexpr double Height() const noexcept { return center_p.y + radius; }
    [[nodiscard]] constexpr Point2D Center() const noexcept { return center_p; }

    [[nodiscard]] std::vector<Point2D> Vertices(size_t N = 30) const {
        std::vector<Point2D> pts;
        pts.reserve(N);
        for (size_t i = 0; i < N; ++i) {
            const double angle = 2 * std::numbers::pi * double(i) / double(N);
            pts.emplace_back(center_p.x + radius * std::cos(angle), center_p.y + radius * std::sin(angle));
        }
        return pts;
    }

    [[nodiscard]] Lines2DDyn Lines(size_t N = 100) const {
        Lines2DDyn lines;
        lines.Reserve(N + 1);
        for (size_t i = 0; i < N; ++i) {
            const double angle = 2 * std::numbers::pi * double(i) / double(N);
            lines.PushBack(center_p.x + radius * std::cos(angle), center_p.y + radius * std::sin(angle));
        }
        if (N > 0)
            lines.PushBack(lines.Front());
        return lines;
    }
};

class Polygon {
public:
    Polygon() = default;
    explicit Polygon(std::vector<Point2D> points) : points_(std::move(points)) { RecomputeBoundingBox(); }

    [[nodiscard]] double Height() const noexcept {
        if (points_.empty())
            return 0.0;
        return std::ranges::max(points_, {}, &Point2D::y).y;
    }

    [[nodiscard]] Point2D Center() const noexcept {
        if (points_.empty())
            return {0, 0};
        auto [sx, sy] =
            std::accumulate(points_.begin(), points_.end(), std::pair{0.0, 0.0},
                            [](auto acc, const Point2D &p) { return std::pair{acc.first + p.x, acc.second + p.y}; });
        const double n = double(points_.size());
        return {sx / n, sy / n};
    }

    [[nodiscard]] BoundingBox BoundBox() const noexcept { return bounding_box_; }

    [[nodiscard]] std::vector<Point2D> Vertices(size_t = 30) const { return points_; }

    [[nodiscard]] Lines2DDyn Lines(size_t = 100) const {
        Lines2DDyn lines;
        if (points_.empty())
            return lines;

        lines.Reserve(points_.size() + 1);
        for (const auto &p : points_)
            lines.PushBack(p);
        lines.PushBack(points_.front());
        return lines;
    }

private:
    void RecomputeBoundingBox() noexcept {
        if (points_.empty()) {
            bounding_box_ = {0, 0, 0, 0};
            return;
        }
        double minx = points_.front().x, maxx = minx;
        double miny = points_.front().y, maxy = miny;
        for (const auto &p : points_) {
            minx = std::min(minx, p.x);
            maxx = std::max(maxx, p.x);
            miny = std::min(miny, p.y);
            maxy = std::max(maxy, p.y);
        }
        bounding_box_ = {minx, miny, maxx, maxy};
    }

    std::vector<Point2D> points_;
    BoundingBox bounding_box_;
};

using Shape = std::variant<Line, Triangle, Rectangle, RegularPolygon, Circle, Polygon>;

enum class GeometryError { Unsupported, NoIntersection, InvalidInput, DegenrateCase, InsufficientPoints };

template <typename T>
using GeometryResult = std::expected<T, GeometryError>;

using PointsView = std::span<const Point2D>;
using ShapesView = std::span<const Shape>;

}  // namespace geometry

template <>
struct std::formatter<geometry::Point2D> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Point2D &p, FormatContext &ctx) const {
        return format_to(ctx.out(), "({:.2f}, {:.2f})", p.x, p.y);
    }
};
template <>
struct std::formatter<std::vector<geometry::Point2D>> {
    bool use_new_line = false;

    constexpr auto parse(std::format_parse_context &ctx) {
        auto it = ctx.begin();
        const auto end = ctx.end();

        if (it != end && *it == ':') {
            ++it;
            constexpr std::string_view tag = "new_line";
            if (std::distance(it, end) >= static_cast<long>(tag.size()) && std::equal(tag.begin(), tag.end(), it)) {
                use_new_line = true;
                std::advance(it, tag.size());
            }
        }

        if (it != end && *it != '}')
            throw std::format_error("invalid format for vector<Point2D>");
        return it;
    }

    template <typename FormatContext>
    auto format(const std::vector<geometry::Point2D> &v, FormatContext &ctx) const {
        auto out = ctx.out();

        if (use_new_line) {
            for (const auto &p : v) {
                out = std::format_to(out, "\n\t{}", p);
            }
        } else {
            for (size_t i = 0; i < v.size(); ++i) {
                out = std::format_to(out, "{}", v[i]);
                if (i + 1 < v.size())
                    out = std::format_to(out, " ");
            }
        }

        return out;
    }
};

template <>
struct std::formatter<geometry::Shape> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Shape &shape, FormatContext &ctx) const {
        return std::visit([&](const auto &s) { return std::format_to(ctx.out(), "{}", s); }, shape);
    }
};

template <>
struct std::formatter<geometry::Line> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Line &l, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Line({}, {})", l.start, l.end);
    }
};

template <>
struct std::formatter<geometry::Circle> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Circle &c, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Circle(center={}, r={:.2f})", c.center_p, c.radius);
    }
};

template <>
struct std::formatter<geometry::Rectangle> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Rectangle &r, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Rectangle(bottom_left={}, w={:.2f}, h={:.2f})", r.bottom_left, r.width,
                              r.height);
    }
};

template <>
struct std::formatter<geometry::RegularPolygon> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::RegularPolygon &p, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "RegularPolygon(center={}, r={:.2f}, sides={})", p.center_p, p.radius,
                              p.sides);
    }
};
template <>
struct std::formatter<geometry::Triangle> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Triangle &t, FormatContext &ctx) const {
        return std::format_to(ctx.out(), "Triangle({}, {}, {})", t.a, t.b, t.c);
    }
};
template <>
struct std::formatter<geometry::Polygon> {
    constexpr auto parse(std::format_parse_context &ctx) const { return ctx.begin(); }

    template <typename FormatContext>
    auto format(const geometry::Polygon &poly, FormatContext &ctx) const {
        auto out = ctx.out();
        out = std::format_to(out, "Polygon[{} points]: [", poly.Vertices().size());

        for (const auto &p : poly.Vertices()) {
            out = std::format_to(out, "{} ", p);
        }

        return std::format_to(out, "]");
    }
};
