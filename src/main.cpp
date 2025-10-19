#include "convex_hull.hpp"
#include "geometry.hpp"
#include "intersections.hpp"
#include "queries.hpp"
#include "shape_utils.hpp"
#include "triangulation.hpp"
#include "visualization.hpp"

#include <algorithm>
#include <print>
#include <ranges>

using namespace geometry;

namespace rng = std::ranges;
namespace views = std::ranges::views;

void PrintAllIntersections(const Shape &shape, geometry::ShapesView others) {
    std::println("\n=== Intersections ===");

    auto supports = [](const Shape &a, const Shape &b) {
        const bool aL = std::holds_alternative<Line>(a);
        const bool aC = std::holds_alternative<Circle>(a);
        const bool bL = std::holds_alternative<Line>(b);
        const bool bC = std::holds_alternative<Circle>(b);
        return (aL && bL) || (aL && bC) || (aC && bL) || (aC && bC);
    };

    auto view = others | views::filter([&](const Shape &s) { return &s != &shape; }) |
                views::filter([&](const Shape &s) { return supports(shape, s); });

    for (const Shape &s : view) {
        if (auto res = geometry::intersections::GetIntersectPoint(shape, s)) {
            std::println("Пересечение найдено в точке {} между фигурами {} и {}", *res, shape, s);
        } else {
            std::println("Фигуры {} и {} не пересекаются", shape, s);
        }
    }
}

void PrintDistancesFromPointToShapes(Point2D p, geometry::ShapesView shapes) {
    std::println("\n=== Distance from Point Test ===");
    std::println("Testing point: {}", p);

    auto sample = shapes | views::take(5);
    for (const Shape &s : sample) {
        const double d = geometry::queries::DistanceToPoint(s, p);
        std::println("Расстояние от точки {} до фигуры {} равно {:.4f}", p, s, d);
    }
}

void PerformShapeAnalysis(geometry::ShapesView shapes) {
    std::println("\n=== Shape Analysis ===");

    const auto collisions = geometry::utils::FindAllCollisions(shapes);
    std::println("Найдено {} пересечений (по BoundingBox):", collisions.size());
    for (const auto &[a, b] : collisions) {
        std::println("  {}  <->  {}", a, b);
    }

    if (auto idx = geometry::utils::FindHighestShape(shapes)) {
        const double h = geometry::queries::GetHeight(shapes[*idx]);
        std::println("Самая высокая фигура: idx={} (height={:.2f}) → {}", *idx, h, shapes[*idx]);
    } else {
        std::println("Список фигур пуст");
    }

    std::println("Расстояния между поддерживаемыми парами фигур:");
    const std::size_t n = shapes.size();
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i + 1; j < n; ++j) {
            if (auto d = geometry::queries::DistanceBetweenShapes(shapes[i], shapes[j])) {
                std::println("  dist({} , {}) = {:.4f}", shapes[i], shapes[j], *d);
            }
        }
    }
}

void PerformExtraShapeAnalysis(std::span<const Shape> shapes) {
    std::println("\n=== Shape Extra Analysis ===");

    auto high =
        shapes | views::filter([](const Shape &s) { return geometry::queries::GetHeight(s) > 50.0; }) | views::take(3);

    std::println("3 любые фигуры выше 50.0:");
    for (const Shape &s : high) {
        std::println("  {} (h={:.2f})", s, geometry::queries::GetHeight(s));
    }

    if (!shapes.empty()) {
        auto idx = views::iota(std::size_t{0}, shapes.size());
        auto by_h = [&](std::size_t i) { return geometry::queries::GetHeight(shapes[i]); };
        auto it_min = std::ranges::min_element(idx, {}, by_h);
        auto it_max = std::ranges::max_element(idx, {}, by_h);

        std::println("Минимальная высота: idx={}, h={:.2f} → {}", *it_min,
                     geometry::queries::GetHeight(shapes[*it_min]), shapes[*it_min]);
        std::println("Максимальная высота: idx={}, h={:.2f} → {}", *it_max,
                     geometry::queries::GetHeight(shapes[*it_max]), shapes[*it_max]);
    }
}

int main() {
    utils::ShapeGenerator generator(-50.0, 50.0, 5.0, 25.0);

    //
    // После реализации всех фигур, замените GenerateTriangles на GenerateShapes
    //
    std::vector<Shape> shapes = generator.GenerateShapes(15);

    std::println("Generated {} random shapes", shapes.size());

    // Выведите индекс каждой фигуры и её высоту
    for (std::size_t i = 0; i < shapes.size(); ++i) {
        std::println("[{:02}] height={:.2f}  {}", i, geometry::queries::GetHeight(shapes[i]), shapes[i]);
    }

    //
    // Вызываем разработанные функции
    //
    PrintAllIntersections(shapes[0], shapes);

    PrintDistancesFromPointToShapes(Point2D{10.0, 10.0}, shapes);

    PerformShapeAnalysis(shapes);

    PerformExtraShapeAnalysis(shapes);

    //
    // Рисуем все фигуры
    //
    // Важно: после изучения графика - нажмите Enter чтобы продолжить выполнение и построить 2ой график
    //
    geometry::visualization::Draw(shapes);

    //
    // Формируем список из вершин всех фигур
    //
    std::vector<Point2D> points;
    points.reserve(shapes.size() * 8);

    for (const Shape &s : shapes) {
        std::visit(geometry::queries::Multilambda{[&](const Line &l) {
                                                      auto v = l.Vertices();
                                                      points.insert(points.end(), v.begin(), v.end());
                                                  },
                                                  [&](const Triangle &t) {
                                                      auto v = t.Vertices();
                                                      points.insert(points.end(), v.begin(), v.end());
                                                  },
                                                  [&](const Rectangle &r) {
                                                      auto v = r.Vertices();
                                                      points.insert(points.end(), v.begin(), v.end());
                                                  },
                                                  [&](const RegularPolygon &rp) {
                                                      auto v = rp.Vertices();
                                                      points.insert(points.end(), v.begin(), v.end());
                                                  },
                                                  [&](const Circle &c) {
                                                      auto v = c.Vertices();
                                                      points.insert(points.end(), v.begin(), v.end());
                                                  },
                                                  [&](const Polygon &poly) {
                                                      const auto &v = poly.Vertices();
                                                      points.insert(points.end(), v.begin(), v.end());
                                                  }},
                   s);
    }

    //
    // Находим список точек, для построения выпуклой оболочки - convex hull - алгоритмом Грэхема
    // Создаём из них объект класса `Polygon` и добавляем его в список shapes
    // Рисуем все фигуры
    //

    if (auto hull = geometry::convex_hull::GrahamScan(geometry::PointsView{points})) {
        geometry::Polygon hull_poly{*hull};
        shapes.push_back(hull_poly);

        geometry::visualization::Draw(shapes);
    } else {
        std::println("GrahamScan failed: {}", (int)hull.error());
    }

    //
    // после изучения графика - нажмите Enter чтобы продолжить выполнение и построить 3ий график
    //

    {
        std::vector<Point2D> points = {{0, 0}, {10, 0}, {5, 8}, {15, 5}, {2, 12}};

        //
        // Используйте список точек points или свой, чтобы
        // выполнить алгоритм триангуляции Делоне алгоритмом Боуэра-Ватсона
        //
        // После успешного завершения алгоритма - выведите результат для проверки
        // используя geometry::visualization::Draw
        //

        if (auto tri = geometry::triangulation::DelaunayTriangulation(geometry::PointsView{points})) {
            geometry::visualization::Draw(*tri);
        } else {
            std::println("DelaunayTriangulation failed: {}", (int)tri.error());
        }
    }
    return 0;
}