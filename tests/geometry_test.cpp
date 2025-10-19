#include <gtest/gtest.h>

#include "geometry.hpp"
#include "queries.hpp"
#include "shape_utils.hpp"

using geometry::BoundingBox;
using geometry::Circle;
using geometry::Line;
using geometry::Point2D;
using geometry::Polygon;
using geometry::Rectangle;
using geometry::RegularPolygon;
using geometry::Shape;
using geometry::Triangle;

constexpr double EPS = 1e-9;
static inline void ExpectPointEq(const Point2D &a, const Point2D &b, double eps = EPS) {
    EXPECT_NEAR(a.x, b.x, eps);
    EXPECT_NEAR(a.y, b.y, eps);
}
static inline void ExpectBoxEq(const BoundingBox &a, const BoundingBox &b, double eps = EPS) {
    EXPECT_NEAR(a.min_x, b.min_x, eps);
    EXPECT_NEAR(a.min_y, b.min_y, eps);
    EXPECT_NEAR(a.max_x, b.max_x, eps);
    EXPECT_NEAR(a.max_y, b.max_y, eps);
}

TEST(LineTests, BasicMethods) {
    Line l{{0, 0}, {3, 4}};
    EXPECT_NEAR(l.Length(), 5.0, EPS);
    ExpectPointEq(l.Direction(), {0.6, 0.8});
    ExpectBoxEq(l.BoundBox(), {0, 0, 3, 4});
    EXPECT_NEAR(l.Height(), 4.0, EPS);
    ExpectPointEq(l.Center(), {1.5, 2.0});

    auto verts = l.Vertices();
    ExpectPointEq(verts[0], {0, 0});
    ExpectPointEq(verts[1], {3, 4});

    auto lines = l.Lines();
    ASSERT_EQ(lines.x.size(), 2u);
    ASSERT_EQ(lines.y.size(), 2u);
    EXPECT_NEAR(lines.x[0], 0, EPS);
    EXPECT_NEAR(lines.y[0], 0, EPS);
    EXPECT_NEAR(lines.x[1], 3, EPS);
    EXPECT_NEAR(lines.y[1], 4, EPS);
}

TEST(TriangleTests, BasicMethods) {
    Triangle t{{0, 0}, {4, 0}, {0, 3}};
    EXPECT_NEAR(t.Area(), 6.0, EPS);
    EXPECT_NEAR(t.Height(), 3.0, EPS);
    ExpectPointEq(t.Center(), {(0 + 4 + 0) / 3.0, (0 + 0 + 3) / 3.0});

    ExpectBoxEq(t.BoundBox(), {0, 0, 4, 3});

    auto v = t.Vertices();
    ExpectPointEq(v[0], {0, 0});
    ExpectPointEq(v[1], {4, 0});
    ExpectPointEq(v[2], {0, 3});

    auto lns = t.Lines();
    ASSERT_EQ(lns.x.size(), 4u);
    ASSERT_EQ(lns.y.size(), 4u);
    EXPECT_NEAR(lns.x.front(), lns.x.back(), EPS);
    EXPECT_NEAR(lns.y.front(), lns.y.back(), EPS);
}

TEST(RectangleTests, BasicMethods) {
    Rectangle r{{1, 2}, 3, 5};
    EXPECT_NEAR(r.Area(), 15.0, EPS);
    EXPECT_NEAR(r.Height(), 7.0, EPS);
    ExpectPointEq(r.Center(), {2.5, 4.5});
    ExpectBoxEq(r.BoundBox(), {1, 2, 4, 7});

    auto v = r.Vertices();
    ExpectPointEq(v[0], {1, 2});
    ExpectPointEq(v[1], {4, 2});
    ExpectPointEq(v[2], {4, 7});
    ExpectPointEq(v[3], {1, 7});

    auto lns = r.Lines();
    ASSERT_EQ(lns.x.size(), 5u);
    ASSERT_EQ(lns.y.size(), 5u);
    EXPECT_NEAR(lns.x.front(), lns.x.back(), EPS);
    EXPECT_NEAR(lns.y.front(), lns.y.back(), EPS);
}

TEST(RegularPolygonTests, BasicMethods) {
    RegularPolygon p{{0, 0}, 10.0, 6};
    ExpectPointEq(p.Center(), {0, 0});
    EXPECT_NEAR(p.Height(), 10.0, EPS);
    ExpectBoxEq(p.BoundBox(), {-10, -10, 10, 10});

    auto verts = p.Vertices();
    ASSERT_EQ(verts.size(), 6u);
    ExpectPointEq(verts[0], {10, 0});

    auto lns = p.Lines();
    EXPECT_EQ(lns.x.size(), 7u);
    EXPECT_EQ(lns.y.size(), 7u);
    EXPECT_NEAR(lns.x.front(), lns.x.back(), EPS);
    EXPECT_NEAR(lns.y.front(), lns.y.back(), EPS);
}

TEST(CircleTests, BasicMethods) {
    Circle c{{5, 5}, 3};
    ExpectBoxEq(c.BoundBox(), {2, 2, 8, 8});
    EXPECT_NEAR(c.Height(), 8.0, EPS);
    ExpectPointEq(c.Center(), {5, 5});

    auto verts = c.Vertices();
    EXPECT_EQ(verts.size(), 30u);
    ExpectPointEq(verts[0], {8, 5});

    auto lns = c.Lines();
    EXPECT_EQ(lns.x.size(), 101u);
    EXPECT_EQ(lns.y.size(), 101u);
    EXPECT_NEAR(lns.x.front(), lns.x.back(), EPS);
    EXPECT_NEAR(lns.y.front(), lns.y.back(), EPS);
}

TEST(PolygonTests, BasicMethods) {
    std::vector<Point2D> pts{{0, 0}, {2, 0}, {2, 1}, {0, 1}};
    Polygon poly{pts};
    EXPECT_NEAR(poly.Height(), 1.0, EPS);
    ExpectPointEq(poly.Center(), {1.0, 0.5});
    ExpectBoxEq(poly.BoundBox(), {0, 0, 2, 1});

    auto v = poly.Vertices();
    ASSERT_EQ(v.size(), pts.size());
    for (size_t i = 0; i < v.size(); ++i)
        ExpectPointEq(v[i], pts[i]);

    auto lns = poly.Lines();
    EXPECT_EQ(lns.x.size(), pts.size() + 1);
    EXPECT_EQ(lns.y.size(), pts.size() + 1);
    EXPECT_NEAR(lns.x.front(), lns.x.back(), EPS);
    EXPECT_NEAR(lns.y.front(), lns.y.back(), EPS);
}

namespace utils = geometry::utils;
namespace q = geometry::queries;

TEST(FindAllCollisions, EmptyAndSingle) {
    std::vector<Shape> s0{};
    std::vector<Shape> s1{Rectangle{{0, 0}, 2, 2}};

    auto c0 = utils::FindAllCollisions(s0);
    auto c1 = utils::FindAllCollisions(s1);

    EXPECT_TRUE(c0.empty());
    EXPECT_TRUE(c1.empty());
}

TEST(FindAllCollisions, SeveralPairsNoDuplicates) {
    Rectangle r1{{0, 0}, 10, 8};
    Rectangle r2{{1, 1}, 4, 4};
    Circle c1{{12, 4}, 3};
    Triangle t1{{12, 3}, {20, 3}, {12, 6}};

    Rectangle r3{{30, 30}, 5, 5};
    Circle c2{{-10, -10}, 2};

    std::vector<Shape> shapes{r1, r2, c1, t1, r3, c2};

    auto collisions = geometry::utils::FindAllCollisions(shapes);

    EXPECT_EQ(collisions.size(), 3u);

    for (auto &[a, b] : collisions) {
        EXPECT_TRUE(geometry::queries::BoundingBoxesOverlap(a, b));
    }

    auto overlaps = [](const Shape &x, const Shape &y) { return geometry::queries::BoundingBoxesOverlap(x, y); };
    bool has_r1_r2 = false, has_r1_c1 = false, has_c1_t1 = false;
    for (auto &[a, b] : collisions) {
        has_r1_r2 |= ((overlaps(a, r1) && overlaps(b, r2)) || (overlaps(a, r2) && overlaps(b, r1)));
        has_r1_c1 |= ((overlaps(a, r1) && overlaps(b, c1)) || (overlaps(a, c1) && overlaps(b, r1)));
        has_c1_t1 |= ((overlaps(a, c1) && overlaps(b, t1)) || (overlaps(a, t1) && overlaps(b, c1)));
    }
    EXPECT_TRUE(has_r1_r2);
    EXPECT_TRUE(has_r1_c1);
    EXPECT_TRUE(has_c1_t1);
}

TEST(FindHighestShape, Empty) {
    std::vector<Shape> s{};
    auto res = utils::FindHighestShape(s);
    EXPECT_FALSE(res.has_value());
}

TEST(FindHighestShape, PicksCorrectIndex) {
    Rectangle rect{{1, 2}, 3, 7};
    Circle circ{{0, 0}, 5};
    Triangle tri{{0, 0}, {10, 0}, {0, 30}};

    std::vector<Shape> shapes{rect, circ, tri};
    auto idx = utils::FindHighestShape(shapes);

    ASSERT_TRUE(idx.has_value());
    EXPECT_EQ(*idx, 2u);
    EXPECT_NEAR(q::GetHeight(shapes[*idx]), 30.0, EPS);
}

TEST(FindHighestShape, WorksWithManyShapes) {
    std::vector<Shape> shapes;
    shapes.emplace_back(Rectangle{{0, 0}, 4, 4});
    shapes.emplace_back(Circle{{0, 0}, 3});
    shapes.emplace_back(RegularPolygon{{0, 0}, 10, 6});
    shapes.emplace_back(Triangle{{0, 0}, {0, 50}, {5, 0}});
    shapes.emplace_back(Rectangle{{-5, -5}, 1, 2});

    auto idx = utils::FindHighestShape(shapes);
    ASSERT_TRUE(idx.has_value());
    EXPECT_EQ(*idx, 3u);
    EXPECT_NEAR(q::GetHeight(shapes[*idx]), 50.0, EPS);
}
