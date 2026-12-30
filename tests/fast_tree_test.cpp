// SPDX-License-Identifier: MIT
#include "ikd-Tree/ikd_Tree.h"
#include <array>
#include <cassert>
#include <cstdlib>
#include <memory>
#include <numeric>
#include <random>
#include <set>

namespace {
using Point = pcl::PointXYZINormal;
using Tree = KD_TREE<Point>;
using Points = Tree::PointVector;
using Node = Tree::KD_TREE_NODE;

Point point(float x, float y, float z, int id = 0)
{
    Point p{};
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = static_cast<float>(id);
    return p;
}

bool same(const Point &a, const Point &b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z && a.intensity == b.intensity;
}

void ordered(const Points &a, const Points &b)
{
    assert(a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), same));
}

void subtrees(const Node *a, const Node *b)
{
    assert(bool(a) == bool(b));
    if (!a)
        return;
    assert(same(a->point, b->point) && a->division_axis == b->division_axis);
    assert(a->TreeSize == b->TreeSize && a->invalid_point_num == b->invalid_point_num);
    assert(a->down_del_num == b->down_del_num && a->radius_sq == b->radius_sq);
    assert(a->point_deleted == b->point_deleted && a->tree_deleted == b->tree_deleted);
    assert(a->point_downsample_deleted == b->point_downsample_deleted);
    assert(a->tree_downsample_deleted == b->tree_downsample_deleted);
    assert(a->need_push_down_to_left.load() == b->need_push_down_to_left.load());
    assert(a->need_push_down_to_right.load() == b->need_push_down_to_right.load());
    for (int i = 0; i < 2; ++i)
    {
        assert(a->node_range_x[i] == b->node_range_x[i]);
        assert(a->node_range_y[i] == b->node_range_y[i]);
        assert(a->node_range_z[i] == b->node_range_z[i]);
    }
    subtrees(a->left_son_ptr, b->left_son_ptr);
    subtrees(a->right_son_ptr, b->right_son_ptr);
}

std::unique_ptr<Tree> make_tree(const char *mode)
{
    if (setenv("K3_RT_TREE", mode, 1))
        std::abort();
    return std::make_unique<Tree>(0.5f, 0.65f, 0.5f, false);
}

float squared(const Point &a, const Point &b)
{
    const float x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
    return x * x + y * y + z * z;
}

struct Regression
{
    std::unique_ptr<Tree> original = make_tree("0"), exact = make_tree("exact"), local = make_tree("1");
    const std::array<Tree *, 3> trees{original.get(), exact.get(), local.get()};
    Points expected;
    std::array<std::set<float>, 3> reported;
    std::mt19937 rng{123456};

    void query(const Point &q, float radius)
    {
        Points a, b, c;
        std::vector<float> da, db, dc, truth;
        original->Nearest_Search(q, 5, a, da, radius);
        exact->Nearest_Search(q, 5, b, db, radius);
        local->Nearest_Search(q, 5, c, dc, radius);
        ordered(a, b);
        assert(da == db);

        // Local rebalancing can choose another point at the same distance.
        for (const auto &p : expected)
            if (squared(q, p) <= radius * radius)
                truth.push_back(squared(q, p));
        const auto k = std::min<size_t>(5, truth.size());
        std::partial_sort(truth.begin(), truth.begin() + k, truth.end());
        truth.resize(k);
        assert(dc == truth && da == truth && c.size() == k);
        std::set<float> ids;
        for (size_t i = 0; i < k; ++i)
        {
            assert(squared(q, c[i]) == dc[i] && ids.insert(c[i].intensity).second);
            assert(std::any_of(expected.begin(), expected.end(), [&](const Point &p) { return same(p, c[i]); }));
        }
    }

    void check()
    {
        subtrees(original->Root_Node, exact->Root_Node);
        // Query before flattening so lazy deletion and stale child flags matter.
        for (float radius : {0.f, 1.f, 2.f, INFINITY})
            query(point(0, 0, 0), radius);
        for (int i = 0; i < 32; ++i)
        {
            const auto coord = [&] { return (int(rng() % 1536) - 768) / 128.f; };
            const float x = coord(), y = coord(), z = coord();
            query(point(x, y, z), i % 2 ? INFINITY : 1.f);
        }
        std::array<Points, 3> removed;
        const auto by_id = [](const Point &a, const Point &b) { return a.intensity < b.intensity; };
        std::sort(expected.begin(), expected.end(), by_id);
        for (size_t i = 0; i < trees.size(); ++i)
        {
            Tree &t = *trees[i];
            Points live;
            t.flatten(t.Root_Node, live, NOT_RECORD);
            std::sort(live.begin(), live.end(), by_id);
            ordered(expected, live);
            assert(t.validnum() == int(expected.size()));
            t.acquire_removed_points(removed[i]);
            for (const auto &p : removed[i])
            {
                assert(!std::binary_search(live.begin(), live.end(), p, by_id));
                assert(reported[i].insert(p.intensity).second);
            }
        }
        ordered(removed[0], removed[1]);
        subtrees(original->Root_Node, exact->Root_Node);
    }
};
} // namespace

int main()
{
    if (setenv("K3_TREE_LIMIT", "32", 1))
        return 1;
    {
        Regression ties;
        ties.expected = {point(1,0,0,1), point(-1,0,0,2), point(0,1,0,3),
                         point(0,-1,0,4), point(0,0,1,5), point(0,0,-1,6)};
        for (Tree *t : ties.trees)
            t->Build(ties.expected);
        ties.check();
    }

    Regression r;
    // Unique axis values avoid ambiguous point deletions. Binary fractions
    // keep squared distances exact across scalar and FMA-enabled builds.
    std::array<std::array<int, 1536>, 3> xyz;
    for (auto &axis : xyz)
    {
        std::iota(axis.begin(), axis.end(), -768);
        std::shuffle(axis.begin(), axis.end(), r.rng);
    }
    Points all;
    for (int i = 0; i < 1536; ++i)
        all.push_back(point(xyz[0][i]/128.f, xyz[1][i]/128.f, xyz[2][i]/128.f, i + 1));
    r.expected.assign(all.begin(), all.begin() + 1024);
    for (Tree *t : r.trees)
        t->Build(r.expected);
    r.check();

    Points deleted(all.begin(), all.begin() + 24);
    for (Tree *t : r.trees)
        t->Delete_Points(deleted);
    r.expected.erase(r.expected.begin(), r.expected.begin() + deleted.size());
    r.check();

    std::vector<BoxPointType> boxes{{{-32, -32, -32}, {3, 32, 32}}};
    const auto before = r.expected.size();
    r.expected.erase(std::remove_if(r.expected.begin(), r.expected.end(),
                     [](const Point &p) { return p.x < 3; }), r.expected.end());
    for (Tree *t : r.trees)
    {
        const int count = t->Delete_Point_Boxes(boxes);
        assert(count == int(before - r.expected.size()));
    }
    r.check();
    assert(!r.reported[0].empty() && r.local->size() > r.original->size());

    for (int start = 1024; start < 1536; start += 64)
    {
        Points batch(all.begin() + start, all.begin() + start + 64);
        for (Tree *t : r.trees)
            t->Add_Points(batch, false);
        r.expected.insert(r.expected.end(), batch.begin(), batch.end());
        r.check();
    }

    // Two passes through previously empty voxels. Each new point is strictly
    // closer to the center, so the winner is independent of traversal order.
    for (int pass = 0; pass < 2; ++pass)
    {
        Points batch;
        for (int i = 0; i < 64; ++i)
            batch.push_back(point(8.f + (i % 8)*.5f + (pass ? .25f : .0625f),
                                  8.25f + (i / 8)*.5f, 9.25f, 2000 + pass*64 + i));
        for (Tree *t : r.trees)
            t->Add_Points(batch, true);
        if (pass)
            r.expected.resize(r.expected.size() - batch.size());
        r.expected.insert(r.expected.end(), batch.begin(), batch.end());
        r.check();
        for (const auto &p : batch)
            r.query(p, 0.f);
    }
}
