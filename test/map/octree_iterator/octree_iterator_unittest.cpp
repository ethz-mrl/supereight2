/*
 * SPDX-FileCopyrightText: 2026 Smart Robotics Lab, Imperial College London, Technical University of Munich
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <algorithm>
#include <gtest/gtest.h>
#include <queue>
#include <se/map/octree/allocator.hpp>
#include <se/map/octree/iterator.hpp>
#include <se/map/octree/octree.hpp>
#include <vector>

typedef se::Octree<se::Data<se::Field::TSDF, se::Colour::Off, se::Id::Off>, se::Res::Single, 8>
    OctreeType;
typedef OctreeType::NodeType NodeType;

/** Build an octree with a predictable, non-trivial structure: a sparse set of blocks so that
 * nodes have varying numbers of children and the traversals have something to disagree about.
 */
static std::unique_ptr<OctreeType> make_octree()
{
    auto octree = std::make_unique<OctreeType>(64);
    for (int x = 0; x < 32; x += 8) {
        for (int y = 0; y < 32; y += 8) {
            for (int z = 0; z < 32; z += 8) {
                // Leave a hole so the tree is not perfectly balanced.
                if (x == 8 && y == 8) {
                    continue;
                }
                se::allocator::block(Eigen::Vector3i(x, y, z), *octree, octree->getRoot());
            }
        }
    }
    return octree;
}

/** Reference traversals, written directly against the octant interface so that they are
 * independent of the iterator being tested.
 */
static void reference_pre_order(const se::OctantBase* octant_ptr,
                                std::vector<const se::OctantBase*>& out)
{
    if (!octant_ptr) {
        return;
    }
    out.push_back(octant_ptr);
    if (!octant_ptr->is_block) {
        for (int child_idx = 0; child_idx < 8; child_idx++) {
            reference_pre_order(static_cast<const NodeType*>(octant_ptr)->getChild(child_idx), out);
        }
    }
}

static void reference_post_order(const se::OctantBase* octant_ptr,
                                 std::vector<const se::OctantBase*>& out)
{
    if (!octant_ptr) {
        return;
    }
    if (!octant_ptr->is_block) {
        for (int child_idx = 0; child_idx < 8; child_idx++) {
            reference_post_order(static_cast<const NodeType*>(octant_ptr)->getChild(child_idx),
                                 out);
        }
    }
    out.push_back(octant_ptr);
}

static void reference_bsf(const se::OctantBase* root_ptr, std::vector<const se::OctantBase*>& out)
{
    if (!root_ptr) {
        return;
    }
    std::queue<const se::OctantBase*> frontier;
    frontier.push(root_ptr);
    while (!frontier.empty()) {
        const se::OctantBase* const octant_ptr = frontier.front();
        frontier.pop();
        out.push_back(octant_ptr);
        if (!octant_ptr->is_block) {
            for (int child_idx = 0; child_idx < 8; child_idx++) {
                const se::OctantBase* const child_ptr =
                    static_cast<const NodeType*>(octant_ptr)->getChild(child_idx);
                if (child_ptr) {
                    frontier.push(child_ptr);
                }
            }
        }
    }
}

template<typename IteratorT>
static std::vector<const se::OctantBase*> collect(IteratorT begin, IteratorT end)
{
    std::vector<const se::OctantBase*> visited;
    for (auto it = begin; it != end; ++it) {
        visited.push_back(*it);
    }
    return visited;
}



/** Each traversal must visit the octants in the order its name promises, not merely visit the
 * right set. Filling a sequence in visit order and then consuming it LIFO reverses all three,
 * which the set-equality check alone would not catch.
 */
TEST(OctreeIterator, preOrderMatchesReference)
{
    const auto octree = make_octree();
    std::vector<const se::OctantBase*> expected;
    reference_pre_order(octree->getRoot(), expected);

    typedef se::OctreeIterator<OctreeType, se::Traversal::DepthFirstPreOrder> Iter;
    const auto visited = collect(Iter(octree.get()), Iter());

    ASSERT_FALSE(expected.empty());
    EXPECT_EQ(expected, visited);
    // The root is visited before any of its descendants.
    EXPECT_EQ(octree->getRoot(), visited.front());
}

TEST(OctreeIterator, postOrderMatchesReference)
{
    const auto octree = make_octree();
    std::vector<const se::OctantBase*> expected;
    reference_post_order(octree->getRoot(), expected);

    typedef se::OctreeIterator<OctreeType, se::Traversal::DepthFirstPostOrder> Iter;
    const auto visited = collect(Iter(octree.get()), Iter());

    ASSERT_FALSE(expected.empty());
    EXPECT_EQ(expected, visited);
    // The root is visited only after all of its descendants.
    EXPECT_EQ(octree->getRoot(), visited.back());
}

TEST(OctreeIterator, bsfMatchesReference)
{
    const auto octree = make_octree();
    std::vector<const se::OctantBase*> expected;
    reference_bsf(octree->getRoot(), expected);

    typedef se::OctreeIterator<OctreeType, se::Traversal::BreadthFirst> Iter;
    const auto visited = collect(Iter(octree.get()), Iter());

    ASSERT_FALSE(expected.empty());
    EXPECT_EQ(expected, visited);
    EXPECT_EQ(octree->getRoot(), visited.front());
    // Breadth-first never visits a child before its parent.
    for (size_t i = 0; i < visited.size(); i++) {
        const se::OctantBase* const parent_ptr = visited[i]->parent();
        if (parent_ptr) {
            const auto parent_it = std::find(visited.begin(), visited.end(), parent_ptr);
            ASSERT_NE(visited.end(), parent_it);
            EXPECT_LT(static_cast<size_t>(parent_it - visited.begin()), i);
        }
    }
}

/** Whatever the order, every traversal must visit every octant exactly once. */
TEST(OctreeIterator, allTraversalsVisitTheSameSetExactlyOnce)
{
    const auto octree = make_octree();
    std::vector<const se::OctantBase*> expected;
    reference_pre_order(octree->getRoot(), expected);
    std::sort(expected.begin(), expected.end());

    auto sorted_visit = [](std::vector<const se::OctantBase*> v) {
        std::sort(v.begin(), v.end());
        return v;
    };

    typedef se::OctreeIterator<OctreeType, se::Traversal::DepthFirstPreOrder> PreIter;
    typedef se::OctreeIterator<OctreeType, se::Traversal::DepthFirstPostOrder> PostIter;
    typedef se::OctreeIterator<OctreeType, se::Traversal::BreadthFirst> BsfIter;

    const auto pre = sorted_visit(collect(PreIter(octree.get()), PreIter()));
    const auto post = sorted_visit(collect(PostIter(octree.get()), PostIter()));
    const auto bsf = sorted_visit(collect(BsfIter(octree.get()), BsfIter()));

    EXPECT_EQ(expected, pre);
    EXPECT_EQ(expected, post);
    EXPECT_EQ(expected, bsf);
    // Sorted and unique: no octant was visited twice.
    EXPECT_EQ(std::unique(expected.begin(), expected.end()), expected.end());
}

/** The filtering iterators must select the right octants under every traversal order. */
TEST(OctreeIterator, filteringIteratorsAgreeWithTheirPredicate)
{
    const auto octree = make_octree();
    std::vector<const se::OctantBase*> all;
    reference_pre_order(octree->getRoot(), all);

    size_t expected_nodes = 0, expected_blocks = 0, expected_leaves = 0;
    for (const se::OctantBase* const octant_ptr : all) {
        expected_nodes += !octant_ptr->is_block;
        expected_blocks += octant_ptr->is_block;
        expected_leaves += octant_ptr->isLeaf();
    }
    ASSERT_GT(expected_nodes, 0u);
    ASSERT_GT(expected_blocks, 0u);

    const auto nodes =
        collect(se::NodesIterator<OctreeType>(octree.get()), se::NodesIterator<OctreeType>());
    const auto blocks =
        collect(se::BlocksIterator<OctreeType>(octree.get()), se::BlocksIterator<OctreeType>());
    const auto leaves =
        collect(se::LeavesIterator<OctreeType>(octree.get()), se::LeavesIterator<OctreeType>());

    EXPECT_EQ(expected_nodes, nodes.size());
    EXPECT_EQ(expected_blocks, blocks.size());
    EXPECT_EQ(expected_leaves, leaves.size());
    for (const se::OctantBase* const octant_ptr : nodes) {
        EXPECT_FALSE(octant_ptr->is_block);
    }
    for (const se::OctantBase* const octant_ptr : blocks) {
        EXPECT_TRUE(octant_ptr->is_block);
    }
    for (const se::OctantBase* const octant_ptr : leaves) {
        EXPECT_TRUE(octant_ptr->isLeaf());
    }
}

/** The traversal order must be selectable independently of the filter. */
TEST(OctreeIterator, blocksIteratorHonoursTheTraversalOrder)
{
    const auto octree = make_octree();
    std::vector<const se::OctantBase*> pre_order;
    reference_pre_order(octree->getRoot(), pre_order);
    std::vector<const se::OctantBase*> expected_blocks;
    for (const se::OctantBase* const octant_ptr : pre_order) {
        if (octant_ptr->is_block) {
            expected_blocks.push_back(octant_ptr);
        }
    }

    typedef se::BlocksIterator<OctreeType, se::Traversal::DepthFirstPreOrder> PreIter;
    typedef se::BlocksIterator<OctreeType, se::Traversal::BreadthFirst> BsfIter;
    const auto pre = collect(PreIter(octree.get()), PreIter());
    const auto bsf = collect(BsfIter(octree.get()), BsfIter());

    EXPECT_EQ(expected_blocks, pre);
    // Same blocks, but BSF must not produce them in pre-order sequence.
    auto sorted = [](std::vector<const se::OctantBase*> v) {
        std::sort(v.begin(), v.end());
        return v;
    };
    EXPECT_EQ(sorted(pre), sorted(bsf));
}

/** An empty octree yields an empty range, and the end iterator compares equal to itself. */
TEST(OctreeIterator, defaultConstructedIteratorIsTheEnd)
{
    typedef se::OctreeIterator<OctreeType> Iter;
    EXPECT_TRUE(Iter() == Iter());
    EXPECT_FALSE(Iter() != Iter());

    const auto octree = make_octree();
    Iter it(octree.get());
    EXPECT_TRUE(it != Iter());
    size_t steps = 0;
    while (it != Iter()) {
        ++it;
        steps++;
    }
    EXPECT_GT(steps, 0u);
    EXPECT_TRUE(it == Iter());
}

/** Pre- and post-increment must agree on the sequence, and post-increment must return the
 * position before the step while leaving the derived iterator's own state intact.
 */
TEST(OctreeIterator, incrementSemantics)
{
    const auto octree = make_octree();
    typedef se::BlocksIterator<OctreeType> Iter;

    static_assert(std::is_same<decltype(++std::declval<Iter&>()), Iter&>::value,
                  "pre-increment must return the derived iterator by reference");
    static_assert(std::is_same<decltype(std::declval<Iter&>()++), Iter>::value,
                  "post-increment must return the derived iterator by value");

    const auto reference = collect(Iter(octree.get()), Iter());
    ASSERT_GT(reference.size(), 2u);

    // Walking with post-increment visits the same sequence.
    std::vector<const se::OctantBase*> visited;
    for (Iter it(octree.get()); it != Iter();) {
        const Iter previous = it++;
        visited.push_back(*previous);
    }
    EXPECT_EQ(reference, visited);

    // The copy returned by post-increment is a complete iterator: advancing it must continue
    // the same traversal rather than reading sliced-away derived state.
    Iter it(octree.get());
    ++it;
    const Iter saved = it++;
    std::vector<const se::OctantBase*> from_saved;
    for (Iter copy = saved; copy != Iter(); ++copy) {
        from_saved.push_back(*copy);
    }
    EXPECT_EQ(std::vector<const se::OctantBase*>(reference.begin() + 1, reference.end()),
              from_saved);
}

/** UpdateIterator carries its own state, so it also exercises that derived members survive
 * being copied by post-increment.
 */
TEST(OctreeIterator, updateIteratorSelectsByTimestamp)
{
    const auto octree = make_octree();
    typedef se::BlocksIterator<OctreeType> BlockIter;
    typedef se::UpdateIterator<OctreeType> UpdateIter;

    // Stamp every other block.
    size_t stamped = 0, i = 0;
    for (auto it = BlockIter(octree.get()); it != BlockIter(); ++it, ++i) {
        if (i % 2 == 0) {
            (*it)->timestamp = 10;
            stamped++;
        }
    }
    ASSERT_GT(stamped, 1u);

    const auto by_pre_increment = collect(UpdateIter(octree.get(), 5), UpdateIter());
    for (const se::OctantBase* const octant_ptr : by_pre_increment) {
        EXPECT_GE(octant_ptr->timestamp, 5);
    }

    // Hand the walk over to a post-increment copy part way through; time_stamp_ must survive.
    std::vector<const se::OctantBase*> by_post_increment;
    UpdateIter it(octree.get(), 5);
    for (int k = 0; k < 2 && it != UpdateIter(); k++) {
        by_post_increment.push_back(*it);
        ++it;
    }
    for (UpdateIter copy = it; copy != UpdateIter(); ++copy) {
        by_post_increment.push_back(*copy);
    }
    EXPECT_EQ(by_pre_increment, by_post_increment);
}
