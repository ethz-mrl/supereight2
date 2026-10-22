/*
 * SPDX-FileCopyrightText: 2020-2024 Smart Robotics Lab, Imperial College London, Technical University of Munich
 * SPDX-FileCopyrightText: 2020-2021 Nils Funk
 * SPDX-FileCopyrightText: 2019-2024 Sotiris Papatheodorou
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef SE_ITERATOR_IMPL_HPP
#define SE_ITERATOR_IMPL_HPP

namespace se {

template<typename DerivedT, typename OctreeT, Traversal TraversalT>
void BaseIterator<DerivedT, OctreeT, TraversalT>::preOrder(std::queue<OctantBase*>& octant_queue,
                                                           OctantBase* tree_root)
{
    if (tree_root == nullptr) {
        return;
    }

    octant_queue.push(tree_root);

    if (!tree_root->is_block) {
        // Node found, recurse into all children.
        for (int child_idx = 0; child_idx < 8; child_idx++) {
            auto* const child_ptr = static_cast<NodeType*>(tree_root)->getChild(child_idx);
            if (child_ptr) {
                preOrder(octant_queue, child_ptr);
            }
        }
    }
}

template<typename DerivedT, typename OctreeT, Traversal TraversalT>
void BaseIterator<DerivedT, OctreeT, TraversalT>::postOrder(std::queue<OctantBase*>& octant_queue,
                                                            OctantBase* tree_root)
{
    if (tree_root == nullptr) {
        return;
    }

    if (!tree_root->is_block) {
        // Node found, recurse into all children.
        for (int child_idx = 0; child_idx < 8; child_idx++) {
            auto* const child_ptr = static_cast<NodeType*>(tree_root)->getChild(child_idx);
            if (child_ptr) {
                postOrder(octant_queue, child_ptr);
            }
        }
    }

    octant_queue.push(tree_root);
}

template<typename DerivedT, typename OctreeT, Traversal TraversalT>
void BaseIterator<DerivedT, OctreeT, TraversalT>::bsf(std::queue<OctantBase*>& octant_queue,
                                                      OctantBase* tree_root)
{
    if (tree_root == nullptr) {
        return;
    }

    std::queue<OctantBase*> helper_queue;
    helper_queue.push(tree_root);

    while (helper_queue.size() != 0) {
        OctantBase* const element = helper_queue.front();
        helper_queue.pop();
        octant_queue.push(element);

        if (!element->is_block) {
            // Node found, recurse into all children.
            for (int child_idx = 0; child_idx < 8; child_idx++) {
                auto* const child_ptr = static_cast<NodeType*>(element)->getChild(child_idx);
                if (child_ptr) {
                    helper_queue.push(child_ptr);
                }
            }
        }
    }
}

template<typename DerivedT, typename OctreeT, Traversal TraversalT>
BaseIterator<DerivedT, OctreeT, TraversalT>::BaseIterator(OctreeT* const octree_ptr) :
        octree_ptr_(octree_ptr)
{
    if (octree_ptr_) {
        assert(octree_ptr_->getRoot());

        if constexpr (TraversalT == Traversal::DepthFirstPreOrder) {
            preOrder(octant_queue_, octree_ptr_->getRoot());
        }

        if constexpr (TraversalT == Traversal::DepthFirstPostOrder) {
            postOrder(octant_queue_, octree_ptr_->getRoot());
        }

        if constexpr (TraversalT == Traversal::BreadthFirst) {
            bsf(octant_queue_, octree_ptr_->getRoot());
        }
    }
}



template<typename DerivedT, typename OctreeT, Traversal TraversalT>
DerivedT& BaseIterator<DerivedT, OctreeT, TraversalT>::operator++()
{
    nextData();
    return static_cast<DerivedT&>(*this);
}



template<typename DerivedT, typename OctreeT, Traversal TraversalT>
DerivedT BaseIterator<DerivedT, OctreeT, TraversalT>::operator++(int)
{
    DerivedT previous_state(static_cast<DerivedT&>(*this));
    nextData();
    return previous_state;
}



template<typename DerivedT, typename OctreeT, Traversal TraversalT>
bool BaseIterator<DerivedT, OctreeT, TraversalT>::operator==(const BaseIterator& other) const
{
    // The volume_ is obtained from the current place in the octree so checking
    // it would be redundant.
    return (octant_queue_ == other.octant_queue_
            && current_octant_ptr_ == other.current_octant_ptr_);
}



template<typename DerivedT, typename OctreeT, Traversal TraversalT>
bool BaseIterator<DerivedT, OctreeT, TraversalT>::operator!=(const BaseIterator& other) const
{
    return !(*this == other);
}



template<typename DerivedT, typename OctreeT, Traversal TraversalT>
OctantBase* BaseIterator<DerivedT, OctreeT, TraversalT>::operator*() const
{
    return current_octant_ptr_;
}



template<typename DerivedT, typename OctreeT, Traversal TraversalT>
void BaseIterator<DerivedT, OctreeT, TraversalT>::nextData()
{
    current_octant_ptr_ = nullptr;

    if (octant_queue_.empty()) {
        return;
    }

    DerivedT* derived_iterator = static_cast<DerivedT*>(this);

    while (!octant_queue_.empty()) {
        OctantBase* const octant_ptr = octant_queue_.front();
        octant_queue_.pop();
        if (!derived_iterator->doIgnore(octant_ptr)) {
            if (derived_iterator->isNext(octant_ptr)) {
                current_octant_ptr_ = octant_ptr;
                return;
            }
        }
    }
}

} // namespace se

#endif // SE_ITERATOR_IMPL_HPP
