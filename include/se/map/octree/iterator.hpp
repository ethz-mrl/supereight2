/*
 * SPDX-FileCopyrightText: 2020-2024 Smart Robotics Lab, Imperial College London, Technical University of Munich
 * SPDX-FileCopyrightText: 2020-2021 Nils Funk
 * SPDX-FileCopyrightText: 2019-2024 Sotiris Papatheodorou
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef SE_ITERATOR_HPP
#define SE_ITERATOR_HPP

#include <se/map/octant/octant.hpp>
#include <stack>

namespace se {

/** \brief Iterates over all valid data in the octree at the last scale it
 * was updated at.
 * The iterator performs a depth-first traversal of the octree. To use it
 * just use the se::Octree::begin() and se::Octree::end() functions or a
 * range-based for loop:
 *
 * ``` cpp
 * for (auto& volume : octree) {
 *     // Do stuff with volume
 * }
 * ```
 *
 * \note Changes to the se::Octree while iterating will result in strange
 * behavior.
 */
template<typename DerivedT, typename OctreeType>
struct BaseIterator {
    typedef typename OctreeType::NodeType NodeType;

    BaseIterator& operator++();

    BaseIterator operator++(int);

    bool operator==(const BaseIterator& other) const;

    bool operator!=(const BaseIterator& other) const;

    OctantBase* operator*() const;

    /** Return whether \p octant_ptr and its subtree should be skipped entirely.
     *
     * This is the default policy, which skips nothing. An iterator that needs to prune
     * subtrees declares its own doIgnore(), which hides this one, see se::FrustumIterator.
     * The call is resolved at compile time and this default is folded away.
     */
    bool doIgnore(OctantBase* /* octant_ptr */)
    {
        return false;
    }

    // Iterator traits
    using difference_type = long;
    using value_type = OctantBase;
    using pointer = OctantBase*;
    using reference = OctantBase&;
    using iterator_category = std::forward_iterator_tag;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    protected:
    BaseIterator(OctreeType* const octree_ptr = nullptr);

    // Find the next Volume with valid data.
    void nextData();

    private:
    OctreeType* octree_ptr_ = nullptr;
    OctantBase* current_octant_ptr_ = nullptr;
    std::stack<OctantBase*> octant_stack_;
};



template<typename OctreeT>
struct OctreeIterator : public BaseIterator<OctreeIterator<OctreeT>, OctreeT> {
    OctreeIterator(OctreeT* const octree_ptr = nullptr) :
            BaseIterator<OctreeIterator<OctreeT>, OctreeT>(octree_ptr)
    {
        this->nextData();
    }

    bool isNext(OctantBase* /* octant_ptr */)
    {
        return true;
    }
};



template<typename OctreeT>
struct NodesIterator : public BaseIterator<NodesIterator<OctreeT>, OctreeT> {
    NodesIterator(OctreeT* const octree_ptr = nullptr) :
            BaseIterator<NodesIterator<OctreeT>, OctreeT>(octree_ptr)
    {
        this->nextData();
    }

    bool isNext(OctantBase* octant_ptr)
    {
        return !octant_ptr->is_block;
    }
};



template<typename OctreeT>
struct BlocksIterator : public BaseIterator<BlocksIterator<OctreeT>, OctreeT> {
    BlocksIterator(OctreeT* const octree_ptr = nullptr) :
            BaseIterator<BlocksIterator<OctreeT>, OctreeT>(octree_ptr)
    {
        this->nextData();
    }

    bool isNext(OctantBase* octant_ptr)
    {
        return octant_ptr->is_block;
    }
};



template<typename OctreeT>
struct LeavesIterator : public BaseIterator<LeavesIterator<OctreeT>, OctreeT> {
    LeavesIterator(OctreeT* const octree_ptr = nullptr) :
            BaseIterator<LeavesIterator<OctreeT>, OctreeT>(octree_ptr)
    {
        this->nextData();
    }

    bool isNext(OctantBase* octant_ptr)
    {
        return octant_ptr->isLeaf();
    }
};



template<typename OctreeT>
struct UpdateIterator : public BaseIterator<UpdateIterator<OctreeT>, OctreeT> {
    UpdateIterator(OctreeT* const octree_ptr = nullptr, const timestamp_t time_stamp = 0) :
            BaseIterator<UpdateIterator<OctreeT>, OctreeT>(octree_ptr), time_stamp_(time_stamp)
    {
        this->nextData();
    }

    bool isNext(OctantBase* octant_ptr)
    {
        return octant_ptr->timestamp >= time_stamp_;
    }

    bool doIgnore(OctantBase* octant_ptr)
    {
        return octant_ptr->timestamp < time_stamp_;
    }

    const timestamp_t time_stamp_;
};


template<typename MapT, typename SensorT>
struct FrustumIterator
        : public BaseIterator<FrustumIterator<MapT, SensorT>, typename MapT::OctreeType> {
    FrustumIterator() : BaseIterator<FrustumIterator<MapT, SensorT>, typename MapT::OctreeType>()
    {
    }

    FrustumIterator(MapT& map, const SensorT& sensor, const Eigen::Isometry3f& T_SM) :
            BaseIterator<FrustumIterator<MapT, SensorT>, typename MapT::OctreeType>(
                &map.getOctree()),
            map_ptr_(&map),
            sensor_ptr_(&sensor),
            T_SM_(T_SM)
    {
        this->nextData();
    }

    bool isNext(OctantBase* octant_ptr)
    {
        return octant_ptr->is_block;
    }

    bool doIgnore(OctantBase* octant_ptr)
    {
        Eigen::Vector3f octant_centre_point_M;
        map_ptr_->voxelToPoint(octant_ptr->coord, octant_ptr->size, octant_centre_point_M);
        // Convert it to the sensor frame.
        const Eigen::Vector3f octant_centre_point_S = T_SM_ * octant_centre_point_M;

        float octant_radius = std::sqrt(3.0f) / 2.0f * map_ptr_->getRes() * octant_ptr->size;
        bool do_ignore = !sensor_ptr_->sphereInFrustum(octant_centre_point_S, octant_radius);
        return do_ignore;
    }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    protected:
    MapT* map_ptr_;
    const SensorT* sensor_ptr_;
    const Eigen::Isometry3f T_SM_; // TODO: Needs to be ref?
};


} // namespace se

#include "impl/iterator_impl.hpp"

#endif // SE_ITERATOR_HPP
