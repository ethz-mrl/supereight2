/*
 * SPDX-FileCopyrightText: 2020-2022 Smart Robotics Lab, Imperial College London, Technical University of Munich
 * SPDX-FileCopyrightText: 2022-2024 Simon Boche
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef SE_RAY_INTEGRATOR_IMPL_HPP
#define SE_RAY_INTEGRATOR_IMPL_HPP

#define PRINT_TIMING 0

namespace se {

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
              SensorT>::RayIntegrator(MapType& map,
                                      const RayMeasurement<SensorT>& ray_measurement,
                                      const timestamp_t timestamp,
                                      std::unordered_set<const OctantBase*>* const
                                          updated_octants) :
        map_(map),
        octree_(map.getOctree()),
        octree_size_(static_cast<unsigned int>(octree_.getSize())),
        node_set_(octree_.getBlockDepth()),
        config_(map),
        measurement_(&ray_measurement),
        last_visited_voxel_(Eigen::Vector3i::Constant(-1)),
        T_SW_(ray_measurement.T_WS.inverse()),
        map_res_(map.getRes()),
        free_space_scale_(map_.getDataConfig().field.fs_integr_scale),
        timestamp_(timestamp),
        ray_dist_(ray_measurement.ray_S.norm()),
        tau_(compute_tau(ray_dist_, config_.tau_min, config_.tau_max, map_.getDataConfig())),
        three_sigma_(compute_three_sigma(ray_dist_,
                                         config_.sigma_min,
                                         config_.sigma_max,
                                         map_.getDataConfig()))
{
    updated_octants_ = updated_octants;
    octree_.allocateChildren(static_cast<NodeType*>(octree_.getRoot()));
}

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
bool RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                   SensorT>::resetIntegrator(const RayMeasurement<SensorT>& ray_measurement,
                                             const timestamp_t timestamp,
                                             bool skip_ray)
{
    // Check if ray is expected to add new information. From the angle between sequential rays we compute the
    // distance between two measurements and check if that is smaller than the voxel / block at the
    // current integration scale
    const Eigen::Vector3f& ray = ray_measurement.ray_S;

    if (skip_ray) {
        if ((ray - measurement_->ray_S).norm() < sqrt(3.0f) * map_res_) {
            // Make sure that measurements can only be jumped in case of not too large deltas
            const float angle_to_prev_ray =
                std::acos(ray.normalized().dot(measurement_->ray_S.normalized()));
            const float dist_to_prev_update = std::sin(angle_to_prev_ray) * ray.norm();
            if (dist_to_prev_update < map_res_ * scale::to_size(computed_integration_scale_)) {
                return false;
            }
        }
    }

    measurement_ = &ray_measurement;
    T_SW_ = ray_measurement.T_WS.inverse();
    ray_dist_ = ray.norm();
    computed_integration_scale_ = 0;
    tau_ = compute_tau(ray_dist_, config_.tau_min, config_.tau_max, map_.getDataConfig());
    three_sigma_ =
        compute_three_sigma(ray_dist_, config_.sigma_min, config_.sigma_max, map_.getDataConfig());
    last_visited_voxel_ = Eigen::Vector3i::Constant(-1);
    cached_block_ptr_ = nullptr;
    timestamp_ = timestamp;
    return true;
}


template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
void RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                   SensorT>::operator()()
{
    /// (1) Check validity of measured value (sensor near plane)
    const SensorT& sensor = *(measurement_->sensor);
    if (ray_dist_ < sensor.near_plane) {
        return;
    }

    /// (2) Determine maximum update distance along the ray, cut to maximum of sensor range (far plane)
    const Eigen::Vector3f ray_dir_S = measurement_->ray_S.normalized();
    float max_update_dist = std::min(ray_dist_ + tau_, sensor.far_plane);
    float min_update_dist = sensor.near_plane;

    /// (3) Check if ray crosses map boundaries (Origin or measurement or both) are outside of the map
    const Eigen::Isometry3f& T_WS = measurement_->T_WS;
    const Eigen::Vector3f ray_origin_in_W = T_WS.translation();
    const Eigen::Vector3f ray_dir_in_W = T_WS.rotation() * ray_dir_S;
    const Eigen::Vector3f ray_end_in_W = T_WS * measurement_->ray_S;

    const bool origin_in_map = map_.contains(ray_origin_in_W);
    const bool measurement_in_map = map_.contains(ray_end_in_W);

    if (!origin_in_map || (origin_in_map && !measurement_in_map)) {
        // The ray is crossing a map boundary, determine crossing points
        se::VoxelBlockRayIterator<MapType> rayIterator(
            map_, ray_origin_in_W, ray_dir_in_W, sensor.near_plane, sensor.far_plane);
        const float tmax = rayIterator.tmax();
        const float tmin = rayIterator.tmin();
        if (tmax < tmin) {
            // No valid intersections of the map with map boundaries.
            return;
        }

        // tmax: Exit point of ray
        if (tmax == sensor.far_plane) {
            // Map boundary where ray exits is further than far plane
            max_update_dist = sensor.far_plane; // this should be already implicitly handled
        }
        else if (tmax < sensor.far_plane) {
            // Map boundary between near and far plane, restrict update distance to tmax
            max_update_dist = tmax;
        }

        // Handle Cases with origin outside of map -> tmin: entrance point
        if (!origin_in_map) {
            if (tmin > sensor.near_plane) {
                // Ray enteres cube at distance tmin
                min_update_dist = tmin;
            }
            else if (tmin == sensor.near_plane) {
                // Origin closer to map than near plane: "entry point" will be inside map
                min_update_dist = sensor.near_plane; // this should be already implicitly handled
            }
        }
    }

    //Now we bring the point to the first point where we can start integrating
    const float free_space_step = 0.5f * map_res_ * scale::to_size(free_space_scale_);
    float ray_dist = max_update_dist;
    Eigen::Vector3f r_i_S = ray_dist * ray_dir_S;
    while (!map_.contains(T_WS * r_i_S)) {
        // Outside Map, before we had a break, now we have to check when we are getting into the map
        ray_dist -= free_space_step;
        if (ray_dist <= min_update_dist) {
            // The ray never enters the map, there is nothing to integrate.
            return;
        }
        r_i_S = ray_dist * ray_dir_S;
    }



    /// (5) "Inverted" Ray-Casting. Starting from extended ray measurement towards the sensor
    se::RayState ray_state = se::RayState::Undefined;

    /*To reduce the number of computations that we have to do int pointToVoxel, we can directly update 
    r_i_W in voxel coords. We have r_i_W = T_WS * r_i_S and from world coordinates to voxel we have to do:
    r_i_W_voxel = T_MW * T_WS * r_i_S / resolution followed by a casting to int. 
    Then in each update we are doing r_i_S -= 0.5 * map_res * k * ray_dir_S
    Which means that each time we do r_i_W_voxel
    r_I_M_voxel = T_MW * T_WS * r_i_S / resolution - (T_MW * T_WS).C() * (iter * 0.5 * map_res * k * ray_dir_S) / resolution
    Where the only things that we will not know beforehand are the number of iterations we will have to do and k while the rest are constant
    We can precompute:
    step_voxel = (T_MW * T_WS).C() * 0.5 * map_res * ray_dir_S / resolution
    Since in step_voxel map_res and resolution are the same:
    step_voxel = (T_MW * T_WS).c() * 0.5 * ray_dir_S
    Afterwards, we just need to do
    voxel_coord = (r_i_M_voxel_orig - iter * k * step_voxel).cast<int>()
    this reduces the number of divisions we have to do, and the number of 4x4 matrix ops we need to do too

    */
    const Eigen::Isometry3f T_MS = map_.getTMW() * T_WS;
    Eigen::Vector3f r_i_M_voxel = (T_MS * r_i_S) / map_res_;
    // ray_dir_S is a direction, so only the rotation of T_MS may be applied to it.
    const Eigen::Vector3f step_M_voxel = (T_MS.linear() * ray_dir_S) * 0.5f;


    while (ray_dist > min_update_dist) {
        // Convert from sensor to Map World Frame
        const Eigen::Vector3i voxel_coord = r_i_M_voxel.cast<int>();
        if (voxel_coord == last_visited_voxel_) {
            // can jump to next sample
            int scale_size = scale::to_size(computed_integration_scale_);
            ray_dist -= 0.5 * map_res_ * scale_size;
            r_i_M_voxel -= step_M_voxel * scale_size;
            continue;
        }
        last_visited_voxel_ = voxel_coord;

        // Compute if in free space and once in free it will never be again in other state
        if (ray_state != se::RayState::FreeSpace) {
            ray_state = computeVariance(ray_dist);
        }

        if (!isInOctree(voxel_coord)) {
            // Outside the map, skip ahead until we are back inside it.
            ray_dist -= free_space_step;
            r_i_M_voxel -= step_M_voxel * scale::to_size(free_space_scale_);
            continue;
        }

        if ((*this)(ray_dist, voxel_coord, ray_state, octree_.getRoot())) {
            //Since both r_i_S and ray_dir_S are on the same vector, we can directly subtract them without doing vector ops
            int scale_size = scale::to_size(computed_integration_scale_);
            ray_dist -= 0.5 * map_res_ * scale_size;
            r_i_M_voxel -= step_M_voxel * scale_size;

            // Nothing else to do...
        }
        else {
            break; // We hit a free space Block / voxel that was already updated, continue
        }
    }
}

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
void RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                   SensorT>::propagateBlocksToCoarsestScale()
{
#pragma omp parallel for num_threads(3)
    for (size_t i = 0; i < updated_blocks_vector_.size(); i++) {
        se::ray_integrator::propagate_block_to_coarsest_scale<BlockType>(updated_blocks_vector_[i]);
    }
}

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
se::RayState RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                           SensorT>::computeVariance(const float ray_step_depth)
{
    // Assume worst case scenario -> no multiplication with proj_scale
    const float z_diff = (ray_step_depth - ray_dist_);

    if (z_diff < -three_sigma_) { // Guaranteed free Space
        return se::RayState::FreeSpace;
    }
    else if (z_diff < tau_ / 2.0) {
        return se::RayState::Transition;
    }
    else if (
        z_diff
        < tau_) { // within surface thickness => Occupied ToDo: remove distinction transition occupied
        return se::RayState::Occupied;
    }
    else { // Behind Surface
        return se::RayState::Undefined;
    }
}


template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
bool RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                   SensorT>::operator()(const float ray_sample_distance,
                                        const Eigen::Vector3i& voxel_coord,
                                        se::RayState rayState,
                                        se::OctantBase* octant_ptr)
{
    /// (1) Find the block containing voxel_coord. Consecutive samples along a ray usually fall in
    /// the same block, so try the cached one before descending the octree again.
    BlockType* block_ptr = cached_block_ptr_;

    if (!isInCachedBlock(voxel_coord)) {
        /// (1.a) Determine closest currently allocated octant
        se::OctantBase* finest_octant_ptr = se::fetcher::finest_octant<OctreeType>(
            voxel_coord, 0, octant_ptr); // up to scale 0 meaning down to finest resolution

        /// (1.b) Check if block level is already reached
        if (!finest_octant_ptr->is_block) {
            auto* node_ptr = static_cast<NodeType*>(finest_octant_ptr);
            if (rayState == se::RayState::FreeSpace && node_ptr->max_data.field.observed) {
                return false;
            }
            octree_.allocateChildren(node_ptr);
            return (*this)(ray_sample_distance, voxel_coord, rayState, finest_octant_ptr);
        }

        /// (1.c) Block level reached, cache it for the following samples. The block centre in the
        /// sensor frame only depends on the block and on T_SW_, both fixed while the cache is
        /// valid.
        block_ptr = static_cast<BlockType*>(finest_octant_ptr);
        Eigen::Vector3f block_centre_point_W;
        map_.voxelToPoint(block_ptr->coord, BlockType::size, block_centre_point_W);
        cached_block_ptr_ = block_ptr;
        cached_block_coord_ = block_ptr->coord;
        cached_block_centre_S_ = T_SW_ * block_centre_point_W;

        /// (1.d) Save block for later up-propagation (only save once). A cache hit is never the
        /// first visit to a block, so this only has to run on a miss.
        auto [it, inserted] = updated_blocks_set_.insert(finest_octant_ptr);
        if (inserted) {
            updated_blocks_vector_.push_back(finest_octant_ptr);
            if (updated_octants_) {
                updated_octants_->insert(finest_octant_ptr);
            }
        }
    }

    /// (2.a) Determine Integration Scale
    // The last integration scale
    const int last_scale = (block_ptr->min_scale == -1) ? 0 : block_ptr->current_scale;

    int computed_integration_scale;
    if (rayState == se::RayState::FreeSpace && block_ptr->min_scale != -1) {
        // The block has been already updated, do the free space update at its
        // current scale.
        computed_integration_scale = block_ptr->current_scale;
    }
    else {
        computed_integration_scale =
            measurement_->sensor->blockIntegrationScale(cached_block_centre_S_,
                                                        map_res_,
                                                        last_scale,
                                                        block_ptr->min_scale,
                                                        block_ptr->max_scale);
        if (rayState == se::RayState::FreeSpace) {
            // The block hasn't been updated before, update as free at a
            // scale no finer than free_space_scale_.
            computed_integration_scale = std::max(free_space_scale_, computed_integration_scale);
        }
    }

    /// (2.b) Update Block
    updateBlock(block_ptr,
                const_cast<Eigen::Vector3i&>(voxel_coord),
                computed_integration_scale,
                ray_sample_distance);
    computed_integration_scale_ = computed_integration_scale;

    return true;
}


template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
void RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                   SensorT>::updateBlock(se::OctantBase* octant_ptr,
                                         Eigen::Vector3i& voxel_coords,
                                         int desired_scale,
                                         float sample_dist)
{
    if (sample_dist < 1e-08)
        return;
    // Block (pointer) to be updated
    BlockType* block_ptr = static_cast<BlockType*>(octant_ptr);
    const Eigen::Vector3i block_coord = block_ptr->coord; /// < Coordinates of block to be updated

    // Set timestamp of the current block
    timestamp_t previous_time_stamp = block_ptr->timestamp;
    const bool is_already_integrated = (previous_time_stamp == timestamp_);
    if (!is_already_integrated) {
        block_ptr->timestamp = timestamp_;
    }


    // The last integration scale
    // -- Nothing integrated yet (-1) => set to desired_scale
    // -- otherwise current scale of block ptr
    const int last_scale = (block_ptr->min_scale == -1) ? desired_scale : block_ptr->current_scale;
    int integration_scale = last_scale;


    // Case 1: Nothing integrated yet:
    if (block_ptr->min_scale == -1) { // nothing inegrated yet
        // Make sure the block is allocated up to the integration scale
        block_ptr->allocateDownTo(integration_scale);
        block_ptr->init_data = DataType();
    }
    else if (desired_scale < last_scale) {
        se::ray_integrator::propagate_block_down_to_scale<BlockType>(block_ptr, desired_scale);

        // set new scale and min scale
        integration_scale = desired_scale;
    }
    else if (!is_already_integrated && (desired_scale > last_scale)) {
        se::ray_integrator::propagate_block_to_scale<BlockType>(block_ptr, desired_scale);
        integration_scale = desired_scale;
        block_ptr->deleteUpTo(integration_scale);
    }

    ///< Number of voxels per dimension that has to be updated at integration scale
    const unsigned int size_at_integration_scale_li = BlockType::size >> integration_scale;
    ///< Size of the block at integration scale
    const unsigned int size_at_integration_scale_sq = se::math::sq(size_at_integration_scale_li);
    ///< Squared size of the block at integration scale

    const Eigen::Vector3i diff = voxel_coords - block_coord;
    const Eigen::Vector3i offset_coords(diff.x() >> integration_scale,
                                        diff.y() >> integration_scale,
                                        diff.z() >> integration_scale);

    const int voxel_idx = offset_coords.x() + size_at_integration_scale_li * offset_coords.y()
        + size_at_integration_scale_sq * offset_coords.z();
    DataType* data_at_scale = block_ptr->dataAtScale(integration_scale);
    auto& voxel_data = data_at_scale[voxel_idx];
    float range_diff = sample_dist - ray_dist_;
    ray_integrator::update_voxel(
        voxel_data, range_diff, *measurement_, tau_, three_sigma_, map_.getDataConfig());
}


template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
void RayIntegrator<Map<Data<se::Field::Occupancy, ColB, IdB>, se::Res::Multi, BlockSize>,
                   SensorT>::propagateToRoot()
{
    // Retrieving Parent Nodes for all updated blocks
    for (const auto& octant_ptr : updated_blocks_vector_) {
        BlockType* block_ptr = static_cast<BlockType*>(octant_ptr);
        if (block_ptr->parent()) {
            node_set_[octree_.getBlockDepth() - 1].insert(block_ptr->parent());
        }
    }

    for (int d = octree_.getBlockDepth() - 1; d > 0; d--) // TODO: block depth - 1?
    {
        std::set<se::OctantBase*>::iterator it;
        for (it = node_set_[d].begin(); it != node_set_[d].end(); ++it) {
            se::OctantBase* octant_ptr = *it;
            if (octant_ptr->timestamp == timestamp_) {
                continue;
            }

            if (octant_ptr->parent()) {
                auto node_data = ray_integrator::propagate_to_parent_node<NodeType, BlockType>(
                    octant_ptr, timestamp_);
                node_set_[d - 1].insert(octant_ptr->parent());
                if (updated_octants_) {
                    updated_octants_->insert(octant_ptr);
                }

                // If all nodes free space, delete children and just leave coarser resolution
                if (node_data.field.observed
                    && get_field(node_data) <= 0.95 * MapType::DataType::FieldType::min_occupancy) {
                    auto* node_ptr = static_cast<NodeType*>(octant_ptr);
                    if (updated_octants_) {
                        for (int i = 0; i < 8; i++) {
                            OctantBase* const child_ptr = node_ptr->getChild(i);
                            if (child_ptr) {
                                updated_octants_->erase(child_ptr);
                            }
                        }
                    }
                    octree_.deleteChildren(node_ptr);
                }

            } // if parent
        } // nodes at depth d
    } // depth d

    ray_integrator::propagate_to_parent_node<NodeType, BlockType>(octree_.getRoot(), timestamp_);
}

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
RayIntegrator<Map<Data<se::Field::TSDF, ColB, IdB>, se::Res::Single, BlockSize>,
              SensorT>::RayIntegrator(MapType& map,
                                      const RayMeasurement<SensorT>& ray_measurement,
                                      const timestamp_t timestamp,
                                      std::unordered_set<const OctantBase*>* const
                                          updated_octants) :
        map_(map),
        octree_(map.getOctree()),
        node_set_(octree_.getBlockDepth()),
        updated_octants_(updated_octants),
        config_(map),
        measurement_(&ray_measurement),
        map_res_(map.getRes()),
        timestamp_(timestamp),
        ray_dist_(ray_measurement.ray_S.norm())
{
    octree_.allocateChildren(static_cast<NodeType*>(octree_.getRoot()));
}

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
bool RayIntegrator<Map<Data<se::Field::TSDF, ColB, IdB>, se::Res::Single, BlockSize>,
                   SensorT>::resetIntegrator(const RayMeasurement<SensorT>& ray_measurement,
                                             const timestamp_t timestamp)
{
    if (timestamp < timestamp_) {
        return false;
    }
    measurement_ = &ray_measurement;
    timestamp_ = timestamp;
    has_colour_ = ColB == Colour::On && measurement_->colour;
    has_id_ = IdB == Id::On && measurement_->id;
    return true;
}

template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
bool RayIntegrator<Map<Data<se::Field::TSDF, ColB, IdB>, se::Res::Single, BlockSize>,
                   SensorT>::operator()()
{
    Eigen::Vector3f ray_dir_W = measurement_->T_WS.linear() * measurement_->ray_S;
    const Eigen::Vector3f point_W = ray_dir_W + measurement_->T_WS.translation();
    ray_dir_W = ray_dir_W.normalized();
    ray_dir_S_ = measurement_->ray_S.normalized();

    // Transformation from the octree frame V (in voxels) to the sensor frame S (in meters).
    const Eigen::Affine3f T_SV = measurement_->T_WS.inverse() * map_.getTWM()
        * Eigen::Scaling(map_.getRes()) * Eigen::Translation3f(g_sample_offset);
    const float measurement_distance = measurement_->ray_S.norm();


    const float step_dist = map_.getRes() / 2.0f;
    const int num_steps = config_.truncation_boundary / step_dist;
    Eigen::Vector3i voxel_coord;
    std::vector<se::OctantBase*> block_ptrs;
    for (int i = -num_steps; i <= num_steps; i++) {
        const Eigen::Vector3f integration_point = point_W + i * step_dist * ray_dir_W;

        if (map_.template pointToVoxel<se::Safe::On>(integration_point, voxel_coord)) {
            se::OctantBase* octant_ptr =
                se::fetcher::block<OctreeType>(voxel_coord, octree_.getRoot());
            if (octant_ptr == nullptr) {
                se::key_t voxel_key;
                se::keyops::encode_key(voxel_coord, octree_.max_block_scale, voxel_key);
                octant_ptr = se::allocator::block(voxel_key, octree_, octree_.getRoot());
            }

            //Now, we do the actual data update
            updateBlock(octant_ptr, voxel_coord, T_SV, measurement_distance);
            block_ptrs.push_back(octant_ptr);
        }
    }

    propagator::propagateTimeStampToRoot(block_ptrs);
    return true;
}



template<se::Colour ColB, se::Id IdB, int BlockSize, typename SensorT>
bool RayIntegrator<Map<Data<se::Field::TSDF, ColB, IdB>, se::Res::Single, BlockSize>,
                   SensorT>::updateBlock(se::OctantBase* block_ptr,
                                         Eigen::Vector3i& voxel_coord,
                                         const Eigen::Affine3f T_SV,
                                         const float measurement_distance)
{
    assert(block_ptr);
    assert(block_ptr->is_block);
    auto& block = *static_cast<BlockType*>(block_ptr);
    block.timestamp = timestamp_;

    // Compute the coordinates of the voxel sample position in the sensor frame.
    const Eigen::Vector3f point_S = T_SV * voxel_coord.cast<float>();
    const float voxel_distance = ray_dir_S_.dot(point_S);

    if (voxel_distance > measurement_->sensor->far_plane
        || voxel_distance < measurement_->sensor->near_plane) {
        return false;
    }

    const field_t sdf_value = measurement_distance - voxel_distance;

    DataType& data = block.data(voxel_coord);
    const bool field_updated = data.field.update(
        sdf_value, config_.truncation_boundary, map_.getDataConfig().field.max_weight);

    if (updated_octants_ && field_updated) {
        updated_octants_->insert(block_ptr);
    }

    // Update the colour data if possible and only if the field was updated, that is
    // if we have corresponding depth information.
    if constexpr (ColB == Colour::On) {
        if (has_colour_ && field_updated) {
            data.colour.update(measurement_->colour.value(), map_.getDataConfig().field.max_weight);
        }
    }


    // Update the identifier data if possible and only if the field was updated, that
    // is if we have corresponding depth information.
    if constexpr (IdB == Id::On) {
        if (has_id_ && field_updated) {
            data.id.update(measurement_->id.value(), map_.getDataConfig().field.max_weight);
        }
    }
    return true;
}


} // namespace se

#endif //SE_RAY_INTEGRATOR_IMPL_HPP
