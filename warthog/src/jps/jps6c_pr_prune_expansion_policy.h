#ifndef WARTHOG_JPS6C_PR_PRUNE_EXPANSION_POLICY_H
#define WARTHOG_JPS6C_PR_PRUNE_EXPANSION_POLICY_H

// jps6c_pr_prune_expansion_policy.h
//
// This expansion policy reduces the branching factor
// of a node n during search by ignoring any neighbours which
// could be reached by an equivalent (or shorter) path that visits
// the parent of n but not n itself.
//
// An extension of this idea is to generate jump nodes located in the
// same direction as the remaining neighbours.
//
// This version operates on 6-connected voxelmaps.
//
// Theoretical details:
// [Harabor D. and Grastien A., 2011, Online Node Pruning for Pathfinding
// On Grid Maps, AAAI]
// [Nobes T. et. al., 2022, JPS in 3D, SoCS]
//
// @author: dharabor, tnobes
// @created: 10/04/2022

#include "expansion_policy.h"
#include "voxelmap.h"
#include "jps3D.h"
#include "online_jump_point_locator6c.h"
#include "problem_instance.h"
#include "search_node.h"
#include "unbounded_bounding_policy.h"
#include "constant_bounding_policy.h"
#include "adaptive_bounding_policy.h"
#include "timer.h"

#include "stdint.h"

namespace warthog
{

template< class B = warthog::unbounded_bounding_policy >
class jps6c_pr_prune_expansion_policy : public expansion_policy
{
	public:
		jps6c_pr_prune_expansion_policy(warthog::voxelmap* map, warthog::voxelmap* supp_map, B* bounding_policy)
			: expansion_policy(map->width()*map->height()*map->depth())
		{
            base_map_ = map;
			map_ = base_map_->clone();
			supp_map_ = supp_map;
            jpl_ = std::make_unique<warthog::online_jump_point_locator6c<B>>(*map_, bounding_policy);
			bounding_policy_ = bounding_policy;
			reset();
		}

        void
        restore_map()
        {
            map_ = base_map_->clone();
            jpl_ = std::make_unique<warthog::online_jump_point_locator6c<B>>(*map_, bounding_policy_);
            reset();
        }

		void
		expand(warthog::search_node* current, warthog::problem_instance* problem)
		{
			reset();
			warthog::timer jumptimer;
			uint32_t nodes_scanned = 0;

			// compute the direction of travel used to reach the current node.
			uint32_t goal_id = (uint32_t)problem->target_;
			uint32_t current_id = (uint32_t)current->get_id();
			uint32_t parent_id = (uint32_t)current->get_parent();
			warthog::jps3D::direction dir_c =
				this->compute_direction(parent_id, current_id);
			assert( dir_c == warthog::jps3D::NONE  ||
					dir_c == warthog::jps3D::NORTH || dir_c == warthog::jps3D::SOUTH ||
					dir_c == warthog::jps3D::EAST  || dir_c == warthog::jps3D::WEST ||
					dir_c == warthog::jps3D::UP    || dir_c == warthog::jps3D::DOWN);

			// get the tiles around the current node c
			boost::multiprecision::uint128_t c_tiles = 0;
			map_->get_neighbours(current_id, (uint8_t*)&c_tiles);

			// updates jumplimit for current expansion
			warthog::jl_tracker jlt;
			bounding_policy_->expansion_update(current_id, goal_id, jlt);

			// look for jump points in the direction of each natural
			// and forced neighbour
			uint32_t succ_dirs = warthog::jps3D::compute_successors_6c(dir_c, c_tiles);
			for(uint32_t i = 0; i < 26; i++)
			{
				warthog::jps3D::direction d = (warthog::jps3D::direction) (1 << i);
				if(succ_dirs & d)
				{
					// prune bends that are not supported 
                    // i.e. we allow bends within supported regions (straight scans means no bend yet)
                    if(dir_c == d || !supp_map_->get_label(current_id))
                    {
                        // prune bends that are too short
                        // i.e. bend violates min segment length
                        uint32_t seglen = get_current_seglen(current);
                        if(parent_id == warthog::GRID_ID_MAX || dir_c == d || seglen >= min_seglen_)
                        {
                            warthog::cost_t jumpcost;
                            uint32_t succ_id;

                            jumptimer.start();
                            jpl_->jump(d, current_id, goal_id, succ_id, jumpcost, jlt, nodes_scanned);
                            jumptime_ += jumptimer.elapsed_time_nano();
                            nodes_scanned_ += nodes_scanned;

                            if(succ_id != warthog::INF32)
                            {
                                warthog::search_node* jp_succ = this->generate(succ_id);
                                add_neighbour(jp_succ, jumpcost);
                            }
                        }
                        else {
                            // std::cout << "failed for seglen: " << seglen << ", parentID: " << parent_id << "\n";
                            nodes_pruned_seglen_++;
                            }
                    }
                    else { nodes_pruned_supp_++; }
				}
			}
		}

        uint32_t
        get_current_seglen(warthog::search_node* current)
        {
            uint32_t curr_g = (uint32_t)current->get_g();
            uint32_t seglen = curr_g;
            warthog::jps3D::direction prev_dir =
				    this->compute_direction((uint32_t)current->get_parent(), (uint32_t)current->get_id());
            // continue searching for segment start until we reach the start node
            while(current->get_parent() != warthog::SN_ID_MAX)
            {
                warthog::search_node* parent = generate(current->get_parent());
                warthog::jps3D::direction curr_dir =
				    this->compute_direction(parent->get_id(), current->get_id());
                // if curr_dir is NONE we are at the start node (segment ends here)
                if(curr_dir == warthog::jps3D::NONE) { seglen = curr_g - parent->get_g(); break; }
                // segment starts at the last bend (i.e., direction has changed)
                if(prev_dir != curr_dir) { seglen = curr_g - current->get_g(); break; }
                prev_dir = curr_dir;
                current = parent;
            }
            return seglen;
        }

        uint32_t
        get_state(warthog::sn_id_t nid)
        {
            return map_->to_unpadded_id((uint32_t)nid);
        }

		void
		print_node(warthog::search_node* n, std::ostream& out)
		{
			int32_t x, y, z;
            map_->to_unpadded_xyz((uint32_t)n->get_id(), (uint32_t&)x, (uint32_t&)y, (uint32_t&)z);
            out << "(" << x << ", " << y << ", " << z << ")...";
        }

		void
		print_node(uint32_t nodeid, std::ostream& out)
		{
			int32_t x, y, z;
            map_->to_unpadded_xyz(map_->to_padded_id(nodeid), (uint32_t&)x, (uint32_t&)y, (uint32_t&)z);
            out << "(" << x << ", " << y << ", " << z << ")...";
            out << map_->width();
        }

		warthog::search_node*
		generate_start_node(warthog::problem_instance* pi)
		{
			uint32_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
			if((uint32_t)pi->start_ >= max_id) { return 0; }
			uint32_t padded_id = map_->to_padded_id((uint32_t)pi->start_);
			if(map_->get_label(padded_id) == 0) { return 0; }
			return generate(padded_id);
		}

		warthog::search_node*
		generate_target_node(warthog::problem_instance* pi)
		{
			uint32_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
			if((uint32_t)pi->target_ >= max_id) { return 0; }
			uint32_t padded_id = map_->to_padded_id((uint32_t)pi->target_);
			if(map_->get_label(padded_id) == 0) { return 0; }
			return generate(padded_id);
		}

		uint32_t
		get_nodes_scanned() { return nodes_scanned_; }

		uint32_t
		get_nodes_pruned_supp() { return nodes_pruned_supp_; }

		uint32_t
		get_nodes_pruned_seglen() { return nodes_pruned_seglen_; }

        void
        set_min_seglen(uint32_t min_seglen) { min_seglen_ = min_seglen; }

		double
		get_jumptime() { return jumptime_; }

        // takes the bounding box of an obstacle (x, y, z, x2, y2, z2)
        // and returns the voxels corresponding to its walls
        void
        set_wall_voxels(bool free, bool update_base_map,
                uint32_t x, uint32_t y, uint32_t z,
                uint32_t x2, uint32_t y2, uint32_t z2)
        {
            uint32_t width, height, depth;
            width  = x2 - x;
            height = y2 - y;
            depth  = z2 - z;

            // fills in the wall voxels
            fill_in_wall(free, update_base_map, x, y, z, x+width, y+height, z);                // bottom face
            fill_in_wall(free, update_base_map, x, y, z, x+width, y, z+depth);                 // front face
            fill_in_wall(free, update_base_map, x, y, z, x, y+height, z+depth);                // left face
            fill_in_wall(free, update_base_map, x, y+height, z, x+width, y+height, z+depth);   // back face
            fill_in_wall(free, update_base_map, x+width, y, z, x+width, y+height, z+depth);    // right face
            fill_in_wall(free, update_base_map, x, y, z+depth, x+width, y+height, z+depth);    // top face
        }

        void
        fill_in_wall(bool free, bool update_base_map,
                uint32_t x1, uint32_t y1, uint32_t z1,
                uint32_t x2, uint32_t y2, uint32_t z2)
        {
            // swap coords so that the first is less than the second
            if(x1 > x2) { std::swap(x1, x2); }
            if(y1 > y2) { std::swap(y1, y2); }
            if(z1 > z2) { std::swap(z1, z2); }
            // determine which axis the wall is perpendicular to
            int axis = -1;
            if(x2 == x1)      { axis = 0; }
            else if(y2 == y1) { axis = 1; }
            else if(z2 == z1) { axis = 2; }
            assert((void("Invalid wall definition: one axis must be perpendicular"), axis != -1));
            // assume that boxes are bounded by map dimensions
            uint32_t x = x1, y = y1, z = z1;
            std::array<uint32_t, 3> coords = {x, y, z};
            std::array<uint32_t, 3> coords2 = {x2, y2, z2};
            // loop through the two axes on the wall & fill respective voxels
            while(coords[(axis + 1) % 3] <= coords2[(axis + 1) % 3])
            {
                while(coords[(axis + 2) % 3] <= coords2[(axis + 2) % 3])
                {
                    map_->set_label(map_->to_padded_id(coords[0], coords[1], coords[2]), free);
                    base_map_->set_label(base_map_->to_padded_id(coords[0], coords[1], coords[2]), free);
                    coords[(axis + 2) % 3]++;   // increment coord
                }
                coords[(axis + 2) % 3] = z1;    // reset for next line
                coords[(axis + 1) % 3]++;       // increment coord
            }
        }

        void
		fill(std::vector<warthog::sn_id_t> node_ids, bool free=false, bool update_base_map=false)
		{
            if(node_ids.size() == 0) { return; }
            // solution path is defined in terms of jumpnodes,
            // we must fill-in this path for missing node_ids
            std::vector<uint32_t> filled = fill_path(node_ids);
			// set the label of each node to 0 (blocked)
			for(uint32_t i = 0; i < filled.size(); i++)
			{
                // node ids from sol.path_ must be converted to padded id
				map_->set_label(map_->to_padded_id(filled[i]), free);
                if(update_base_map)
                {
                    base_map_->set_label(base_map_->to_padded_id(filled[i]), free);
                }
			}
		}

        std::vector<uint32_t>
        fill_path(std::vector<warthog::sn_id_t> node_ids)
        {
            std::vector<uint32_t> full_path = {(uint32_t)node_ids[0]};
            for(uint32_t i = 0; i < node_ids.size()-1; i++)
            {
                // convert current and next node_ids to x, y, z coords
                int32_t x1, y1, z1, x2, y2, z2;
                map_->to_unpadded_xyz_uid(node_ids[i], (uint32_t&)x1, (uint32_t&)y1, (uint32_t&)z1);
                map_->to_unpadded_xyz_uid(node_ids[i+1], (uint32_t&)x2, (uint32_t&)y2, (uint32_t&)z2);
                // fill in the path between the two nodes
                std::vector<std::array<int32_t, 3>> filled = fill_local(x1, y1, z1, x2, y2, z2);
                // // convert and add each coordinate to the full path as a node_id
                for(auto& node : filled)
                {
                    full_path.push_back(map_->to_unpadded_id(node[0], node[1], node[2]));
                }
            }
            return full_path;
        }

        std::vector<std::array<int32_t, 3>>
        fill_local(int32_t x, int32_t y, int32_t z,
                int32_t x2, int32_t y2, int32_t z2)
        {
            std::vector<std::array<int32_t, 3>> filled;
            uint32_t steps = std::max(std::abs(x2-x), std::max(std::abs(y2-y), std::abs(z2-z)));
            for(uint32_t i = 0; i < steps; i++)
            {
                if(x > x2) { x--; }
                else if(x < x2) { x++; }
                if(y > y2) { y--; }
                else if(y < y2) { y++; }
                if(z > z2) { z--; }
                else if(z < z2) { z++; }
                filled.push_back({x, y, z});
            }
            return filled;
        }

        void
        dilate3D(int dilation_radius)
        {
            map_->dilate3D(dilation_radius);
        }

        void
        dilate_nozzle(uint32_t id1, uint32_t id2, int dilation_radius, bool free)
        {
            // convert current and next node_ids to x, y, z coords
            bool update_base_map = false;
            uint32_t x1, y1, z1, x2, y2, z2;
            uint32_t front_x, front_y, front_z, back_x, back_y, back_z;
            map_->to_unpadded_xyz_uid(id1, x1, y1, z1);
            map_->to_unpadded_xyz_uid(id2, x2, y2, z2);
            // create a new bounding box around the nozzle
            front_x = std::max(std::min(x1, x2) - dilation_radius, 0U);
            front_y = std::max(std::min(y1, y2) - dilation_radius, 0U);
            front_z = std::max(std::min(z1, z2) - dilation_radius, 0U);
            back_x = std::min(std::max(x1, x2) + dilation_radius, map_->header_width());
            back_y = std::min(std::max(y1, y2) + dilation_radius, map_->header_height());
            back_z = std::min(std::max(z1, z2) + dilation_radius, map_->header_depth());
            set_wall_voxels(free, update_base_map, front_x, front_y, front_z, back_x, back_y, back_z);
        }

		void
		reset_search_metrics()
		{
			nodes_scanned_ = 0;
			nodes_pruned_supp_ = 0;
			jumptime_ = 0;
		}

		virtual inline size_t
		mem()
		{
			return expansion_policy::mem() +
				sizeof(*this) + map_->mem() + base_map_->mem() + jpl_->mem();
		}

	private:
		std::unique_ptr<warthog::voxelmap> map_;
		warthog::voxelmap* base_map_;
		warthog::voxelmap* supp_map_;
        std::unique_ptr<warthog::online_jump_point_locator6c<B>> jpl_;
		double jumptime_;
		uint32_t nodes_scanned_;
		uint32_t nodes_pruned_supp_;
		uint32_t nodes_pruned_seglen_;
		B* bounding_policy_;
        
        // minimum segment length for a bend
        uint32_t min_seglen_ = 0;

		// computes the direction of travel; from a node n1
		// to a node n2.
		inline warthog::jps3D::direction
		compute_direction(uint32_t n1_id, uint32_t n2_id)
		{
			if(n1_id == warthog::GRID_ID_MAX) { return warthog::jps3D::NONE; }

			int32_t x, y, z, x2, y2, z2;
			warthog::helpers::index_to_xyz(n1_id, map_->width(), map_->height(), x, y, z);
			warthog::helpers::index_to_xyz(n2_id, map_->width(), map_->height(), x2, y2, z2);
			warthog::jps3D::direction dir = warthog::jps3D::NONE;

			if(z2 == z)
			{
				if(y2 == y)
				{
					if(x2 > x)
					{
						dir = warthog::jps3D::EAST;
					}
					else
					{
						dir = warthog::jps3D::WEST;
					}
				}
				else if(y2 < y)
				{
					dir = warthog::jps3D::NORTH;
				}
				else // y2 > y
				{
					dir = warthog::jps3D::SOUTH;
				}
			}
			else if(z2 < z)
			{
				dir = warthog::jps3D::DOWN;
			}
			else // z2 > z
			{
				dir = warthog::jps3D::UP;
			}
			assert(dir != warthog::jps3D::NONE);
			return dir;
		}

};

}

#endif

