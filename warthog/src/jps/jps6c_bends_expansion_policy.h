#ifndef WARTHOG_JPS6C_BENDS_EXPANSION_POLICY_H
#define WARTHOG_JPS6C_BENDS_EXPANSION_POLICY_H

// jps6c_bends_expansion_policy.h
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
// This version works with a modified version of online JPS
// which skips intermediate jump points (i.e. those jps
// that do not have any forced neighbours)
//
// This version is intended for specialised search: we will continue search
// after finding the goal until we have exhausted all nodes in the open
// list with f-cost less than and equal to the goal. During search,
// we track EVERY parent node that reached the current node. This allows
// us to retrieve all canonical permutations of the path.
// This is useful for choosing paths that align better with secondary criteria
// such as minimising bends, having bends in certain areas, etc.
//
// Theoretical details:
// [Harabor D. and Grastien A., 2011, Online Node Pruning for Pathfinding
// On Grid Maps, AAAI]
// [Nobes T. et. al., 2022, JPS in 3D, SoCS]
//
// @author: dharabor, tnobes
// @created: 12/04/2024

#include "expansion_policy.h"
#include "voxelmap.h"
#include "jps3D.h"
#include "online_jump_point_locator6c_iprun.h"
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
class jps6c_bends_expansion_policy : public expansion_policy
{
	public:
		jps6c_bends_expansion_policy(warthog::voxelmap* map, B* bounding_policy)
			: expansion_policy(map->width()*map->height()*map->depth())
		{
			map_ = map;
			jpl_ = new warthog::online_jump_point_locator6c_iprun<B>(map, bounding_policy);
			bounding_policy_ = bounding_policy;
            jp_ids_.reserve(100);
            jp_costs_.reserve(100);
			reset();
		}

		~jps6c_bends_expansion_policy()
		{
			delete jpl_;
		}

		void
		expand(warthog::search_node* current, warthog::problem_instance* problem)
		{
			reset();
            jp_ids_.clear();
            jp_costs_.clear();
			warthog::timer jumptimer;
			uint32_t nodes_scanned = 0;

			uint32_t goal_id = (uint32_t)problem->target_;
			uint32_t current_id = (uint32_t)current->get_id();
            
            // get the tiles around the current node c
			boost::multiprecision::uint128_t c_tiles = 0;
			map_->get_neighbours(current_id, (uint8_t*)&c_tiles);

            // need to expand the current node in the direction of each parent
            int num_parents = current->get_num_parent_dirs();
            int num_dirs = 6; // number of 6-connected directions
            for(int i = 0; i <= num_dirs; i++) 
            {
                if(num_parents > 0 && i == num_dirs) { continue; } // skip last iteration (only necessary for start node)
                uint32_t parent_id = (uint32_t)current->get_parents()[i];
                if(num_parents > 0 && parent_id == warthog::GRID_ID_MAX) { continue; } // skip if no parent from curr direction

                warthog::jps3D::direction dir_c =
                    this->compute_direction(parent_id, current_id);
                assert( dir_c == warthog::jps3D::NONE  ||
                        dir_c == warthog::jps3D::NORTH || dir_c == warthog::jps3D::SOUTH ||
                        dir_c == warthog::jps3D::EAST  || dir_c == warthog::jps3D::WEST ||
                        dir_c == warthog::jps3D::UP    || dir_c == warthog::jps3D::DOWN);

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
                        jumptimer.start();
                        jpl_->jump(d, current_id, goal_id, jp_ids_, jp_costs_, jlt, nodes_scanned);
                        jumptime_ += jumptimer.elapsed_time_nano();
                        nodes_scanned_ += nodes_scanned;
                    }
                }
            }
            for(int j = 0; j < jp_ids_.size(); j++)
            {
                uint32_t jp_id = jp_ids_.at(j);
                warthog::cost_t jp_cost = jp_costs_.at(j);

                warthog::search_node* mynode = generate(jp_id);
                add_neighbour(mynode, jp_cost);
            }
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

		double
		get_jumptime() { return jumptime_; }

        
        // takes the bounding box of an obstacle (x, y, z, x2, y2, z2)
        // and returns the voxels corresponding to its walls
        void
        set_wall_voxels(bool free,
                uint32_t x, uint32_t y, uint32_t z,
                uint32_t x2, uint32_t y2, uint32_t z2)
        {
            uint32_t width, height, depth;
            width  = x2 - x;
            height = y2 - y;
            depth  = z2 - z;

            // fills in the wall voxels
            fill_in_wall(free, x, y, z, x+width, y+height, z);                // bottom face
            fill_in_wall(free, x, y, z, x+width, y, z+depth);                 // front face
            fill_in_wall(free, x, y, z, x, y+height, z+depth);                // left face
            fill_in_wall(free, x, y+height, z, x+width, y+height, z+depth);   // back face
            fill_in_wall(free, x+width, y, z, x+width, y+height, z+depth);    // right face
            fill_in_wall(free, x, y, z+depth, x+width, y+height, z+depth);    // top face
        }

        void
        fill_in_wall(bool free,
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
                    coords[(axis + 2) % 3]++;   // increment coord
                }
                coords[(axis + 2) % 3] = z1;    // reset for next line
                coords[(axis + 1) % 3]++;       // increment coord
            }
        }

        void
		fill(std::vector<warthog::sn_id_t> node_ids, bool free=false)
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
            // intermediate jump node pruning means that 
            // the path may have assumed bends at int jump points.
            // i.e., we must fill the higher priority moves first.
            // NB: we assume a move ordering Z > Y > X
            std::vector<std::array<int32_t, 3>> filled;
            uint32_t steps = std::max(std::abs(x2-x), std::max(std::abs(y2-y), std::abs(z2-z)));
            for(uint32_t i = 0; i < steps; i++)
            {
                // must take Z steps first
                if(z > z2) { z--; }
                else if(z < z2) { z++; }
                else
                {
                    // take Y steps next
                    if(y > y2) { y--; }
                    else if(y < y2) { y++; }
                    else
                    {
                        // take X steps last
                        if(x > x2) { x--; }
                        else if(x < x2) { x++; }
                    }
                }
                filled.push_back({x, y, z});
            }
            return filled;
        }

        uint32_t
        get_mapwidth()
        { return map_->width();}

        uint32_t
        get_mapheight()
        { return map_->height();}

        uint32_t
        get_mapdepth()
        { return map_->depth();}

		void
		reset_search_metrics()
		{
			nodes_scanned_ = 0;
			jumptime_ = 0;
		}

		virtual inline size_t
		mem()
		{
			return expansion_policy::mem() +
				sizeof(*this) + map_->mem() + jpl_->mem();
		}

	private:
		warthog::voxelmap* map_;
		warthog::online_jump_point_locator6c_iprun<B>* jpl_;
        std::vector<uint32_t> jp_ids_;
		std::vector<warthog::cost_t> jp_costs_;
		double jumptime_;
		uint32_t nodes_scanned_;
		B* bounding_policy_;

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

