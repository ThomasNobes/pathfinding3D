#ifndef WARTHOG_JPS26C_IIP_EXPANSION_POLICY_H
#define WARTHOG_JPS26C_IIP_EXPANSION_POLICY_H

// jps26c_iip_expansion_policy.h
//
// This expansion policy reduces the branching factor
// of a node n during search by ignoring any neighbours which
// could be reached by an equivalent (or shorter) path that visits
// the parent of n but not n itself.
//
// An extension of this idea is to generate jump nodes located in the
// same direction as the remaining neighbours.
//
// This version works with a modified version of online JPS
// which skips intermediate jump points (i.e. those jps
// that do not have any forced neighbours)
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
#include "online_jump_point_locator26c_iip.h"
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
class jps26c_iip_expansion_policy : public expansion_policy
{
	public:
		jps26c_iip_expansion_policy(warthog::voxelmap* map, B* bounding_policy)
			: expansion_policy(map->width()*map->height()*map->depth())
		{
			map_ = map;
			jpl_ = new warthog::online_jump_point_locator26c_iip<B>(map, bounding_policy);
			bounding_policy_ = bounding_policy;
			jp_ids_.reserve(100);
		}

		~jps26c_iip_expansion_policy()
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
			uint64_t nodes_scanned = 0;

			// compute the direction of travel used to reach the current node.
			sn_id_t goal_id = problem->target_;
			sn_id_t parent_id = current->get_parent();
			sn_id_t current_id = current->get_id();
			warthog::jps3D::direction dir_c =
				this->compute_direction(parent_id, current_id);

			// get the tiles around the current node c
			boost::multiprecision::uint128_t c_tiles = 0;
			map_->get_neighbours(current_id, (uint8_t*)&c_tiles);

			// updates jumplimit for current expansion
			warthog::jl_tracker jlt;
			bounding_policy_->expansion_update(current_id, goal_id, jlt);

			// look for jump points in the direction of each natural
			// and forced neighbour
			uint32_t succ_dirs = warthog::jps3D::compute_successors(dir_c, c_tiles);
			for(uint32_t i = 0; i < 26; i++)
			{
				warthog::jps3D::direction d = (warthog::jps3D::direction) (1 << i);
				if(succ_dirs & d)
				{
					jumptimer.start();
					jpl_->jump(d, current_id, goal_id, jp_ids_, jp_costs_, jlt, nodes_scanned);
					double elapsed_time = jumptimer.elapsed_time_sec();
					jumptime_ += elapsed_time;
                    if(parent_id == warthog::SN_ID_MAX) { start_jumptime_ += elapsed_time; }
					nodes_scanned_ += nodes_scanned;
				}
			}

			for(uint32_t i = 0; i < jp_ids_.size(); i++)
			{
				sn_id_t jp_id = jp_ids_.at(i);
				warthog::cost_t jp_cost = jp_costs_.at(i);

				warthog::search_node* mynode = generate(jp_id);
				add_neighbour(mynode, jp_cost);
                if(parent_id == warthog::SN_ID_MAX) { start_generated_++; }
			}
		}

        sn_id_t
        get_state(warthog::sn_id_t nid)
        {
            return map_->to_unpadded_id(nid);
        }

		void
		print_node(warthog::search_node* n, std::ostream& out)
		{
			int32_t x, y, z;
            map_->to_unpadded_xyz(n->get_id(), (uint32_t&)x, (uint32_t&)y, (uint32_t&)z);
            out << "(" << x << ", " << y << ", " << z << ")...";
        }

		warthog::search_node*
		generate_start_node(warthog::problem_instance* pi)
		{
			sn_id_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
			if((sn_id_t)pi->start_ >= max_id) { return 0; }
			sn_id_t padded_id = map_->to_padded_id((sn_id_t)pi->start_);
			if(map_->get_label(padded_id) == 0) { return 0; }
			return generate(padded_id);
		}

		warthog::search_node*
		generate_target_node(warthog::problem_instance* pi)
		{
			sn_id_t max_id = map_->header_width() * map_->header_height() * map_->header_depth();
			if((sn_id_t)pi->target_ >= max_id) { return 0; }
			sn_id_t padded_id = map_->to_padded_id((sn_id_t)pi->target_);
			if(map_->get_label(padded_id) == 0) { return 0; }
			return generate(padded_id);
		}

		uint64_t
		get_nodes_scanned() { return nodes_scanned_; }

		double
		get_jumptime() { return jumptime_; }

		double
		get_start_jumptime() { return start_jumptime_; }

		double
		get_start_generated() { return start_generated_; }

		void
		reset_search_metrics()
		{
			nodes_scanned_ = 0;
			jumptime_ = 0;
            start_jumptime_ = 0;
            start_generated_ = 0;
		}

		virtual inline size_t
		mem()
		{
			return expansion_policy::mem() +
				sizeof(*this) + map_->mem() + jpl_->mem();
		}

	private:
		warthog::voxelmap* map_;
		warthog::online_jump_point_locator26c_iip<B>* jpl_;
		std::vector<sn_id_t> jp_ids_;
		std::vector<warthog::cost_t> jp_costs_;
		double jumptime_;
		double start_jumptime_;
		uint64_t start_generated_;
		uint64_t nodes_scanned_;
		B* bounding_policy_;

		// computes the direction of travel; from a node n1
		// to a node n2.
		inline warthog::jps3D::direction
		compute_direction(sn_id_t n1_id, sn_id_t n2_id)
		{
			if(n1_id == warthog::SN_ID_MAX) { return warthog::jps3D::NONE; }

			int32_t x, y, z, x2, y2, z2;
			warthog::helpers::index_to_xyz(n1_id, map_->width(), map_->height(), x, y, z);
			warthog::helpers::index_to_xyz(n2_id, map_->width(), map_->height(), x2, y2, z2);
			warthog::jps3D::direction dir = warthog::jps3D::NONE;

			int32_t diffx = std::abs(x2 - x);
			int32_t diffy = std::abs(y2 - y);
			int32_t diffz = std::abs(z2 - z);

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
					if(x2 == x)
					{
						dir = warthog::jps3D::NORTH;
					}
					else if(x2 > x)
					{
						// additional checks for intermediate jumpnode pruning
						if(diffy > diffx)
						{
							dir = warthog::jps3D::NORTH;
						}
						else if(diffy < diffx)
						{
							dir = warthog::jps3D::EAST;
						}
						else // diffx == diffy
						{
							dir = warthog::jps3D::NORTHEAST;
						}
					}
					else // x2 < x
					{
						// additional check for intermediate jumpnode pruning
						if(diffy > diffx)
						{
							dir = warthog::jps3D::NORTH;
						}
						else if(diffy < diffx)
						{
							dir = warthog::jps3D::WEST;
						}
						else // diffx == diffy
						{
							dir = warthog::jps3D::NORTHWEST;
						}
					}
				}
				else // y2 > y
				{
					if(x2 == x)
					{
						dir = warthog::jps3D::SOUTH;
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffy > diffx)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else if(diffy < diffx)
						{
							dir = warthog::jps3D::WEST;
						}
						else // diffx == diffy
						{
							dir = warthog::jps3D::SOUTHWEST;
						}
					}
					else // x2 > x
					{
						// additional check for intermediate jumpnode pruning
						if(diffy > diffx)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else if(diffy < diffx)
						{
							dir = warthog::jps3D::EAST;
						}
						else // diffx == diffy
						{
							dir = warthog::jps3D::SOUTHEAST;
						}
					}
				}
			}
			else if(z2 < z)
			{
				if(y2 == y)
				{
					if(x2 > x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffx)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffz < diffx)
						{
							dir = warthog::jps3D::EAST;
						}
						else // diffz == diffx
						{
							dir = warthog::jps3D::DOWNEAST;
						}
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffx)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffz < diffx)
						{
							dir = warthog::jps3D::WEST;
						}
						else // diffz == diffx
						{
							dir = warthog::jps3D::DOWNWEST;
						}
					}
					else
					{
						dir = warthog::jps3D::DOWN;
					}
				}
				else if(y2 < y)
				{
					if(x2 == x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffz < diffy)
						{
							dir = warthog::jps3D::NORTH;
						}
						else // diffz == diffy
						{
							dir = warthog::jps3D::DOWNNORTH;
						}
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::NORTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::WEST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::DOWNWEST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::DOWNNORTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::NORTHWEST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::DOWNNORTHWEST;
						}
					}
					else // x2 > x
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::NORTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::EAST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::DOWNEAST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::DOWNNORTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::NORTHEAST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::DOWNNORTHEAST;
						}
					}
				}
				else // y2 > y
				{
					if(x2 == x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffz < diffy)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else // diffz == diffy
						{
							dir = warthog::jps3D::DOWNSOUTH;
						}
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::WEST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::DOWNWEST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::DOWNSOUTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::SOUTHWEST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::DOWNSOUTHWEST;
						}
					}
					else // x2 > x
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::DOWN;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::EAST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::DOWNEAST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::DOWNSOUTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::SOUTHEAST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::DOWNSOUTHEAST;
						}
					}
				}
			}
			else // z2 > z
			{
				if(y2 == y)
				{
					if(x2 > x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffx)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffz < diffx)
						{
							dir = warthog::jps3D::EAST;
						}
						else // diffz == diffx
						{
							dir = warthog::jps3D::UPEAST;
						}
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffx)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffz < diffx)
						{
							dir = warthog::jps3D::WEST;
						}
						else // diffz == diffx
						{
							dir = warthog::jps3D::UPWEST;
						}
					}
					else
					{
						dir = warthog::jps3D::UP;
					}
				}
				else if(y2 < y)
				{
					if(x2 == x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffz < diffy)
						{
							dir = warthog::jps3D::NORTH;
						}
						else // diffz == diffy
						{
							dir = warthog::jps3D::UPNORTH;
						}
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::NORTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::WEST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::UPWEST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::UPNORTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::NORTHWEST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::UPNORTHWEST;
						}
					}
					else // x2 > x
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::NORTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::EAST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::UPEAST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::UPNORTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::NORTHEAST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::UPNORTHEAST;
						}
					}
				}
				else // y2 > y
				{
					if(x2 == x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffz < diffy)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else // diffz == diffy
						{
							dir = warthog::jps3D::UPSOUTH;
						}
					}
					else if(x2 < x)
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::WEST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::UPWEST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::UPSOUTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::SOUTHWEST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::UPSOUTHWEST;
						}
					}
					else // x2 > x
					{
						// additional check for intermediate jumpnode pruning
						if(diffz > diffy && diffz > diffx)
						{
							dir = warthog::jps3D::UP;
						}
						else if(diffy > diffx && diffy > diffz)
						{
							dir = warthog::jps3D::SOUTH;
						}
						else if(diffx > diffy && diffx > diffz)
						{
							dir = warthog::jps3D::EAST;
						}
						else if(diffz > diffy && diffz == diffx)
						{
							dir = warthog::jps3D::UPEAST;
						}
						else if(diffz > diffx && diffz == diffy)
						{
							dir = warthog::jps3D::UPSOUTH;
						}
						else if(diffy > diffz && diffy == diffx)
						{
							dir = warthog::jps3D::SOUTHEAST;
						}
						else // difx = diffy = diffz
						{
							dir = warthog::jps3D::UPSOUTHEAST;
						}
					}
				}
			}
			assert(dir != warthog::jps3D::NONE);
			return dir;
		}
};

}

#endif

