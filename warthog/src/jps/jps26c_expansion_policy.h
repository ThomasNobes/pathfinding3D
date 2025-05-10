#ifndef WARTHOG_JPS26C_EXPANSION_POLICY_H
#define WARTHOG_JPS26C_EXPANSION_POLICY_H

// jps26c_expansion_policy.h
//
// This expansion policy reduces the branching factor
// of a node n during search by ignoring any neighbours which
// could be reached by an equivalent (or shorter) path that visits
// the parent of n but not n itself.
//
// An extension of this idea is to generate jump nodes located in the
// same direction as the remaining neighbours.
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
#include "online_jump_point_locator26c.h"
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
class jps26c_expansion_policy : public expansion_policy
{
	public:
		jps26c_expansion_policy(warthog::voxelmap* map, B* bounding_policy)
			: expansion_policy(map->width() * map->height() * map->depth())
		{
			map_ = map;
			jpl_ = new warthog::online_jump_point_locator26c<B>(map, bounding_policy);
			bounding_policy_ = bounding_policy;
			reset();
            reset_jp_tracking();
		}

		~jps26c_expansion_policy()
		{
			delete jpl_;
		}

		void
		expand(warthog::search_node* current, warthog::problem_instance* problem)
		{
			reset();
			warthog::timer jumptimer;
			uint64_t nodes_scanned = 0;

			// compute the direction of travel used to reach the current node.
			sn_id_t goal_id = problem->target_;
			sn_id_t parent_id = current->get_parent();
			warthog::search_node* prev_parent = generate(current->get_parent());
            sn_id_t prev_parent_id = warthog::INF64;
            if (prev_parent != nullptr) { prev_parent_id = prev_parent->get_parent();}
			sn_id_t current_id = current->get_id();
			warthog::jps3D::direction dir_c =
				this->compute_direction(parent_id, current_id);
			warthog::jps3D::direction prev_dir =
				this->compute_direction(prev_parent_id, parent_id);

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
					warthog::cost_t jumpcost;
					sn_id_t succ_id;

					jumptimer.start();
					jpl_->jump(d, current_id, goal_id, succ_id, jumpcost, jlt, nodes_scanned);
					jumptime_ += jumptimer.elapsed_time_nano();
					nodes_scanned_ += nodes_scanned;

                    if(succ_id != warthog::INF64)
                    {
                        if(prev_parent_id != warthog::INF64)
                        {
                            // If previous direction was a straight..
                            if(get_dirtype_from_dir(prev_dir) == warthog::dirtype::STRAIGHT)
                            {
                                if(get_dirtype_from_dir(d) == warthog::dirtype::STRAIGHT) { jp_straight++; } // straight jump point (forced)
                                else if(get_dirtype_from_dir(d) == warthog::dirtype::DIAG2D) { jp_diagonal2D++; } // 2D diagonal jump point (forced)
                                else if(get_dirtype_from_dir(d) == warthog::dirtype::DIAG3D) { jp_diagonal3D++; } // 3D diagonal jump point (forced)
                            }
                            // else if the previous direction was a 2D diagonal
                            else if(get_dirtype_from_dir(prev_dir) == warthog::dirtype::DIAG2D)
                            {
                                if(get_dirtype_from_dir(d) == warthog::dirtype::STRAIGHT) { jp_diagonal2D_S++; } // straight jump point (intermediate)
                                else if(get_dirtype_from_dir(d) == warthog::dirtype::DIAG2D) { jp_diagonal2D++; } // 2D diagonal jump point (forced)
                                else if(get_dirtype_from_dir(d) == warthog::dirtype::DIAG3D) { jp_diagonal3D++; } // 3D diagonal jump point (forced)
                            }
                            // else if the previous direction was a 3D diagonal
                            else if(get_dirtype_from_dir(prev_dir) == warthog::dirtype::DIAG3D)
                            {
                                if(get_dirtype_from_dir(d) == warthog::dirtype::STRAIGHT) { jp_diagonal3D_S++; } // straight jump point (intermediate)
                                else if(get_dirtype_from_dir(d) == warthog::dirtype::DIAG2D) { jp_diagonal3D_2D++; } // 2D diagonal jump point (intermediate)
                                else if(get_dirtype_from_dir(d) == warthog::dirtype::DIAG3D) { jp_diagonal3D_3D++; } // 3D diagonal jump point (intermediate)
                            }
                        }
						warthog::search_node* jp_succ = this->generate(succ_id);
						add_neighbour(jp_succ, jumpcost);
					}
				}
			}
		}

        warthog::dirtype
        get_dirtype_from_dir(warthog::jps3D::direction d)
        {
            if(d == warthog::jps3D::NORTH || d == warthog::jps3D::SOUTH ||
               d == warthog::jps3D::EAST || d == warthog::jps3D::WEST ||
               d == warthog::jps3D::UP || d == warthog::jps3D::DOWN)
            {
                return warthog::dirtype::STRAIGHT;
            }
            else if(d == warthog::jps3D::NORTHEAST || d == warthog::jps3D::NORTHWEST ||
                    d == warthog::jps3D::SOUTHEAST || d == warthog::jps3D::SOUTHWEST ||
                    d == warthog::jps3D::DOWNNORTH || d == warthog::jps3D::DOWNSOUTH ||
                    d == warthog::jps3D::DOWNEAST || d == warthog::jps3D::DOWNWEST ||
                    d == warthog::jps3D::UPNORTH || d == warthog::jps3D::UPSOUTH ||
                    d == warthog::jps3D::UPEAST || d == warthog::jps3D::UPWEST)
            {
                return warthog::dirtype::DIAG2D;
            }
            else if(d == warthog::jps3D::DOWNNORTHEAST || d == warthog::jps3D::DOWNNORTHWEST ||
                    d == warthog::jps3D::DOWNSOUTHEAST || d == warthog::jps3D::DOWNSOUTHWEST ||
                    d == warthog::jps3D::UPNORTHEAST || d == warthog::jps3D::UPNORTHWEST ||
                    d == warthog::jps3D::UPSOUTHEAST || d == warthog::jps3D::UPSOUTHWEST)
            {
                return warthog::dirtype::DIAG3D;
            }
            else
            {
                return warthog::dirtype::NONE;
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

		void
		reset_search_metrics()
		{
			nodes_scanned_ = 0;
			jumptime_ = 0;
		}

        void
        reset_jp_tracking()
        {
            jp_straight = 0;
            jp_diagonal2D = jp_diagonal2D_S = 0;
            jp_diagonal3D = jp_diagonal3D_S = jp_diagonal3D_2D = jp_diagonal3D_3D = 0;
        }

        uint64_t
        get_jp_straight() { return jp_straight; }
        uint64_t
        get_jp_diagonal2D() { return jp_diagonal2D; }
        uint64_t
        get_jp_diagonal2D_S() { return jp_diagonal2D_S; }
        uint64_t
        get_jp_diagonal3D() { return jp_diagonal3D; }
        uint64_t
        get_jp_diagonal3D_S() { return jp_diagonal3D_S; }
        uint64_t
        get_jp_diagonal3D_2D() { return jp_diagonal3D_2D; }
        uint64_t
        get_jp_diagonal3D_3D() { return jp_diagonal3D_3D; }

		virtual inline size_t
		mem()
		{
			return expansion_policy::mem() +
				sizeof(*this) + map_->mem() + jpl_->mem();
		}

	private:
		warthog::voxelmap* map_;
		warthog::online_jump_point_locator26c<B>* jpl_;
		double jumptime_;
		uint64_t nodes_scanned_;
		B* bounding_policy_;

        // tracking jump point types
        uint64_t jp_straight;
        uint64_t jp_diagonal2D;
        uint64_t jp_diagonal2D_S;
        uint64_t jp_diagonal3D;
        uint64_t jp_diagonal3D_S;
        uint64_t jp_diagonal3D_2D;
        uint64_t jp_diagonal3D_3D;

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
						dir = warthog::jps3D::NORTHEAST;
					}
					else // x2 < x
					{
						dir = warthog::jps3D::NORTHWEST;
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
						dir = warthog::jps3D::SOUTHWEST;
					}
					else // x2 > x
					{
						dir = warthog::jps3D::SOUTHEAST;
					}
				}
			}
			else if(z2 < z)
			{
				if(y2 == y)
				{
					if(x2 > x)
					{
						dir = warthog::jps3D::DOWNEAST;
					}
					else if(x2 < x)
					{
						dir = warthog::jps3D::DOWNWEST;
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
						dir = warthog::jps3D::DOWNNORTH;
					}
					else if(x2 < x)
					{
						dir = warthog::jps3D::DOWNNORTHWEST;
					}
					else // x2 > x
					{
						dir = warthog::jps3D::DOWNNORTHEAST;
					}
				}
				else // y2 > y
				{
					if(x2 == x)
					{
						dir = warthog::jps3D::DOWNSOUTH;
					}
					else if(x2 < x)
					{
						dir = warthog::jps3D::DOWNSOUTHWEST;
					}
					else // x2 > x
					{
						dir = warthog::jps3D::DOWNSOUTHEAST;
					}
				}
			}
			else // z2 > z
			{
				if(y2 == y)
				{
					if(x2 > x)
					{
						dir = warthog::jps3D::UPEAST;
					}
					else if(x2 < x)
					{
						dir = warthog::jps3D::UPWEST;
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
						dir = warthog::jps3D::UPNORTH;
					}
					else if(x2 < x)
					{
						dir = warthog::jps3D::UPNORTHWEST;
					}
					else // x2 > x
					{
						dir = warthog::jps3D::UPNORTHEAST;
					}
				}
				else // y2 > y
				{
					if(x2 == x)
					{
						dir = warthog::jps3D::UPSOUTH;
					}
					else if(x2 < x)
					{
						dir = warthog::jps3D::UPSOUTHWEST;
					}
					else // x2 > x
					{
						dir = warthog::jps3D::UPSOUTHEAST;
					}
				}
			}
			assert(dir != warthog::jps3D::NONE);
			return dir;
		}

		std::string
		dir_to_str(warthog::jps3D::direction d)
		{
			// takes a direction d and returns the corresponding string representation
			switch(d)
			{
				case warthog::jps3D::NORTH:
					return "NORTH";
				case warthog::jps3D::SOUTH:
					return "SOUTH";
				case warthog::jps3D::EAST:
					return "EAST";
				case warthog::jps3D::WEST:
					return "WEST";
				case warthog::jps3D::NORTHEAST:
					return "NORTHEAST";
				case warthog::jps3D::NORTHWEST:
					return "NORTHWEST";
				case warthog::jps3D::SOUTHEAST:
					return "SOUTHEAST";
				case warthog::jps3D::SOUTHWEST:
					return "SOUTHWEST";
				case warthog::jps3D::UP:
					return "UP";
				case warthog::jps3D::UPNORTH:
					return "UPNORTH";
				case warthog::jps3D::UPSOUTH:
					return "UPSOUTH";
				case warthog::jps3D::UPEAST:
					return "UPEAST";
				case warthog::jps3D::UPWEST:
					return "UPWEST";
				case warthog::jps3D::UPNORTHEAST:
					return "UPNORTHEAST";
				case warthog::jps3D::UPNORTHWEST:
					return "UPNORTHWEST";
				case warthog::jps3D::UPSOUTHEAST:
					return "UPSOUTHEAST";
				case warthog::jps3D::UPSOUTHWEST:
					return "UPSOUTHWEST";
				case warthog::jps3D::DOWN:
					return "DOWN";
				case warthog::jps3D::DOWNNORTH:
					return "DOWNNORTH";
				case warthog::jps3D::DOWNSOUTH:
					return "DOWNSOUTH";
				case warthog::jps3D::DOWNEAST:
					return "DOWNEAST";
				case warthog::jps3D::DOWNWEST:
					return "DOWNWEST";
				case warthog::jps3D::DOWNNORTHEAST:
					return "DOWNNORTHEAST";
				case warthog::jps3D::DOWNNORTHWEST:
					return "DOWNNORTHWEST";
				case warthog::jps3D::DOWNSOUTHEAST:
					return "DOWNSOUTHEAST";
				case warthog::jps3D::DOWNSOUTHWEST:
					return "DOWNSOUTHWEST";
				case warthog::jps3D::NONE:
					return "NONE";
				default:
					return "ERROR";
			}
		}

};

}

#endif

