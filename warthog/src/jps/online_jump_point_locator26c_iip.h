#ifndef WARTHOG_ONLINE_JUMP_POINT_LOCATOR26C_IIP_H
#define WARTHOG_ONLINE_JUMP_POINT_LOCATOR26C_IIP_H

// online_jump_point_locator26c_iip.h
//
// A class wrapper around some code that finds, online, jump point
// successors of an arbitrary node in a uniform-cost voxel map.
//
// For theoretical details see:
// [Harabor D. and Grastien A, 2011,
// Online Graph Pruning Pathfinding on Grid Maps, AAAI]
// [Nobes T. et. al., 2022, JPS in 3D, SoCS]
//
// @author: dharabor, tnobes
// @created: 10/04/2022
//

#include "jps3D.h"
#include "voxelmap.h"
#include "voxel_heuristic.h"
#include "unbounded_bounding_policy.h"
#include "constant_bounding_policy.h"
#include "adaptive_bounding_policy.h"
#include <boost/multiprecision/cpp_int.hpp>
#include <unordered_map>
#include <limits>

namespace warthog
{

template< class B = warthog::unbounded_bounding_policy >
class online_jump_point_locator26c_iip
{
	public:
		online_jump_point_locator26c_iip(warthog::voxelmap* map,
				B* jumplimit): map_(map), bounding_policy_(jumplimit)
		{
			rmap_ = create_rmap();
			zmap_ = create_zmap();
		}

		~online_jump_point_locator26c_iip()
		{
			delete rmap_;
			delete zmap_;
		}


		// Finds a jump point successor of node (x, y, z) in Direction d.
		// Also given is the location of the goal node (goalx, goaly, goalz) for a particular
		// search instance. If encountered, the goal node is always returned as a
		// jump point successor.
		//
		// @return: the id of a jump point successor or warthog::INF64 if no jp exists.
		void
		jump(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t goal_id,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				uint64_t& nodes_scanned)
		{
			// reset nodes scanned
			nodes_scanned_ = 0;
			// used only inside 3d jumps - set to true arbitrarily
			bool blocked = true;
            // used inside recursive jumps - set to false arbitrarily
            bool jp_found = false;
			// used only inside 3d jumps - set to 0 otherwise
			warthog::cost_t cost_to_nodeid = 0;

			// cache node and goal ids so we don't need to convert all the time
			if(goal_id != current_goal_id_)
			{
				current_goal_id_ = goal_id;
				current_rgoal_id_ = map_id_to_rmap_id(goal_id);
				current_zgoal_id_ = map_id_to_zmap_id(goal_id);
			}

			if(node_id != current_node_id_)
			{
				current_node_id_ = node_id;
				current_rnode_id_ = map_id_to_rmap_id(node_id);
				current_znode_id_ = map_id_to_zmap_id(node_id);
			}

			switch(d)
			{
				case warthog::jps3D::NORTH:
					jump_north(d, current_node_id_, current_rnode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::SOUTH:
					jump_south(d, current_node_id_, current_rnode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::EAST:
					jump_east(d, current_node_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::WEST:
					jump_west(d, current_node_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::DOWN:
					jump_down(d, current_node_id_, current_znode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::UP:
					jump_up(d, current_node_id_, current_znode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::NORTHEAST:
					jump_northeast(d, current_node_id_, current_rnode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::NORTHWEST:
					jump_northwest(d, current_node_id_, current_rnode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::SOUTHEAST:
					jump_southeast(d, current_node_id_, current_rnode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::SOUTHWEST:
					jump_southwest(d, current_node_id_, current_rnode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::DOWNNORTH:
					jump_downnorth(d, current_node_id_, current_rnode_id_,
							current_znode_id_, cost_to_nodeid, jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::DOWNSOUTH:
					jump_downsouth(d, current_node_id_, current_rnode_id_,
							current_znode_id_, cost_to_nodeid,  jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::DOWNEAST:
					jump_downeast(d, current_node_id_, current_znode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::DOWNWEST:
					jump_downwest(d, current_node_id_, current_znode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::UPNORTH:
					jump_upnorth(d, current_node_id_, current_rnode_id_,
							current_znode_id_, cost_to_nodeid, jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::UPSOUTH:
					jump_upsouth(d, current_node_id_, current_rnode_id_,
							current_znode_id_, cost_to_nodeid, jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::UPEAST:
					jump_upeast(d, current_node_id_, current_znode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::UPWEST:
					jump_upwest(d, current_node_id_, current_znode_id_, cost_to_nodeid,
							jpoints, costs, jlt, blocked, jp_found);
					break;
				case warthog::jps3D::DOWNNORTHEAST:
					jump_downnortheast(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::DOWNNORTHWEST:
					jump_downnorthwest(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::DOWNSOUTHEAST:
					jump_downsoutheast(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::DOWNSOUTHWEST:
					jump_downsouthwest(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::UPNORTHEAST:
					jump_upnortheast(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::UPNORTHWEST:
					jump_upnorthwest(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::UPSOUTHEAST:
					jump_upsoutheast(d, jpoints, costs, jlt);
					break;
				case warthog::jps3D::UPSOUTHWEST:
					jump_upsouthwest(d, jpoints, costs, jlt);
					break;
				default:
					break;
			}
			nodes_scanned = nodes_scanned_;
		}


		uint64_t
		mem()
		{
			return sizeof(this) +
				rmap_->mem() +
				zmap_->mem();
		}

	private:

		void
		jump_north(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::STRAIGHT);

			sn_id_t rgoal_id = current_rgoal_id_;
			sn_id_t jumpnode_id;
			warthog::cost_t jumpcost;

			__jump_north(d, rnode_id, rgoal_id, jumpnode_id, jumpcost, jlt, rmap_);

			if(jumpnode_id != warthog::INF64)
			{
				jumpnode_id = node_id - (uint64_t)(jumpcost) * map_->width();
				jpoints.push_back(jumpnode_id);
				costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
			}
			if(jumpcost == 0) { blocked = false; }
		}

		void
		__jump_north(warthog::jps3D::direction d, sn_id_t node_id,
				sn_id_t goal_id, sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt, warthog::voxelmap* mymap)
		{
			// jumping north in the original map is the same as jumping
			// east when we use a version of the map rotated 90 degrees.
			__jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
		}

		void
		jump_south(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::STRAIGHT);

			sn_id_t rgoal_id = current_rgoal_id_;
			sn_id_t jumpnode_id;
			warthog::cost_t jumpcost;

			__jump_south(d, rnode_id, rgoal_id, jumpnode_id, jumpcost, jlt, rmap_);

			if(jumpnode_id != warthog::INF64)
			{
				jumpnode_id = node_id + (uint64_t)(jumpcost) * map_->width();
				jpoints.push_back(jumpnode_id);
				costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
			}
			if(jumpcost == 0) { blocked = false; }
		}

		void
		__jump_south(warthog::jps3D::direction d, sn_id_t node_id,
				sn_id_t goal_id, sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt, warthog::voxelmap* mymap)
		{
			// jumping north in the original map is the same as jumping
			// west when we use a version of the map rotated 90 degrees.
			__jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
		}

		void
		jump_east(warthog::jps3D::direction d,
				sn_id_t node_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::STRAIGHT);

			sn_id_t goal_id = current_goal_id_;
			sn_id_t jumpnode_id;
			warthog::cost_t jumpcost;

			__jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, map_);

			if(jumpnode_id != warthog::INF64)
			{
				jpoints.push_back(jumpnode_id);
				costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
			}
			if(jumpcost == 0) { blocked = false; }
		}


		void
		__jump_east(warthog::jps3D::direction d, sn_id_t node_id,
				sn_id_t goal_id, sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt, warthog::voxelmap* mymap)
		{
			uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
			bool deadend = false;

			// read tiles from the grid:
			// - along the row of node_id
			// - from the row above node_id
			// - from the row below node_id
			// NB: the jump direction (here, EAST) corresponds to moving from the
			// low bit of the tileset and towards the high bit
			mymap->get_neighbours_64bit(node_id, neis);

			// extract the bit position of node_id in the tileset
			uint64_t bit_offset = node_id & 63;

			// look for tiles with forced neighbours in the rows above and below
			// A forced neighbour can be identified as a non-obstacle tile that
			// follows immediately  after an obstacle tile.
			// we ignore forced tiles which are at offsets >= bit_offset
			// (i.e., all tiles in {WEST of, above, below} the current location)
			uint64_t
			forced_bits =  (~neis[0] << 1) & neis[0];    // row above
			forced_bits |= (~neis[2] << 1) & neis[2];    // row below
			forced_bits |= (~neis[4] << 1) & neis[4];    // same row, plane below
			forced_bits |= (~neis[7] << 1) & neis[7];    // same row, plane above
			// diagonal obstacle checks
			forced_bits |= (~neis[3] << 1) & neis[3];    // row above, plane below
			forced_bits |= (~neis[5] << 1) & neis[5];    // row below, plane below
			forced_bits |= (~neis[6] << 1) & neis[6];    // row above, plane above
			forced_bits |= (~neis[8] << 1) & neis[8];    // row below, plane above
			forced_bits &= ~((1ULL << bit_offset) | ((1ULL << bit_offset)-1));

			// look for obstacles tiles in the current row
			// we ignore obstacles at offsets > bit_offset
			uint64_t deadend_bits = ~neis[1];
			deadend_bits &= ~((1ULL << bit_offset)-1);

			nodes_scanned_ += 64 - bit_offset;

			// stop jumping if any forced or deadend locations are found
			uint64_t stop_bits = (forced_bits | deadend_bits);
			if(stop_bits)
			{
				// figure out how far we jumped (we count trailing zeroes)
				// we then subtract -1 because we want to know how many
				// steps from the bit offset to the stop bit
				int stop_pos = __builtin_ctzll(stop_bits);
				uint64_t num_steps = (stop_pos - bit_offset);

				// don't jump over the target
				uint64_t goal_dist = goal_id - node_id;
				if(num_steps > goal_dist)
				{
					jumpnode_id = goal_id;
					jumpcost = goal_dist;
					return;
				}

				// did we reach a jump point or a dead-end?
				deadend = (deadend_bits & (1ULL << stop_pos));
				if(deadend)
				{
					jumpcost = num_steps - (1 && num_steps);
					jumpnode_id = warthog::INF64;
					return;
				}

				jumpnode_id = node_id + num_steps;
				jumpcost = num_steps;
				return;
			}

			// don't jump over the target
			uint64_t goal_dist = goal_id - node_id;
			uint64_t num_steps = 64 - bit_offset;
			if(num_steps > goal_dist)
			{
				jumpnode_id = goal_id;
				jumpcost = goal_dist ;
				return;
			}

			jumpnode_id = node_id + num_steps;

			// also stop jumping if we have exceeded the jumplimit
			if(bounding_policy_->check_overscan_S(num_steps))
			{
				// NB: need to check that the last node in the current window
				// is free. Otherwise we can return a "jump point" at the edge
				// of the jumplimit outside of the map
				if(mymap->get_label(jumpnode_id) == 0) { jumpnode_id = warthog::INF64; }
				jumpcost = num_steps;
				return;
			}

			// keep jumping. the procedure below is implemented
			// similarly to the above. but now the stride is a
			// fixed 64bit and the jumps are word-aligned.
			while(true)
			{
				// forced neighbours might occur across
				// 64bit boundaries. to check for these we keep the
				// high-byte of the previous set of neighbours
				uint64_t high_ra = neis[0] >> 63;
				uint64_t high_rb = neis[2] >> 63;
				uint64_t high_pb = neis[4] >> 63;
				uint64_t high_pa = neis[7] >> 63;
				uint64_t high_pbra = neis[3] >> 63;
				uint64_t high_pbrb = neis[5] >> 63;
				uint64_t high_para = neis[6] >> 63;
				uint64_t high_parb = neis[8] >> 63;

				// read next 64bit set of tile data
				mymap->get_neighbours_64bit(jumpnode_id, neis);

				// identity forced neighbours and deadend tiles.
				uint64_t
				forced_bits =  ~((neis[0] << 1) | high_ra) & neis[0];    // row above
				forced_bits |= ~((neis[2] << 1) | high_rb) & neis[2];    // row below
				forced_bits |= ~((neis[4] << 1) | high_pb) & neis[4];    // same row, plane below
				forced_bits |= ~((neis[7] << 1) | high_pa) & neis[7];    // same row, plane above
				// diagonal obstacle checks:
				forced_bits |= ~((neis[3] << 1) | high_pbra) & neis[3];  // row above, plane below
				forced_bits |= ~((neis[5] << 1) | high_pbrb) & neis[5];  // row below, pkane below
				forced_bits |= ~((neis[6] << 1) | high_para) & neis[6];  // row above, plane above
				forced_bits |= ~((neis[8] << 1) | high_parb) & neis[8];   // row below, plane above
				uint64_t deadend_bits = ~neis[1];

				// stop if we found any forced or dead-end tiles
				uint64_t stop_bits = (forced_bits | deadend_bits);
				if(stop_bits)
				{
					int stop_pos = __builtin_ctzll(stop_bits);
					jumpnode_id += stop_pos;
					deadend = deadend_bits & (1ULL << stop_pos);
					break;
				}
				jumpnode_id += 64;

				// halt if we exceed the jumplimit
				if(bounding_policy_->check_overscan_S(node_id, jumpnode_id))
				{
					// NB: need to check that the last node in the current window
					// is free. Otherwise we can return a "jump point" at the edge
					// of the jumplimit outside of the map
					if(mymap->get_label(jumpnode_id) == 0)
					{
						// don't jump over the target
						goal_dist = goal_id - node_id;
						if(jumpnode_id - node_id > goal_dist)
						{
							jumpnode_id = goal_id;
							jumpcost = goal_dist;
							return;
						}
						jumpnode_id = warthog::INF64;
						jumpcost = jumpnode_id - node_id;
						return;
					}
					break;
				}
			}

			// figure out how far we jumped
			num_steps = jumpnode_id - node_id;
			nodes_scanned_ += num_steps;

			// don't jump over the target
			goal_dist = goal_id - node_id;
			if(num_steps > goal_dist)
			{
				jumpnode_id = goal_id;
				jumpcost = goal_dist;
				return;
			}

			// did we hit a dead-end?
			if(deadend)
			{
				// in this case we want to return the number of steps to
				// the last traversable tile (not to the obstacle)
				// need -1 to fix it.
				num_steps -= (1 && num_steps);
				jumpnode_id = warthog::INF64;
			}

			// return the number of steps to reach the jump point or deadend
			jumpcost = num_steps;
		}

		// analogous to ::jump_east
		void
		jump_west(warthog::jps3D::direction d,
				sn_id_t node_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::STRAIGHT);

			sn_id_t goal_id = current_goal_id_;
			sn_id_t jumpnode_id;
			warthog::cost_t jumpcost;

			__jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, map_);

			if(jumpnode_id != warthog::INF64)
			{
				jpoints.push_back(jumpnode_id);
				costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
			}
			if(jumpcost == 0) { blocked = false; }
		}

		void
		__jump_west(warthog::jps3D::direction d, sn_id_t node_id,
				sn_id_t goal_id, sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt, warthog::voxelmap* mymap)
		{
			uint64_t neis[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
			bool deadend = false;

			// read sets of 64 tiles from the grid:
			// NB: the jump direction (here, WEST) corresponds to moving from the
			// high bit of the tileset and towards the low bit
			mymap->get_neighbours_64bit(node_id, neis);

			// extract the bit position of node_id in the tileset
			uint64_t bit_offset = node_id & 63;

			// look for tiles with forced neighbours in the rows above and below
			// A forced neighbour can be identified as a non-obstacle tile that
			// follows immediately  after an obstacle tile.
			// NB: we ignore forced tiles which are at offsets <= bit_offset
			// (i.e., all tiles in {EAST of, above, below} the current location)
			uint64_t
			forced_bits =  (~neis[0] >> 1) & neis[0];    // row above
			forced_bits |= (~neis[2] >> 1) & neis[2];    // row below
			forced_bits |= (~neis[4] >> 1) & neis[4];    // same row, plane below
			forced_bits |= (~neis[7] >> 1) & neis[7];    // same row, plane above
			// diagonal obstacle checks
			forced_bits |= (~neis[3] >> 1) & neis[3];    // row above, plane below
			forced_bits |= (~neis[5] >> 1) & neis[5];    // row below, plane below
			forced_bits |= (~neis[6] >> 1) & neis[6];    // row above, plane above
			forced_bits |= (~neis[8] >> 1) & neis[8];    // row below, plane above
			forced_bits &= ~(UINT64_MAX << bit_offset);

			// look for obstacles tiles in the current row
			// NB: we ignore obstacles at offsets < bit_offset
			uint64_t deadend_bits = ~neis[1];
			deadend_bits &= (1ULL << bit_offset) | ((1ULL << bit_offset)-1);

			nodes_scanned_ += bit_offset + 1;

			// stop jumping if any forced or deadend locations are found
			uint64_t stop_bits = (forced_bits | deadend_bits);
			if(stop_bits)
			{
				// figure out how far we jumped (we count leading zeroes)
				// we then subtract -1 because we want to know how many
				// steps from the bit offset to the stop bit
				uint64_t stop_pos = __builtin_clzll(stop_bits);
				uint64_t num_steps = (stop_pos - (63 - bit_offset));

				// don't jump over the target
				uint64_t goal_dist = node_id - goal_id;
				if(num_steps > goal_dist)
				{
					jumpnode_id = goal_id;
					jumpcost = goal_dist ;
					return;
				}

				// did we reach a jump point or a dead-end?
				deadend = deadend_bits & (0x8000000000000000LL >> stop_pos);
				if(deadend)
				{
					// number of steps to reach the deadend tile is not
					// correct here since we just inverted neis[1] and then
					// counted leading zeroes. need -1 to fix it.
					jumpcost = num_steps - (1 && num_steps);
					jumpnode_id = warthog::INF64;
					return;
				}

				jumpnode_id = node_id - num_steps;
				jumpcost = num_steps;
				return;
			}

			// don't jump over the target
			uint64_t goal_dist = node_id - goal_id;
			uint64_t num_steps = bit_offset + 1;
			if(num_steps > goal_dist)
			{
				jumpnode_id = goal_id;
				jumpcost = goal_dist ;
				return;
			}

			jumpnode_id = node_id - num_steps;

			// also stop jumping if we have exceeded the jumplimit
			if(bounding_policy_->check_overscan_S(num_steps))
			{
				// NB: need to check that the last node in the current window
				// is free. Otherwise we could return a "jump point" at the edge
				// of the jumplimit outside of the map
				if(mymap->get_label(jumpnode_id) == 0) { jumpnode_id = warthog::INF64; }
				jumpcost = num_steps;
				return;
			}

			// keep jumping. the procedure below is implemented
			// similarly to the above. but now the stride is a
			// fixed 64bit and the jumps are word-aligned.
			while(true)
			{
				// forced neighbours might occur across
				// 64bit boundaries. To check for these we keep the
				// low-byte of the previous set of neighbours
				uint64_t low_ra = neis[0] << 63;
				uint64_t low_rb = neis[2] << 63;
				uint64_t low_pb = neis[4] << 63;
				uint64_t low_pa = neis[7] << 63;
				uint64_t low_pbra = neis[3] << 63;
				uint64_t low_pbrb = neis[5] << 63;
				uint64_t low_para = neis[6] << 63;
				uint64_t low_parb = neis[8] << 63;

				// read next 64 bit set of tile data
				mymap->get_neighbours_64bit(jumpnode_id, neis);

				// identify forced and dead-end nodes
				uint64_t
				forced_bits =  ~((neis[0] >> 1) | low_ra) & neis[0];   // row above
				forced_bits |= ~((neis[2] >> 1) | low_rb) & neis[2];   // row below
				forced_bits |= ~((neis[4] >> 1) | low_pb) & neis[4];   // same row, plane below
				forced_bits |= ~((neis[7] >> 1) | low_pa) & neis[7];   // same row, plane above
				// diagonal obstacle checks:
				forced_bits |= ~((neis[3] >> 1) | low_pbra) & neis[3];   // row above, plane below
				forced_bits |= ~((neis[5] >> 1) | low_pbrb) & neis[5];   // row below, plane below
				forced_bits |= ~((neis[6] >> 1) | low_para) & neis[6];   // row above, plane above
				forced_bits |= ~((neis[8] >> 1) | low_parb) & neis[8];   // row below, plane above
				uint64_t deadend_bits = ~neis[1];

				// stop if we encounter any forced or deadend nodes
				uint64_t stop_bits = (forced_bits | deadend_bits);
				if(stop_bits)
				{
					uint64_t stop_pos = (uint64_t)__builtin_clzll(stop_bits);
					jumpnode_id -= stop_pos;
					deadend = deadend_bits & (0x8000000000000000LL >> stop_pos);
					break;
				}
				jumpnode_id -= 64;

				// halt if we exceed the jumplimit
				if(bounding_policy_->check_overscan_S(jumpnode_id, node_id))
				{
					// NB: need to check that the last node in the current window
					// is free. Otherwise we can return a "jump point" at the edge
					// of the jumplimit outside of the map
					if(mymap->get_label(jumpnode_id) == 0)
					{
						// don't jump over the target
						goal_dist = node_id - goal_id;
						if(node_id - jumpnode_id > goal_dist)
						{
							jumpnode_id = goal_id;
							jumpcost = goal_dist;
							return;
						}
						jumpnode_id = warthog::INF64;
						jumpcost = node_id - jumpnode_id;
						return;
					}
					break;
				}
			}

			// figure out how far we jumped
			num_steps = node_id - jumpnode_id;
			nodes_scanned_ += num_steps;

			// don't jump over the target
			goal_dist = node_id - goal_id;
			if(num_steps > goal_dist)
			{
				jumpnode_id = goal_id;
				jumpcost = goal_dist ;
				return;
			}

			// did we hit a dead-end?
			if(deadend)
			{
				// in this case we want to return the number of steps to
				// the last traversable tile (not to the obstacle)
				// need -1 to fix it.
				num_steps -= (1 && num_steps);
				jumpnode_id = warthog::INF64;
			}

			// return the number of steps to reach the jump point or deadend
			jumpcost = num_steps;
		}

		void
		jump_down(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::STRAIGHT);

			sn_id_t zgoal_id = current_zgoal_id_;
			sn_id_t jumpnode_id;
			warthog::cost_t jumpcost;

			__jump_down(d, znode_id, zgoal_id, jumpnode_id, jumpcost, jlt, zmap_);

			if(jumpnode_id != warthog::INF64)
			{
				jumpnode_id = node_id - (uint64_t)(jumpcost) * map_->width() * map_->height();
				jpoints.push_back(jumpnode_id);
				costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
			}
			if(jumpcost == 0) { blocked = false; }
		}

		void
		__jump_down(warthog::jps3D::direction d, sn_id_t node_id,
				sn_id_t goal_id, sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt, warthog::voxelmap* mymap)
		{
			// jumping down in the original map is the same as jumping
			// east when we use a version of the map rotated
			__jump_west(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
		}

		// analogous to ::jump_down
		void
		jump_up(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::STRAIGHT);

			sn_id_t zgoal_id = current_zgoal_id_;
			sn_id_t jumpnode_id;
			warthog::cost_t jumpcost;

			__jump_up(d, znode_id, zgoal_id, jumpnode_id, jumpcost, jlt, zmap_);

			if(jumpnode_id != warthog::INF64)
			{
				jumpnode_id = node_id + (uint64_t)(jumpcost) * map_->width() * map_->height();
				jpoints.push_back(jumpnode_id);
				costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
			}
			if(jumpcost == 0) { blocked = false; }
		}

		void
		__jump_up(warthog::jps3D::direction d, sn_id_t node_id,
				sn_id_t goal_id, sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt, warthog::voxelmap* mymap)
		{
			// jumping up in the original map is the same as jumping
			// west when we use a version of the map rotated
			__jump_east(d, node_id, goal_id, jumpnode_id, jumpcost, jlt, mymap);
		}

		void
		jump_northeast(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			uint64_t mapw = map_->width();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 1542) != 1542) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_northeast(
                    d, node_id, rnode_id, goal_id, rgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 1542) == 1542)
                {
                    jpoints.push_back(node_id - mapw + 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id - (uint64_t)(jp1_cost) * mapw;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_northeast(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id,
				sn_id_t goal_id, sn_id_t rgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t rmapw = rmap_->width();
			uint64_t mapw = map_->width();
			while(true)
			{
				num_steps++;
				node_id = node_id - mapw + 1;
				rnode_id = rnode_id + rmapw + 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & warthog::lnum_US_forcedNE) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 216172782113783808) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 1108101562368) == 8589934592)  {jp_id3 = node_id; break;}
				if((neis & 2207613190144) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 12884901888) == 8589934592) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_north(warthog::jps3D::direction::NORTH, rnode_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				__jump_east(warthog::jps3D::direction::EAST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_northwest(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			uint64_t mapw = map_->width();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 771) != 771) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_northwest(
                    d, node_id, rnode_id, goal_id, rgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 771) == 771)
                {
                    jpoints.push_back(node_id - mapw - 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }
 
            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id - (uint64_t)(jp1_cost) * mapw;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_northwest(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id,
				sn_id_t goal_id, sn_id_t rgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t rmapw = rmap_->width();
			uint64_t mapw = map_->width();
			while(true)
			{
				num_steps++;
				node_id = node_id - mapw - 1;
				rnode_id = rnode_id - rmapw + 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & warthog::lnum_US_forcedNW) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedN) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 432345564227567616) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 4406636445696) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 2207613190144) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 25769803776) == 8589934592) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_north(warthog::jps3D::direction::NORTH, rnode_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				__jump_west(warthog::jps3D::direction::WEST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_southeast(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			uint64_t mapw = map_->width();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 394752) != 394752) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_southeast(
                    d, node_id, rnode_id, goal_id, rgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 394752) == 394752)
                {
                    jpoints.push_back(node_id + mapw + 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }
   
            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id + (uint64_t)(jp1_cost) * mapw;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_southeast(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id,
				sn_id_t goal_id, sn_id_t rgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t rmapw = rmap_->width();
			uint64_t mapw = map_->width();
			while(true)
			{
				num_steps++;
				node_id = node_id + mapw + 1;
				rnode_id = rnode_id + rmapw - 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 144396663052566528) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 144678138029277184) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 216172782113783808) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 8606711808) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 8623489024) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 12884901888) == 8589934592) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_south(warthog::jps3D::direction::SOUTH, rnode_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				__jump_east(warthog::jps3D::direction::EAST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_southwest(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			uint64_t mapw = map_->width();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 197376) != 197376) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_southwest(
                    d, node_id, rnode_id, goal_id, rgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 197376) == 197376)
                {
                    jpoints.push_back(node_id + mapw - 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }
  
            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id + (uint64_t)(jp1_cost) * mapw;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_southwest(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id,
				sn_id_t goal_id, sn_id_t rgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t rmapw = rmap_->width();
			uint64_t mapw = map_->width();
			while(true)
			{
				num_steps++;
				node_id = node_id + mapw - 1;
				rnode_id = rnode_id - rmapw - 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 145241087982698496) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 144678138029277184) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 432345564227567616) == 144115188075855872) {jp_id3 = node_id; break;}
				if((neis & 8657043456) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 8623489024) == 8589934592) {jp_id3 = node_id; break;}
				if((neis & 25769803776) == 8589934592) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_south(warthog::jps3D::direction::SOUTH, rnode_id, rgoal_id, jp_id1, cost1, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				__jump_west(warthog::jps3D::direction::WEST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_downnorth(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 8623489538) != 8623489538) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_downnorth(
                    d, node_id, rnode_id, znode_id,
                    goal_id, rgoal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 8623489538) == 8623489538)
                {
                    jpoints.push_back(node_id - mapw * maph - mapw);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id - (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jp2_id = node_id - (uint64_t)(jp2_cost) * mapw;
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_downnorth(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t rgoal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id - mapw * maph - mapw;
				rnode_id = rnode_id - rmapw * rmaph + 1;
				znode_id = znode_id - zmapw - 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & warthog::lnum_US_forcedDNE) == 1024) {jp_id3 = node_id; break;}
				if((neis & 288230376151712768) == 1024) {jp_id3 = node_id; break;}
				if((neis & 263168) == 1024) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedDNW) == 256) {jp_id3 = node_id; break;}
				if((neis & 72057594037928192) == 256) {jp_id3 = node_id; break;}
				if((neis & 65792) == 256) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_north(warthog::jps3D::direction::NORTH, rnode_id, rgoal_id, jp_id2, cost2, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				__jump_down(warthog::jps3D::direction::DOWN, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_downsouth(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 2207613321728) != 2207613321728) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_downsouth(
                    d, node_id, rnode_id, znode_id,
                    goal_id, rgoal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 2207613321728) == 2207613321728)
                {
                    jpoints.push_back(node_id - mapw * maph + mapw);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id - (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jp2_id = node_id + (uint64_t)(jp2_cost) * mapw;
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_downsouth(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t rgoal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id - mapw * maph + mapw;
				rnode_id = rnode_id - rmapw * rmaph - 1;
				znode_id = znode_id + zmapw - 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 1125899906843648) == 1024) {jp_id3 = node_id; break;}
				if((neis & 288230376151712768) == 1024) {jp_id3 = node_id; break;}
				if((neis & 1028) == 1024) {jp_id3 = node_id; break;}
				if((neis & 281474976710912) == 256) {jp_id3 = node_id; break;}
				if((neis & 72057594037928192) == 256) {jp_id3 = node_id; break;}
				if((neis & 257) == 256) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_south(warthog::jps3D::direction::SOUTH, rnode_id, rgoal_id, jp_id2, cost2, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				__jump_down(warthog::jps3D::direction::DOWN, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_downeast(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 25769805312) != 25769805312) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_downeast(
                    d, node_id, znode_id,
                    goal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 25769805312) == 25769805312)
                {
                    jpoints.push_back(node_id - mapw * maph + 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id - (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_downeast(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id - mapw * maph + 1;
				znode_id = znode_id + zmapw * zmaph - 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 281474976710658) == 2) {jp_id3 = node_id; break;}
				if((neis & 562949953421314) == 2) {jp_id3 = node_id; break;}
				if((neis & 3) == 2) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedDE) == 131072) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedU) == 131072) {jp_id3 = node_id; break;}
				if((neis & 196608) == 131072) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				__jump_east(warthog::jps3D::direction::EAST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				__jump_down(warthog::jps3D::direction::DOWN, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_downwest(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 12884902656) != 12884902656) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_downwest(
                    d, node_id, znode_id,
                    goal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 12884902656) == 12884902656)
                {
                    jpoints.push_back(node_id - mapw * maph - 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id - (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_downwest(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id - mapw * maph - 1;
				znode_id = znode_id - zmapw * zmaph - 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 1125899906842626) == 2) {jp_id3 = node_id; break;}
				if((neis & 562949953421314) == 2) {jp_id3 = node_id; break;}
				if((neis & 6) == 2) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedDW) == 131072) {jp_id3 = node_id; break;}
				if((neis & warthog::lnum_US_forcedU) == 131072) {jp_id3 = node_id; break;}
				if((neis & 393216) == 131072) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				__jump_west(warthog::jps3D::direction::WEST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				__jump_down(warthog::jps3D::direction::DOWN, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_upnorth(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 144678138029277698) != 144678138029277698) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_upnorth(
                    d, node_id, rnode_id, znode_id,
                    goal_id, rgoal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 144678138029277698) == 144678138029277698)
                {
                    jpoints.push_back(node_id + mapw * maph - mapw);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id + (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jp2_id = node_id - (uint64_t)(jp2_cost) * mapw;
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_upnorth(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t rgoal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id + mapw * maph - mapw;
				rnode_id = rnode_id + rmapw * rmaph + 1;
				znode_id = znode_id - zmapw + 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 4398046512128) == 1024) {jp_id3 = node_id; break;}
				if((neis & 17179870208) == 1024) {jp_id3 = node_id; break;}
				if((neis & 263168) == 1024) {jp_id3 = node_id; break;}
				if((neis & 1099511628032) == 256) {jp_id3 = node_id; break;}
				if((neis & 4294967552) == 256) {jp_id3 = node_id; break;}
				if((neis & 65792) == 256) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_north(warthog::jps3D::direction::NORTH, rnode_id, rgoal_id, jp_id2, cost2, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				__jump_up(warthog::jps3D::direction::UP, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_upsouth(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t rnode_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t rgoal_id = current_rgoal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & warthog::lnum_US_wc) != warthog::lnum_US_wc) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_upsouth(
                    d, node_id, rnode_id, znode_id,
                    goal_id, rgoal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & warthog::lnum_US_wc) == warthog::lnum_US_wc)
                {
                    jpoints.push_back(node_id + mapw * maph + mapw);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }

            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id + (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jp2_id = node_id + (uint64_t)(jp2_cost) * mapw;
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_upsouth(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& rnode_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t rgoal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id + mapw * maph + mapw;
				rnode_id = rnode_id + rmapw * rmaph - 1;
				znode_id = znode_id + zmapw + 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 67109888) == 1024) {jp_id3 = node_id; break;}
				if((neis & 17179870208) == 1024) {jp_id3 = node_id; break;}
				if((neis & 1028) == 1024) {jp_id3 = node_id; break;}
				if((neis & 16777472) == 256) {jp_id3 = node_id; break;}
				if((neis & 4294967552) == 256) {jp_id3 = node_id; break;}
				if((neis & 257) == 256) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				__jump_south(warthog::jps3D::direction::SOUTH, rnode_id, rgoal_id, jp_id2, cost2, jlt, rmap_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				__jump_up(warthog::jps3D::direction::UP, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_upeast(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 432345564227569152) != 432345564227569152) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_upeast(
                    d, node_id, znode_id,
                    goal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 432345564227569152) == 432345564227569152)
                {
                    jpoints.push_back(node_id + mapw * maph + 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }
  
            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id + (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_upeast(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id + mapw * maph + 1;
				znode_id = znode_id + zmapw * zmaph + 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 16777218) == 2) {jp_id3 = node_id; break;}
				if((neis & 33554434) == 2) {jp_id3 = node_id; break;}
				if((neis & 3) == 2) {jp_id3 = node_id; break;}
				if((neis & 1099511758848) == 131072) {jp_id3 = node_id; break;}
				if((neis & 2199023386624) == 131072) {jp_id3 = node_id; break;}
				if((neis & 196608) == 131072) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				__jump_east(warthog::jps3D::direction::EAST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				__jump_up(warthog::jps3D::direction::UP, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_upwest(warthog::jps3D::direction d,
				sn_id_t node_id, sn_id_t znode_id,
				warthog::cost_t cost_to_nodeid,
				std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs,
				warthog::jl_tracker jlt,
				bool& blocked, bool& jp_found)
		{
			sn_id_t jumpnode_id, jp1_id, jp2_id, jp3_id;
			warthog::cost_t jumpcost, jp1_cost, jp2_cost;
			jumpnode_id = jp1_id = jp2_id = 0;
			jumpcost = jp1_cost = jp2_cost = 0;
			jp3_id = warthog::INF64;

			sn_id_t goal_id = current_goal_id_;
			sn_id_t zgoal_id = current_zgoal_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 216172782113784576) != 216172782113784576) { jumpnode_id = warthog::INF64; jumpcost = 0; blocked = false; return; }

			// halt scan if we exceed the jumplimit
            __jump_upwest(
                    d, node_id, znode_id,
                    goal_id, zgoal_id,
                    jumpnode_id, jumpcost, jlt,
                    jp1_id, jp1_cost, jp2_id, jp2_cost, jp3_id);

            if(jp3_id != warthog::INF64)
            {
                jpoints.push_back(jp3_id);
                costs.push_back(cost_to_nodeid + jumpcost);
                jp_found = true;
                return; 
            }
            else if(jumpnode_id != warthog::INF64)
            {
                // return the next 2D step as a jump point if it is valid
                node_id = jumpnode_id;
                neis = 0;
                map_->get_neighbours(node_id, (uint8_t*)&neis);
                if((neis & 216172782113784576) == 216172782113784576)
                {
                    jpoints.push_back(node_id + mapw * maph - 1);
                    costs.push_back(cost_to_nodeid + jumpcost + warthog::DBL_ROOT_TWO);
                }
            }
  
            if(jp1_id != warthog::INF64)
            {
                jp1_id = node_id + (uint64_t)(jp1_cost) * mapw * maph;
                jpoints.push_back(jp1_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp1_cost);
                jp_found = true;
            }

            if(jp2_id != warthog::INF64)
            {
                jpoints.push_back(jp2_id);
                costs.push_back(cost_to_nodeid + jumpcost + jp2_cost);
                jp_found = true;
            }
		}

		void
		__jump_upwest(warthog::jps3D::direction d,
				sn_id_t& node_id, sn_id_t& znode_id,
				sn_id_t goal_id, sn_id_t zgoal_id,
				sn_id_t& jumpnode_id, warthog::cost_t& jumpcost,
				warthog::jl_tracker jlt,
				sn_id_t& jp_id1, warthog::cost_t& cost1,
				sn_id_t& jp_id2, warthog::cost_t& cost2,
				sn_id_t& jp_id3)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG2D);

			// jump a single step at a time (no corner cutting)
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			while(true)
			{
				num_steps++;
				node_id = node_id + mapw * maph - 1;
				znode_id = znode_id - zmapw * zmaph + 1;

				// before searching further, we must identify if the current node
				// has any forced neighbours -- if so, we do not need to recurse
				boost::multiprecision::uint128_t neis = 0;
				map_->get_neighbours(node_id, (uint8_t*)&neis);
				if((neis & 67108866) == 2) {jp_id3 = node_id; break;}
				if((neis & 33554434) == 2) {jp_id3 = node_id; break;}
				if((neis & 6) == 2) {jp_id3 = node_id; break;}
				if((neis & 4398046642176) == 131072) {jp_id3 = node_id; break;}
				if((neis & 2199023386624) == 131072) {jp_id3 = node_id; break;}
				if((neis & 393216) == 131072) {jp_id3 = node_id; break;}

				// recurse straight before stepping again diagonally;
				// (ensures we do not miss any optimal turning points)
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				__jump_west(warthog::jps3D::direction::WEST, node_id, goal_id, jp_id2, cost2, jlt, map_);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				__jump_up(warthog::jps3D::direction::UP, znode_id, zgoal_id, jp_id1, cost1, jlt, zmap_);
				if((jp_id1 & jp_id2) != warthog::INF64) { break; }

				// couldn't move in a straight dir; next step is an obstacle
				if(!((uint64_t)cost1 && (uint64_t)cost2))
				{
					node_id = jp_id1 = jp_id2 = warthog::INF64;
					break;
				}

				// halt scan if we exceed the jumplimit
				if(bounding_policy_->check_overscan_2D(num_steps)) { break; }
			}
			nodes_scanned_ += num_steps;
			jumpnode_id = node_id;
			jumpcost = num_steps * warthog::DBL_ROOT_TWO;
		}

		void
		jump_downnortheast(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 25870468614) != 25870468614) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id - mapw * maph - mapw + 1;
				rnode_id = rnode_id - rmapw * rmaph + rmapw + 1;
				znode_id = znode_id + zmapw * zmaph - zmapw - 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				jump_north(warthog::jps3D::direction::NORTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				jump_east(warthog::jps3D::direction::EAST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				jump_down(warthog::jps3D::direction::DOWN, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHEAST, jlt, warthog::dirtype::DIAG2D);
				jump_northeast(warthog::jps3D::direction::NORTHEAST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNNORTH, jlt, warthog::dirtype::DIAG2D);
				jump_downnorth(warthog::jps3D::direction::DOWNNORTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNEAST, jlt, warthog::dirtype::DIAG2D);
				jump_downeast(warthog::jps3D::direction::DOWNEAST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & 25870468614) == 25870468614) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id - mapw * maph - mapw + 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_downnorthwest(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 12935234307) != 12935234307) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id - mapw * maph - mapw - 1;
				rnode_id = rnode_id - rmapw * rmaph - rmapw + 1;
				znode_id = znode_id - zmapw * zmaph - zmapw - 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				jump_north(warthog::jps3D::direction::NORTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				jump_west(warthog::jps3D::direction::WEST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				jump_down(warthog::jps3D::direction::DOWN, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHWEST, jlt, warthog::dirtype::DIAG2D);
				jump_northwest(warthog::jps3D::direction::NORTHWEST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNNORTH, jlt, warthog::dirtype::DIAG2D);
				jump_downnorth(warthog::jps3D::direction::DOWNNORTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNWEST, jlt, warthog::dirtype::DIAG2D);
				jump_downwest(warthog::jps3D::direction::DOWNWEST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & 12935234307) == 12935234307) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id - mapw * maph - mapw - 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_downsoutheast(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 6622839965184) != 6622839965184) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id - mapw * maph + mapw + 1;
				rnode_id = rnode_id - rmapw * rmaph + rmapw - 1;
				znode_id = znode_id + zmapw * zmaph + zmapw - 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				jump_south(warthog::jps3D::direction::SOUTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				jump_east(warthog::jps3D::direction::EAST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				jump_down(warthog::jps3D::direction::DOWN, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHEAST, jlt, warthog::dirtype::DIAG2D);
				jump_southeast(warthog::jps3D::direction::SOUTHEAST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNSOUTH, jlt, warthog::dirtype::DIAG2D);
				jump_downsouth(warthog::jps3D::direction::DOWNSOUTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNEAST, jlt, warthog::dirtype::DIAG2D);
				jump_downeast(warthog::jps3D::direction::DOWNEAST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & 6622839965184) == 6622839965184) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id - mapw * maph + mapw + 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_downsouthwest(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 3311419982592) != 3311419982592) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id - mapw * maph + mapw - 1;
				rnode_id = rnode_id - rmapw * rmaph - rmapw - 1;
				znode_id = znode_id - zmapw * zmaph + zmapw - 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				jump_south(warthog::jps3D::direction::SOUTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				jump_west(warthog::jps3D::direction::WEST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWN, jlt, warthog::dirtype::STRAIGHT);
				jump_down(warthog::jps3D::direction::DOWN, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHWEST, jlt, warthog::dirtype::DIAG2D);
				jump_southwest(warthog::jps3D::direction::SOUTHWEST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNSOUTH, jlt, warthog::dirtype::DIAG2D);
				jump_downsouth(warthog::jps3D::direction::DOWNSOUTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::DOWNWEST, jlt, warthog::dirtype::DIAG2D);
				jump_downwest(warthog::jps3D::direction::DOWNEAST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & 3311419982592) == 3311419982592) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id - mapw * maph + mapw - 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_upnortheast(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 434034414087833094) != 434034414087833094) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id + mapw * maph - mapw + 1;
				rnode_id = rnode_id + rmapw * rmaph + rmapw + 1;
				znode_id = znode_id + zmapw * zmaph - zmapw + 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				jump_north(warthog::jps3D::direction::NORTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				jump_east(warthog::jps3D::direction::EAST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				jump_up(warthog::jps3D::direction::UP, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHEAST, jlt, warthog::dirtype::DIAG2D);
				jump_northeast(warthog::jps3D::direction::NORTHEAST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPNORTH, jlt, warthog::dirtype::DIAG2D);
				jump_upnorth(warthog::jps3D::direction::UPNORTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPEAST, jlt, warthog::dirtype::DIAG2D);
				jump_upeast(warthog::jps3D::direction::UPEAST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & 434034414087833094) == 434034414087833094) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id + mapw * maph - mapw + 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_upnorthwest(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & 217017207043916547) != 217017207043916547) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id + mapw * maph - mapw - 1;
				rnode_id = rnode_id + rmapw * rmaph - rmapw + 1;
				znode_id = znode_id - zmapw * zmaph - zmapw + 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTH, jlt, warthog::dirtype::STRAIGHT);
				jump_north(warthog::jps3D::direction::NORTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				jump_west(warthog::jps3D::direction::WEST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				jump_up(warthog::jps3D::direction::UP, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::NORTHWEST, jlt, warthog::dirtype::DIAG2D);
				jump_northwest(warthog::jps3D::direction::NORTHWEST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPNORTH, jlt, warthog::dirtype::DIAG2D);
				jump_upnorth(warthog::jps3D::direction::UPNORTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPWEST, jlt, warthog::dirtype::DIAG2D);
				jump_upwest(warthog::jps3D::direction::UPWEST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & 217017207043916547) == 217017207043916547) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id + mapw * maph - mapw - 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_upsoutheast(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & warthog::lnum_USE_wc) != warthog::lnum_USE_wc) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id + mapw * maph + mapw + 1;
				rnode_id = rnode_id + rmapw * rmaph + rmapw - 1;
				znode_id = znode_id + zmapw * zmaph + zmapw + 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				jump_south(warthog::jps3D::direction::SOUTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::EAST, jlt, warthog::dirtype::STRAIGHT);
				jump_east(warthog::jps3D::direction::EAST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				jump_up(warthog::jps3D::direction::UP, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHEAST, jlt, warthog::dirtype::DIAG2D);
				jump_southeast(warthog::jps3D::direction::SOUTHEAST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPSOUTH, jlt, warthog::dirtype::DIAG2D);
				jump_upsouth(warthog::jps3D::direction::UPSOUTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPEAST, jlt, warthog::dirtype::DIAG2D);
				jump_upeast(warthog::jps3D::direction::UPEAST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis & warthog::lnum_USE_wc) == warthog::lnum_USE_wc) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id + mapw * maph + mapw + 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		void
		jump_upsouthwest(
				warthog::jps3D::direction d, std::vector<sn_id_t>& jpoints,
				std::vector<warthog::cost_t>& costs, warthog::jl_tracker jlt)
		{
			uint64_t num_steps = 0;
			// calculate the jump limit based on jump direction
			bounding_policy_->update_allowed_steps(d, jlt, warthog::dirtype::DIAG3D);

			warthog::cost_t jumpcost = 0;
			bool block1, block2, block3, block4, block5, block6;

			sn_id_t node_id = current_node_id_;
			sn_id_t rnode_id = current_rnode_id_;
			sn_id_t znode_id = current_znode_id_;
			uint64_t mapw = map_->width();
			uint64_t maph = map_->height();
			uint64_t zmapw = zmap_->width();
			uint64_t zmaph = zmap_->height();
			uint64_t rmapw = rmap_->width();
			uint64_t rmaph = rmap_->height();

			// first 3 bits of first 3 bytes represent a 3x3 cell of tiles
			// from the grid. node_id at centre. Assume little endian format.
			boost::multiprecision::uint128_t neis = 0;
			map_->get_neighbours(node_id, (uint8_t*)&neis);

			// early return if the first diagonal step is invalid
			// (validity of subsequent steps is checked by straight jump functions)
			if((neis & warthog::lnum_USW_wc) != warthog::lnum_USW_wc) { return; }

			while(true)
			{
				num_steps++;
				jumpcost += warthog::DBL_ROOT_THREE;
				node_id = node_id + mapw * maph + mapw - 1;
				rnode_id = rnode_id + rmapw * rmaph - rmapw - 1;
				znode_id = znode_id - zmapw * zmaph + zmapw + 1;

				// recurse in 6 canonical directions before stepping again;
				// (ensures we do not miss any optimal turning points)
                bool found_jp1, found_jp2, found_jp3, found_jp4, found_jp5, found_jp6;
                found_jp1 = found_jp2 = found_jp3 = found_jp4 = found_jp5 = found_jp6 = false;
				block1 = block2 = block3 = block4 = block5 = block6 = true;
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTH, jlt, warthog::dirtype::STRAIGHT);
				jump_south(warthog::jps3D::direction::SOUTH, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block1, found_jp1);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::WEST, jlt, warthog::dirtype::STRAIGHT);
				jump_west(warthog::jps3D::direction::WEST, node_id, jumpcost, jpoints, costs, jlt, block2, found_jp2);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UP, jlt, warthog::dirtype::STRAIGHT);
				jump_up(warthog::jps3D::direction::UP, node_id, znode_id, jumpcost, jpoints, costs, jlt, block3, found_jp3);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::SOUTHWEST, jlt, warthog::dirtype::DIAG2D);
				jump_southwest(warthog::jps3D::direction::SOUTHWEST, node_id, rnode_id, jumpcost, jpoints, costs, jlt, block4, found_jp4);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPSOUTH, jlt, warthog::dirtype::DIAG2D);
				jump_upsouth(warthog::jps3D::direction::UPSOUTH, node_id, rnode_id, znode_id, jumpcost, jpoints, costs, jlt, block5, found_jp5);
				bounding_policy_->update_allowed_steps(warthog::jps3D::direction::UPWEST, jlt, warthog::dirtype::DIAG2D);
				jump_upwest(warthog::jps3D::direction::UPWEST, node_id, znode_id, jumpcost, jpoints, costs, jlt, block6, found_jp6);

				// couldn't move in any lessor straight or diagonal; node_id is an obstacle
				if(!(block1 && block2 && block3 && block4 && block5 && block6))
				{
					node_id = warthog::INF64;
					break;
				}

                // If any of the jumps found a forced neighbour, we can end
                if(found_jp1 || found_jp2 || found_jp3 || found_jp4 || found_jp5 || found_jp6)
                {
                    num_steps++;
                    jumpcost += warthog::DBL_ROOT_THREE;
                    
                    // need to check that the next 3D step is valid
                    boost::multiprecision::uint128_t neis = 0;
                    map_->get_neighbours(node_id, (uint8_t*)&neis);
                    if((neis &  warthog::lnum_USW_wc) ==  warthog::lnum_USW_wc) // equal check (inverse of usual)
                    {
                        jpoints.push_back(node_id + mapw * maph + mapw - 1);
                        costs.push_back(jumpcost);
                    }
                    break; 
                }

				if(bounding_policy_->check_overscan_3D(num_steps))
				{
					jpoints.push_back(node_id);
					costs.push_back(jumpcost);
					break;
				}
			}
			nodes_scanned_ += num_steps;
		}

		// create a copy of the grid map which is rotated by 90 degrees clockwise.
		// this version will be used when jumping North or South.
		warthog::voxelmap*
		create_rmap()
		{
			uint64_t mapd = map_->header_depth();
			uint64_t mapw = map_->header_width();
			uint64_t maph = map_->header_height();
			uint64_t rmaph = mapw;
			uint64_t rmapw = maph;
			uint64_t rmapd = mapd;
			warthog::voxelmap* rmap = new warthog::voxelmap(rmapw, rmaph, rmapd);

			for (uint64_t z = 0; z < mapd; z++)
			{
				for(uint64_t x = 0; x < mapw; x++)
				{
					for(uint64_t y = 0; y < maph; y++)
					{
						uint64_t label = map_->get_label(map_->to_padded_id(x, y, z));
						uint64_t rx = ((rmapw-1) - y);
						uint64_t ry = x;
						uint64_t rz = z;
						uint64_t rid = rmap->to_padded_id(rx, ry, rz);
						rmap->set_label(rid, label);
					}
				}
			}

			return rmap;
		}

		// create a copy of the grid map which is rotated by 90 degrees such that the XZ plane is now the bottom of the cube
		// and is then rotated 90 degrees in the new XY plane
		// this version will be used when jumping Down or Up and North or South.
		warthog::voxelmap*
		create_zmap()
		{
			uint64_t mapd = map_->header_depth();
			uint64_t mapw = map_->header_width();
			uint64_t maph = map_->header_height();
			// we swap the map depth and width
			uint64_t zmaph = maph;
			uint64_t zmapw = mapd;
			uint64_t zmapd = mapw;
			warthog::voxelmap* zmap = new warthog::voxelmap(zmapw, zmaph, zmapd);

			for (uint64_t z = 0; z < mapd; z++)
			{
				for(uint64_t x = 0; x < mapw; x++)
				{
					for(uint64_t y = 0; y < maph; y++)
					{
						uint64_t label = map_->get_label(map_->to_padded_id(x, y, z));
						uint64_t rx = z;
						uint64_t ry = y;
						uint64_t rz = x;
						uint64_t rid = zmap->to_padded_id(rx, ry, rz);
						zmap->set_label(rid, label);
					}
				}
			}

			return zmap;
		}

		// functions to convert map indexes to rotated map indexes
		// or vice versa
		inline uint64_t
		map_id_to_rmap_id(uint64_t mapid)
		{
			if(mapid == warthog::INF64) { return mapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			map_->to_unpadded_xyz(mapid, x, y, z);
			rx = map_->header_height() - y - 1;
			ry = x;
			rz = z;
			return rmap_->to_padded_id(rx, ry, rz);
		}

		inline uint64_t
		rmap_id_to_map_id(uint64_t rmapid)
		{
			if(rmapid == warthog::INF64) { return rmapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			rmap_->to_unpadded_xyz(rmapid, rx, ry, rz);
			x = ry;
			y = rmap_->header_width() - rx - 1;
			z = rz;
			return map_->to_padded_id(x, y, z);
		}

		inline uint64_t
		map_id_to_zmap_id(uint64_t mapid)
		{
			if(mapid == warthog::INF64) { return mapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			map_->to_unpadded_xyz(mapid, x, y, z);
			rx = z;
			ry = y;
			rz = x;
			return zmap_->to_padded_id(rx, ry, rz);
		}

		inline uint64_t
		zmap_id_to_map_id(uint64_t zmapid)
		{
			if(zmapid == warthog::INF64) { return zmapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			zmap_->to_unpadded_xyz(zmapid, rx, ry, rz);
			x = rz;
			y = ry;
			z = rx;
			return map_->to_padded_id(x, y, z);
		}

		warthog::voxelmap* map_;
		warthog::voxelmap* rmap_;
		warthog::voxelmap* zmap_;

		uint64_t current_goal_id_;
		uint64_t current_rgoal_id_;
		uint64_t current_zgoal_id_;
		uint64_t current_xgoal_id_;
		uint64_t current_node_id_;
		uint64_t current_rnode_id_;
		uint64_t current_znode_id_;
		uint64_t current_xnode_id_;

		uint64_t nodes_scanned_;

		B* bounding_policy_;
};

}

#endif

