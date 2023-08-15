#ifndef WARTHOG_ONLINE_JUMP_POINT_LOCATOR26C_IPRUN_H
#define WARTHOG_ONLINE_JUMP_POINT_LOCATOR26C_IPRUN_H

// online_jump_point_locator26c_iprun.h
//
// A class wrapper around some code that finds, online, jump point
// successors of an arbitrary nodes in a uniform-cost grid map.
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

class online_jump_point_locator26c_iprun
{
	public: 
		online_jump_point_locator26c_iprun(warthog::voxelmap* map, warthog::bounding_policy* jumplimit);
		~online_jump_point_locator26c_iprun();

		void
		jump(warthog::jps3D::direction d, uint32_t node_id, uint32_t goalid,
				std::vector<uint32_t>& jpoints, std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt, uint32_t& nodes_scanned);

		uint32_t 
		mem()
		{
			return sizeof(this) + 
                rmap_->mem() +
                zmap_->mem() +
                xmap_->mem();
		}

	private:

        void
		jump_north(
                warthog::jps3D::direction d,
                uint32_t node_id,
                uint32_t rnode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_south(
                warthog::jps3D::direction d,
                uint32_t node_id,
                uint32_t rnode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_east(
                warthog::jps3D::direction d,
                uint32_t node_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_west(
                warthog::jps3D::direction d,
                uint32_t node_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_down(
                warthog::jps3D::direction d,
                uint32_t node_id,
                uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
        void
		jump_up(
                warthog::jps3D::direction d,
                uint32_t node_id,
                uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
        void
		jump_northwest(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_northeast(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_southwest(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_southeast(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
        void
		jump_downnorth(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_downsouth(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_downeast(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_downwest(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
        void
		jump_upnorth(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_upsouth(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t rnode_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_upeast(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
		void
		jump_upwest(
                warthog::jps3D::direction d,
                uint32_t node_id, uint32_t znode_id,
                warthog::cost_t cost_to_nodeid,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt,
                bool& blocked);
        void
		jump_downnortheast(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_downnorthwest(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_downsoutheast(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_downsouthwest(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_upnortheast(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_upnorthwest(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_upsoutheast(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
        void
		jump_upsouthwest(
                warthog::jps3D::direction d,
                std::vector<uint32_t>& jpoints, 
				std::vector<warthog::cost_t>& costs,
                double jumplimit, warthog::jl_tracker jlt);
                
		// these versions can be passed a map parameter to
		// use when jumping. they allow switching between
		// map_ and rmap_ (a rotated counterpart).
		void
		__jump_east(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id, 
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
                double jumplimit, warthog::jl_tracker jlt,
                warthog::voxelmap* mymap);
		void
		__jump_west(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id, 
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
                double jumplimit, warthog::jl_tracker jlt,
                warthog::voxelmap* mymap);
		void
		__jump_north(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id, 
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
                double jumplimit, warthog::jl_tracker jlt,
                warthog::voxelmap* mymap);
		void
		__jump_south(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id, 
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
                double jumplimit, warthog::jl_tracker jlt,
                warthog::voxelmap* mymap);
        void
		__jump_down(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id, 
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
                double jumplimit, warthog::jl_tracker jlt,
                warthog::voxelmap* mymap);
        void
		__jump_up(warthog::jps3D::direction d,
                uint32_t node_id, uint32_t goal_id, 
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost, 
                double jumplimit, warthog::jl_tracker jlt,
                warthog::voxelmap* mymap);

        // these versions perform a single diagonal jump, returning
		// the intermediate diagonal jump point and the straight 
		// jump points that caused the jumping process to stop
		void
		__jump_northeast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, 
				uint32_t goal_id, uint32_t rgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_northwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, 
				uint32_t goal_id, uint32_t rgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_southeast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, 
				uint32_t goal_id, uint32_t rgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_southwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, 
				uint32_t goal_id, uint32_t rgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
        void
		__jump_downnorth(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_downsouth(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_downeast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& znode_id, 
				uint32_t goal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_downwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& znode_id, 
				uint32_t goal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
        void
		__jump_upnorth(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_upsouth(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_upeast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& znode_id, 
				uint32_t goal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
		void
		__jump_upwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& znode_id, 
				uint32_t goal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt, bool jl_flag,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
                uint32_t& jp3_id);
        void
		__jump_downnortheast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
		void
		__jump_downnorthwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
        void
		__jump_downsoutheast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
		void
		__jump_downsouthwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
        void
		__jump_upnortheast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
		void
		__jump_upnorthwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
        void
		__jump_upsoutheast(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
                double jumplimit, warthog::jl_tracker jlt,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
		void
		__jump_upsouthwest(
				warthog::jps3D::direction d,
                uint32_t& node_id, uint32_t& rnode_id, uint32_t& znode_id,
				uint32_t goal_id, uint32_t rgoal_id, uint32_t zgoal_id,
				uint32_t& jumpnode_id, warthog::cost_t& jumpcost,
				uint32_t& jp1_id, warthog::cost_t& jp1_cost,
				uint32_t& jp2_id, warthog::cost_t& jp2_cost,
				uint32_t& jp3_id, warthog::cost_t& jp3_cost,
				uint32_t& jp4_id, warthog::cost_t& jp4_cost,
				uint32_t& jp5_id, warthog::cost_t& jp5_cost);
		
        
        // functions to convert map indexes to rotated map indexes
        // or vice versa
		inline uint32_t
		map_id_to_rmap_id(uint32_t mapid)
		{
			if(mapid == warthog::INF32) { return mapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			map_->to_unpadded_xyz(mapid, x, y, z);
			rx = map_->header_height() - y - 1;
            ry = x;
            rz = z;
			return rmap_->to_padded_id(rx, ry, rz);
		}

		inline uint32_t
		rmap_id_to_map_id(uint32_t rmapid)
		{
			if(rmapid == warthog::INF32) { return rmapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			rmap_->to_unpadded_xyz(rmapid, rx, ry, rz);
			x = ry;
			y = rmap_->header_width() - rx - 1;
            z = rz;
			return map_->to_padded_id(x, y, z);
		}

		warthog::voxelmap*
		create_rmap();

        inline uint32_t
		map_id_to_zmap_id(uint32_t mapid)
		{
			if(mapid == warthog::INF32) { return mapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			map_->to_unpadded_xyz(mapid, x, y, z);
            rx = z;
			ry = y;
            rz = x;
			return zmap_->to_padded_id(rx, ry, rz);
		}

		inline uint32_t
		zmap_id_to_map_id(uint32_t zmapid)
		{
			if(zmapid == warthog::INF32) { return zmapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			zmap_->to_unpadded_xyz(zmapid, rx, ry, rz);
			x = rz;
			y = ry;
            z = rx;
			return map_->to_padded_id(x, y, z);
		}

        warthog::voxelmap*
        create_zmap();

        inline uint32_t
		map_id_to_xmap_id(uint32_t mapid)
		{
			if(mapid == warthog::INF32) { return mapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
			map_->to_unpadded_xyz(mapid, x, y, z);
            rx = x;
			ry = z;
            rz = y;
			return xmap_->to_padded_id(rx, ry, rz);
		}

        inline uint32_t
		xmap_id_to_map_id(uint32_t xmapid)
		{
			if(xmapid == warthog::INF32) { return xmapid; }

			uint32_t x, y, z;
			uint32_t rx, ry, rz;
		    xmap_->to_unpadded_xyz(xmapid, rx, ry, rz);
			x = rx;
			y = rz;
            z = ry;
			return map_->to_padded_id(x, y, z);	
		}

        warthog::voxelmap*
        create_xmap();

		warthog::voxelmap* map_;
		warthog::voxelmap* rmap_;
        warthog::voxelmap* zmap_;
        warthog::voxelmap* xmap_;

        uint32_t current_goal_id_;
		uint32_t current_rgoal_id_;
		uint32_t current_zgoal_id_;
		uint32_t current_xgoal_id_;
		uint32_t current_node_id_;
		uint32_t current_rnode_id_;
		uint32_t current_znode_id_;
		uint32_t current_xnode_id_;

        uint32_t nodes_scanned_;

        warthog::bounding_policy* jumplimit_;
};

}

#endif

