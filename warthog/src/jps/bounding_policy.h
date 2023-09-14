#ifndef WARTHOG_BOUNDING_POLICY_H
#define WARTHOG_BOUNDING_POLICY_H

// bounding_policy.h
//
// Overscanning can be detrimental to search.
// As such, we can balance performance by bounding scan.
// This can be done as a constand bound limit, such as in BJPS
// [Rabin, S., & Sturtevant, N. (2016). Combining Bounding
// Boxes and JPS to Prune Grid Pathfinding.]
// We can also employ goal-specific reasoning to bound scan
// adaptively based on deviation from the heuristic-recommended
// path, with a bound calculated as a ratio of the estimated
// distance-to-go.
//
// Theoretical details:
// [Harabor D. and Grastien A., 2011, Online Node Pruning for
// Pathfinding On Grid Maps, AAAI]
// [Nobes T. et. al., 2022, JPS in 3D, SoCS]
//
// @author: dharabor, tnobes
// @created: 10/04/2022

#include "jps3D.h"
#include "voxel_heuristic.h"

#include <stdint.h>
#include <unordered_map>

namespace warthog
{

struct jl_tracker
{
	// the current jump limit
	double jumplimit = warthog::INF32;
	// define up to three heuristic-recommended
	// directions from node n to the goal
	warthog::jps3D::direction rec_dirs[3];
	// we also track the remaining number of steps
	// to be taken in each respective direction
	uint32_t rem_steps[3];
};

class bounding_policy
{
	public:
		bounding_policy() {}
		virtual ~bounding_policy() {}

		virtual void
		reset() {}

		virtual void
		expansion_update(uint32_t current_id, uint32_t goal_id,
				warthog::jl_tracker& jlt) = 0;

		virtual void
		update_jumplimit(warthog::jps3D::direction d,
				warthog::jl_tracker& jlt, uint32_t* allowed_steps) = 0;

		virtual bool
		check_overscan_S(uint32_t steps) = 0;

		// used to avoid overhead of calculating steps
		// when using unbounded jumping
		virtual bool
		check_overscan_S(uint32_t val1, uint32_t val2) = 0;

		virtual bool
		check_overscan_2D(uint32_t steps) = 0;

		virtual bool
		check_overscan_3D(uint32_t steps) = 0;

		virtual void
		update_allowed_steps(warthog::jps3D::direction d,
				warthog::jl_tracker jlt, uint32_t* allowed_steps) = 0;

		virtual uint32_t&
		get_allowed_steps_S() = 0;

		virtual uint32_t&
		get_allowed_steps_2D() = 0;

		virtual uint32_t&
		get_allowed_steps_3D() = 0;

		virtual void
		get_search_metrics(std::unordered_map<std::string, double>& metrics) {}

};

}

#endif