#ifndef PRIORITISED_PLANNING_H
#define PRIORITISED_PLANNING_H

// priortised_planning.h
//
// A* implementation that allows arbitrary combinations of
// (weighted) heuristic functions and node expansion policies.
// This implementation uses a binary heap for the open_ list
// and a bit array for the closed_ list.
//
// TODO: is it better to store a separate closed list and ungenerate nodes
// or use more memory and not ungenerate until the end of search??
// 32bytes vs... whatever unordered_map overhead is a two integer key/value pair
//
// @author: dharabor, tnobes, jfilippi
// @created: 21/08/2012
//

#include "cpool.h"
#include "search/dummy_listener.h"
#include "pqueue.h"
#include "hotqueue.h"
#include "problem_instance.h"
#include "gridmap.h"
#include "search.h"
#include "search_node.h"
#include "plan.h"
#include "solution.h"
#include "timer.h"

#include <functional>
#include <iostream>
#include <memory>
#include <vector>

namespace warthog
{

// H is a heuristic function
// E is an expansion policy
template< class H,
		  class E,
		  class Q = warthog::pqueue_min,
          class D = warthog::gridmap,
		  class L = warthog::dummy_listener >
class prioritised_planning: public warthog::search
{
	public:
		prioritised_planning(H* heuristic, E* expander, Q* queue, D* domain, L* listener = 0) :
            heuristic_(heuristic), expander_(expander), open_(queue),
            domain_(domain), listener_(listener)
        {
            // initialise and store an instance of flexible astar for low-level search
            warthog::flexible_astar<H, E, Q>
                astar(&heuristic, &expander, &open);
            search_ = astar;
		}

		virtual ~prioritised_planning() {}

		virtual void
		get_pathcost(
				warthog::problem_instance& pi, warthog::solution& sol)
		{
            ;
        }

		virtual void
		get_path(warthog::problem_instance& pi, warthog::solution& sol)
		{
            // clear previous plan
            plan_.clear();
            
		}

		void
		fill(std::vector<warthog::sn_id_t> node_ids, bool free=false, bool update_base_map=false) { expander_->fill(node_ids); }

		virtual inline size_t
		mem()
		{
			size_t bytes =
				// memory for the priority quete
				open_->mem() +
				// gridmap size and other stuff needed to expand nodes
				expander_->mem() +
				// heuristic uses some memory too
				heuristic_->mem() +
                // search has its own memory as well
                search_.mem() +
				// misc
				sizeof(*this);
			return bytes;
		}


	private:
		H* heuristic_;
		E* expander_;
		Q* open_;
		L* listener_;
        warthog::fexible_astar<H, E, Q, L> search_;
		warthog::mapf::plan plan_;

		// no copy ctor
		prioritised_planning(const prioritised_planning& other) { }
		prioritised_planning&
		operator=(const prioritised_planning& other) { return *this; }

		warthog::search_node*
		search(warthog::problem_instance* pi, warthog::solution* sol)
		{
			// simply loop over Astar search
		}
};

}

#endif
