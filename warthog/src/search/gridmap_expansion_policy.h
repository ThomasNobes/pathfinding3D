#ifndef WARTHOG_GRIDMAP_EXPANSION_POLICY_H
#define WARTHOG_GRIDMAP_EXPANSION_POLICY_H

// gridmap_expansion_policy.h
//
// An ExpansionPolicy for square uniform-cost grids.
// Supports octile movement and manhattan movement.
//
// In the case where diagonal moves are allowed
// corner-cutting is forbidden.
// i.e. 
//
// ab
// cd
//
// the move c -> b is only permitted if both 'a' and 'd'
// are traversable.
//
// @author: dharabor
// @created: 28/10/2010
//

#include "expansion_policy.h"
#include "gridmap.h"
#include "problem_instance.h"
#include "search_node.h"

#include <memory>

namespace warthog
{

class gridmap_expansion_policy : public expansion_policy
{
	public:
		gridmap_expansion_policy(warthog::gridmap* map, bool manhattan = false);
		virtual ~gridmap_expansion_policy() { }

		virtual void 
		expand(warthog::search_node*, warthog::problem_instance*);

        virtual uint32_t
        get_state(sn_id_t nid)
        {
            return map_->to_unpadded_id((uint32_t)nid);
        }

		void
		print_node(warthog::search_node* n, std::ostream& out)
		{
			int32_t x, y;
            map_->to_unpadded_xy((uint32_t)n->get_id(), (uint32_t&)x, (uint32_t&)y);
            out << "(" << x << ", " << y << ")...";
        }

        virtual warthog::search_node* 
        generate_start_node(warthog::problem_instance* pi);

        virtual warthog::search_node*
        generate_target_node(warthog::problem_instance* pi);

		virtual size_t
		mem();
	
	private:
		warthog::gridmap* map_;
        bool manhattan_;
};

}

#endif

