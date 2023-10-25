#ifndef WARTHOG_JPS2PLUS_EXPANSION_POLICY_H
#define WARTHOG_JPS2PLUS_EXPANSION_POLICY_H

// jps2plus_expansion_policy.h
//
// An experimental variation of warthog::jps_expansion_policy,
// this version is designed for efficient offline jps.
//
// @author: dharabor
// @created: 06/01/2010

#include "expansion_policy.h"
#include "gridmap.h"
#include "helpers.h"
#include "jps.h"
#include "offline_jump_point_locator2.h"
#include "problem_instance.h"
#include "search_node.h"

#include "stdint.h"

namespace warthog
{

class jps2plus_expansion_policy : public expansion_policy
{
	public:
		jps2plus_expansion_policy(warthog::gridmap* map);
		virtual ~jps2plus_expansion_policy();

		virtual void 
		expand(warthog::search_node*, warthog::problem_instance*);

		virtual inline size_t
		mem()
		{
			return 
                expansion_policy::mem() + 
                sizeof(*this) + 
                map_->mem() + jpl_->mem();
		}

        uint32_t
        get_state(warthog::sn_id_t nid)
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

	private:
		warthog::gridmap* map_;
		offline_jump_point_locator2* jpl_;
		std::vector<double> costs_;
		std::vector<uint32_t> jp_ids_;
};

}

#endif

