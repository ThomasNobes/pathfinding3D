#ifndef WARTHOG_VOXELMAP_EXPANSION_POLICY_H
#define WARTHOG_VOXELMAP_EXPANSION_POLICY_H

// voxelmap_expansion_policy.h
//
// An ExpansionPolicy for cubic uniform-cost voxel grids
//
// @author: dharabor, tnobes
// @created: 10/04/2022
//

#include "expansion_policy.h"
#include "voxelmap.h"
#include "search_node.h"

#include <memory>

namespace warthog
{

class voxelmap_expansion_policy : public expansion_policy
{
	public:
		voxelmap_expansion_policy(warthog::voxelmap* map, bool rectilinear = false);
		virtual ~voxelmap_expansion_policy() { }

		virtual void
		expand(warthog::search_node*, warthog::problem_instance*);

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
            out
                << "(" << x << ", " << y << ")...";
            n->print(out);
        }

		virtual warthog::search_node*
		generate_start_node(warthog::problem_instance* pi);

		virtual warthog::search_node*
		generate_target_node(warthog::problem_instance* pi);

		virtual size_t
		mem();

	private:
		warthog::voxelmap* map_;
		bool rectilinear_;

};

}

#endif
