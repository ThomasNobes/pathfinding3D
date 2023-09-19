#ifndef WARTHOG_JPSPLUS_EXPANSION_POLICY_H
#define WARTHOG_JPSPLUS_EXPANSION_POLICY_H

// jpsplus_expansion_policy.h
//
// JPS+ is Jump Point Search together with a preprocessed database
// that stores all jump points for every node.
//
// Theoretical details:
// [Harabor and Grastien, 2012, The JPS Pathfinding System, SoCS]
//
// @author: dharabor
// @created: 05/05/2012

#include "expansion_policy.h"
#include "gridmap.h"
#include "helpers.h"
#include "jps.h"
#include "offline_jump_point_locator.h"
#include "problem_instance.h"
#include "search_node.h"

#include "stdint.h"

namespace warthog
{

class jpsplus_expansion_policy : public expansion_policy
{
    public:
        jpsplus_expansion_policy(warthog::gridmap* map);
        virtual ~jpsplus_expansion_policy();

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

        virtual void
        get_xy(warthog::sn_id_t node_id, int32_t& x, int32_t& y);

        virtual void
        get_xyz(warthog::sn_id_t node_id, int32_t& x, int32_t& y, int32_t& z) { }

        void
        print_node(warthog::search_node* n, std::ostream& out)
        {
            int32_t x, y;
            get_xy(n->get_id(), x, y);
            out
                << "(" << x << ", " << y << ")...";
            n->print(out);
        }

        virtual warthog::search_node*
        generate_start_node(warthog::problem_instance* pi);

        virtual warthog::search_node*
        generate_target_node(warthog::problem_instance* pi);

    private:
        warthog::gridmap* map_;
        offline_jump_point_locator* jpl_;
};

}

#endif

