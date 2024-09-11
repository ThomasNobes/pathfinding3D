#ifndef WARTHOG_SEARCH_H
#define WARTHOG_SEARCH_H

// search.h
//
// A base class for functionality common to all
// search algorithms.
//
// @author: dharabor
// @created: 2016-02-24
//

#include "problem_instance.h"
#include "solution.h"

#include <stdint.h>
#include <stdlib.h>

namespace warthog
{

class search
{
    public:

        search() { }
        virtual ~search() { }
        
        virtual void
        get_path(warthog::problem_instance&, warthog::solution&) = 0;

        virtual void
        get_pathcost(warthog::problem_instance&, warthog::solution&) = 0;

		virtual void
		fill(std::vector<warthog::sn_id_t>, bool=false, bool update_base_map=false) { }

        virtual size_t
        mem() = 0;
};

}

#endif

