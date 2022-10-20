#ifndef WARTHOG_SEARCH_METRICS_H
#define WARTHOG_SEARCH_METRICS_H

// search/search_metrics.h
//
// A container for all the metrics that are recorded when running a search
//
// @author: dharabor
// @created: 2021-10-13
//

#include "constants.h"
#include <iostream>

namespace warthog
{

struct search_metrics
{
    search_metrics() { reset(); }

    warthog::search_metrics& 
    operator=(const warthog::search_metrics& other)
    {
        time_elapsed_nano_ = other.time_elapsed_nano_;
        jump_time_nano_ = other.jump_time_nano_;
        jump_time_nano_ = other.jump_time_nano_;
        nodes_expanded_ = other.nodes_expanded_;
        nodes_generated_ = other.nodes_generated_;
        nodes_surplus_ = other.nodes_surplus_;
        nodes_reopen_ = other.nodes_reopen_;
        heap_ops_ = other.heap_ops_;
        heap_maint_ = other.heap_maint_;
        heap_surplus_ = other.heap_surplus_;
        heap_surplus_ = other.heap_surplus_;
        lb_ = other.lb_;
        ub_ = other.ub_;
        nodes_scanned_ = other.nodes_scanned_;
        return *this;
    }

    inline void
    reset()
    {
        time_elapsed_nano_ = 0;
        jump_time_nano_ = 0;
        jump_time_nano_ = 0;
        nodes_expanded_ = 0; 
        nodes_generated_= 0;
        nodes_surplus_ = 0;
        nodes_reopen_ = 0;
        heap_ops_ = 0;
        heap_maint_ = 0;
        heap_surplus_ = 0;
        lb_ = warthog::COST_MAX;
        ub_ = warthog::COST_MAX;
        nodes_scanned_ = 0;
    }
    
    double time_elapsed_nano_;
    double jump_time_nano_;
    double jump_time_nano_;
    uint32_t nodes_expanded_;
    uint32_t nodes_generated_;
    uint32_t nodes_surplus_;
    uint32_t nodes_reopen_;
    uint32_t heap_ops_;
    uint32_t heap_maint_;
    uint32_t heap_surplus_;
    uint32_t heap_surplus_;

    // bounds established during the search
    warthog::cost_t lb_;
    warthog::cost_t ub_;

    // metrics related to Jump Point Search
    uint32_t nodes_scanned_;

    //friend std::ostream& operator<<(std::ostream& str, warthog::search_metrics& met);
};

}

std::ostream& operator<<(std::ostream& str, warthog::search_metrics& met);

#endif
