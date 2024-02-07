#ifndef PIPE_ROUTING_BASE_H
#define PIPE_ROUTING_BASE_H

#include "expansion_policy.h"
#include <vector>
#include <cmath>

namespace warthog
{

class piperouting
{
    public:
        piperouting(warthog::expansion_policy* expander);
        ~piperouting();

        enum bend_type
        {
            STRAIGHT = 0,   // 180 degree bend
            RIGHT = 1,      // 90 degree bend
            FACE = 2,       // 45 degree bend (2D)
            AXIAL = 3,      // double 45 degree bend (3D)
            CUSTOM = 4,     // any other angle bend
        };

        // overall feasibility check: ensures all constraints are met
        bool
        feasibility_check(std::vector<std::vector<int32_t>> paths,
                std::vector<std::vector<int32_t>> modules,
                std::vector<std::vector<int32_t>> modules_sep_dist,
                std::vector<int32_t> supports,
                std::vector<int32_t> obstacles);

        // checks that all segments along the path are do not exceed thermal flexibility constraints
        bool
        warthog::piperouting::flexibility_check(std::vector<std::vector<uint32_t>> paths,
                std::vector<uint32_t> unit_thermal_expansion);

        // calculates the thermal stress in one direction in respect to the two others
        bool
        warthog::piperouting::flexibility_constraint_check(int index,
                std::vector<std::vector<uint32_t>> segment,
                std::vector<uint32_t> start_nozzle, std::vector<uint32_t> end_nozzle,
                uint32_t thermal_expansion, uint32_t modulus_of_elasticity_,
                uint32_t external_pipe_diameter_, uint32_t allowable_stress_,
                std::vector<uint32_t> cubed_sum_of_segment_lengths);

        // checks that all nodes along the path are at least min_seperation from any module
        bool
        module_separation_check(std::vector<std::vector<int32_t>> paths,
                std::vector<std::vector<int32_t>> modules);
        
        // checks that all nodes along a path are not inside the module safety seperation distance
        bool
        min_separation_check(std::vector<std::vector<int32_t>> paths,
                std::vector<std::vector<int32_t>> modules_sep_dist);
        
        // checks that all nodes along a path do not exceed the maximum seperation distance from modules or support structures
        bool
        max_separation_check(std::vector<std::vector<int32_t>> paths,
                std::vector<std::vector<int32_t>> modules_sep_dist);

        // TODO: implementation will need to change if the modules are described by bounding boxes: then need to check between bounds
        bool
        module_overlap_check(std::vector<std::vector<int32_t>> paths,
                std::vector<std::vector<int32_t>> modules);

        bool
        min_height_check(std::vector<std::vector<int32_t>> paths);

        // ensures no path collides with another
        bool
        collision_check(std::vector<std::vector<int32_t>> paths);

        // ensures all solution paths are valid: 1) do not intersect obstacles, and 2) are real, connected paths from start to target
        bool
        solution_check(std::vector<std::vector<int32_t>> paths, std::vector<int32_t> obstacles);

        // ensures all nodes along a path do not intersect any obstacles
        bool
        obstacle_check(std::vector<int32_t> path, std::vector<int32_t> obstacles);
        
        // ensures nodes along a path are connected and take valid moves from start to target
        bool
        valid_path(std::vector<int32_t> path);

        // Total solution cost is determined by the summation of the following costs:
        //      1) Summ over: the cost of each type of pipe sregment multiplied by the length of that segment
        //      2) Summ over: the cost of each bend (angle) multiplied by the number of that type of bends across all paths
        //      3) Summ over: the cost of each support region multiplied by the number of supports
        int32_t
        get_solution_cost(std::vector<std::vector<int32_t>> paths,
                std::vector<int32_t> supports);

        int32_t
        get_cost_by_length(std::vector<std::vector<int32_t>> paths);

        int32_t
        get_seg_length(int32_t nid1, int32_t nid2);

        int32_t
        get_cost_by_bends(std::vector<std::vector<int32_t>> paths);

        warthog::piperouting::bend_type
        get_bend_type(int32_t nid1, int32_t nid2, int32_t nid3);

        int32_t
        get_cost_by_supports(std::vector<int32_t> supports);

    private:
        warthog::expansion_policy* expander_;
        
        int32_t min_height_cutoff_;                 // min height allowed for pipes to be near the ground

        std::vector<int32_t> costs_by_length;       // pipe segment length
        std::vector<int32_t> costs_by_bend;         // bend angle (type)
};

}

#endif // PIPE_ROUTING_BASE_H
