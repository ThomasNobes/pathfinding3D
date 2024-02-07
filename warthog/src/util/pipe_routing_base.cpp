#include "pipe_routing_base.h"

warthog::piperouting::piperouting(warthog::expansion_policy* expander):
        expander_(expander) {}

// overall feasibility check: ensures all constraints are met
bool
warthog::piperouting::feasibility_check(std::vector<std::vector<int32_t>> paths,
        std::vector<std::vector<int32_t>> modules,
        std::vector<std::vector<int32_t>> modules_sep_dist,
        std::vector<int32_t> supports,
        std::vector<int32_t> obstacles)
{
    return
        // Do we exceed min/max seperation from modules?
        module_separation_check(paths, modules) &&
        // Do we overlap any modules or support regions?
        module_overlap_check(paths, modules) &&
        // Do we exceed min height?
        min_height_check(paths) &&
        // Do we avoid collisions?
        collision_check(paths) &&
        // Do all pipes have a path?
        solution_check(paths, obstacles) &&
        // Do we meet flexibility constraints (thermal expansion)
        flexibility_check(paths);
}

// checks that all segments along the path are do not exceed thermal flexibility constraints
bool
warthog::piperouting::flexibility_check(std::vector<std::vector<std::vector<uint32_t>>> paths,
        std::vector<uint32_t> unit_thermal_expansion)
{
    for (int i = 0; i < paths.size(); i++)
    {
        // fills segments with the corresponding segments along a path in the x, y, z directions
        std::vector<std::vector<std::vector<uint32_t>>> segments = get_segments(paths[i]);
        
        // TODO: segments need to be in XYZ coords and make sense and ewe need to calculate cubed lengths
        
        std::vector<uint32_t> start_nozzle = paths[i][0];
        std::vector<uint32_t> end_nozzle = paths[i][paths[i].size()-1];
        for (int j = 0; j < segments.size(); j++)
        {
            uint32_t current_stress, segment_length, thermal_expansion, distance_of_fixed_points;

            // model constants
            uint32_t modulus_of_elasticity_, external_pipe_diameter_, allowable_stress_;

            // checks that the segment does not exceed the flexibility constraint
            for (int k = 0; k < 3; k++)
            {
                // calculate constants
                distance_of_fixed_points = std::abs(start_nozzle[k] - end_nozzle[k]);
                thermal_expansion = unit_thermal_expansion[i] * distance_of_fixed_points;

                if (!flexibility_constraint_check(k, segments[j], 
                        start_nozzle, end_nozzle, thermal_expansion,
                        modulus_of_elasticity_, external_pipe_diameter_,
                        allowable_stress_, cubed_segment_lengths))
                {
                    return false;
                }
            }
        }
    }
    return true;
}

// calculates the thermal stress in one direction in respect to the two others
bool
warthog::piperouting::flexibility_constraint_check(int index, std::vector<std::vector<uint32_t>> segment,
        std::vector<uint32_t> start_nozzle, std::vector<uint32_t> end_nozzle,
        uint32_t thermal_expansion, uint32_t modulus_of_elasticity_,
        uint32_t external_pipe_diameter_, uint32_t allowable_stress_,
        std::vector<uint32_t> cubed_sum_of_segment_lengths)
{    
    uint32_t segment_length = std::abs(segment[index][0] - segment[index][1]);
    uint32_t kappa = thermal_expansion * modulus_of_elasticity_ * external_pipe_diameter_ / allowable_stress_ / 48;
    uint32_t current_stress = kappa * segment_length;
    return current_stress <= cubed_sum_of_segment_lengths[(index + 1) % 3]
            + cubed_sum_of_segment_lengths[(index + 2) % 3];
}

// checks that all nodes along the path are at least min_seperation from any module
bool
warthog::piperouting::module_separation_check(std::vector<std::vector<int32_t>> paths,
        std::vector<std::vector<int32_t>> modules)
{
    // TODO:
}

// checks that all nodes along a path are not inside the module safety seperation distance
bool
warthog::piperouting::min_separation_check(std::vector<std::vector<int32_t>> paths,
        std::vector<std::vector<int32_t>> modules_sep_dist)
{
    // TODO:
}

// checks that all nodes along a path do not exceed the maximum seperation distance from modules or support structures
bool
warthog::piperouting::max_separation_check(std::vector<std::vector<int32_t>> paths,
        std::vector<std::vector<int32_t>> modules_sep_dist)
{
    //TODO:
}

// TODO: implementation will need to change if the modules are described by bounding boxes: then need to check between bounds
bool
warthog::piperouting::module_overlap_check(std::vector<std::vector<int32_t>> paths,
        std::vector<std::vector<int32_t>> modules)
{
    for(int i = 0; i < paths.size(); i++)
    {
        for(int j = 0; j < paths[i].size(); j++)
        {
            for(int k = 0; k < modules.size(); k++)
            {
                if(std::find(modules[k].begin(), modules[k].end(), paths[i][j]) != modules[k].end())
                {
                    return false;
                }
            }
        }
    }
    return true;
}

bool
warthog::piperouting::min_height_check(std::vector<std::vector<int32_t>> paths)
{
    for(int i = 0; i < paths.size(); i++)
    {
        for(int j = 0; j < paths[i].size(); j++)
        {
            int32_t x, y, z;
            expander_->get_xyz(paths[i][j], x, y, z);
            if(z < min_height_cutoff_)
            {
                return false;
            }
        }
    }
    return true;
}

// ensures no path collides with another
bool
warthog::piperouting::collision_check(std::vector<std::vector<int32_t>> paths)
{
    // TODO: implement, will need to fill-in paths (or assume filled)
    return true;
}

// ensures all solution paths are valid: 1) do not intersect obstacles, and 2) are real, connected paths from start to target
bool
warthog::piperouting::solution_check(std::vector<std::vector<int32_t>> paths, std::vector<int32_t> obstacles)
{
    for(int i = 0; i < paths.size(); i++)
    {
        if(!obstacle_check(paths[i], obstacles)) { return false; }
        if(!valid_path(paths[i])) { return false; }
    }
    return true;
}

// ensures all nodes along a path do not intersect any obstacles
bool
 warthog::piperouting::obstacle_check(std::vector<int32_t> path, std::vector<int32_t> obstacles)
{
    if(!(path.size() > 1)) { return false; }
    for(int i = 0; i < path.size(); i++)
    {
        if(std::find(obstacles.begin(), obstacles.end(), path[i]) != obstacles.end())
        {
            return false;
        }
    }
    return true;
}

// ensures nodes along a path are connected and take valid moves from start to target
bool
warthog::piperouting::valid_path(std::vector<int32_t> path)
{
    if(!(path.size() > 1)) { return false; }
    if(path[0] != expander_->get_start_id()) { return false; }
    if(path[path.size()] != expander_->get_goal_id()) { return false; }
    // for(int i = 0; i < path.size()-1; i++)
    // {
    //     if(!valid_move(path[i], path[i+1]))
    //     {
    //         return false;
    //     }
    // }
    return true;
}

// Total solution cost is determined by the summation of the following costs:
//      1) Summ over: the cost of each type of pipe sregment multiplied by the length of that segment
//      2) Summ over: the cost of each bend (angle) multiplied by the number of that type of bends across all paths
//      3) Summ over: the cost of each support region multiplied by the number of supports
int32_t
warthog::piperouting::get_solution_cost(std::vector<std::vector<int32_t>> paths,
        std::vector<int32_t> supports)
{
    return get_cost_by_length(paths) +
            get_cost_by_bends(paths) +
            get_cost_by_supports(supports);
}

int32_t
warthog::piperouting::get_cost_by_length(std::vector<std::vector<int32_t>> paths)
{
    int32_t cost = 0;
    // Loop through each pipe's path in the solution
    for(int i = 0; i < paths.size(); i++)
    {
        // Loop through each segment along the path and add the cost of that segment to the total cost
        for(int j = 0; j < paths[i].size()-1; j++)
        {
            cost += costs_by_length[get_seg_length(paths[i][j], paths[i][j+1])];
        }
    }
    return cost;
}

int32_t
warthog::piperouting::get_seg_length(int32_t nid1, int32_t nid2)
{
    int32_t x1, y1, z1, x2, y2, z2;
    expander_->get_xyz(nid1, x1, y1, z1);
    expander_->get_xyz(nid2, x2, y2, z2);
    return std::ceil(abs(x1-x2) + abs(y1-y2) + abs(z1-z2));
}

int32_t
warthog::piperouting::get_cost_by_bends(std::vector<std::vector<int32_t>> paths)
{
    int32_t cost = 0;
    // Loop through each pipe's path in the solution
    for(int i = 0; i < paths.size(); i++)
    {
        // Loop through each segment along the path and add the cost of that segment to the total cost
        for(int j = 0; j < paths[i].size()-2; j++)
        {
            cost += costs_by_bend[get_bend_type(paths[i][j], paths[i][j+1], paths[i][j+2])];
        }
    }
    return cost;
}

warthog::piperouting::bend_type
warthog::piperouting::get_bend_type(int32_t nid1, int32_t nid2, int32_t nid3)
{
    int32_t x1, y1, z1, x2, y2, z2, x3, y3, z3;
    expander_->get_xyz(nid1, x1, y1, z1);
    expander_->get_xyz(nid2, x2, y2, z2);
    expander_->get_xyz(nid3, x3, y3, z3);
    if(x1 == x2 && x2 == x3)
    {
        return warthog::piperouting::bend_type::STRAIGHT;
    }
    else if(y1 == y2 && y2 == y3)
    {
        return warthog::piperouting::bend_type::STRAIGHT;
    }
    else if(z1 == z2 && z2 == z3)
    {
        return warthog::piperouting::bend_type::STRAIGHT;
    }
    else if(x1 == x2 && y2 == y3)
    {
        return warthog::piperouting::bend_type::RIGHT;
    }
    else if(y1 == y2 && x2 == x3)
    {
        return warthog::piperouting::bend_type::RIGHT;
    }
    else if(x1 == x2 && z2 == z3)
    {
        return warthog::piperouting::bend_type::RIGHT;
    }
    else if(z1 == z2 && x2 == x3)
    {
        return warthog::piperouting::bend_type::RIGHT;
    }
    else if(y1 == y2 && z2 == z3)
    {
        return warthog::piperouting::bend_type::RIGHT;
    }
    else if(z1 == z2 && y2 == y3)
    {
        return warthog::piperouting::bend_type::RIGHT;
    }
    else if(x1 == x2 && y2 == y3 && z1 == z3)
    {
        return warthog::piperouting::bend_type::FACE;
    }
    else if(x1 == x2 && y2 == y3 && z1 != z3)
    {
        return warthog::piperouting::bend_type::AXIAL;
    }
    else if(x1 == x2 && y2 != y3 && z1 == z3)
    {
        return warthog::piperouting::bend_type::AXIAL;
    }
    else if(x1 != x2 && y2 == y3 && z1 == z3)
    {
        return warthog::piperouting::bend_type::AXIAL;
    }
    else
    {
        return warthog::piperouting::bend_type::CUSTOM;
    }
}

int32_t
warthog::piperouting::get_cost_by_supports(std::vector<int32_t> supports)
{
    return std::accumulate(supports.begin(), supports.end(), 0);
}

