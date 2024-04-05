#include "pipe_routing_base.h"

warthog::piperouting::piperouting(warthog::expansion_policy* expander, warthog::voxelmap* support_map)
        : expander_(expander), support_map_(support_map) { }

// overall feasibility check: ensures all constraints are met
bool
warthog::piperouting::feasibility_check(
        std::vector<std::vector<int32_t>> modules,
        std::vector<std::vector<int32_t>> modules_sep_dist,
        std::vector<int32_t> supports,
        std::vector<int32_t> obstacles,
        uint32_t& num_unsupported_bends,
        std::vector<std::tuple<uint32_t, uint32_t>>& unsupported_bend_ids)
{
    return
        // Do we exceed minimum safety distances?
        min_separation_check(modules) &&
        // Are all bends supported?
        supported_bends_check(num_unsupported_bends,
                unsupported_bend_ids) &&
        // Do we exceed min height?
        min_height_check() &&
        // Do we avoid collisions?
        collision_check() &&
        // Do all pipes have a path?
        solution_check(obstacles) &&
        // Do we meet flexibility constraints (thermal expansion)
        flexibility_check();
}

// used for adding touch points to the solution
std::vector<warthog::sn_id_t>
warthog::piperouting::add_touch_points(std::vector<warthog::sn_id_t> path, uint32_t start_touch, uint32_t end_touch)
{
    path.insert(path.begin(), (warthog::sn_id_t)start_touch);
    path.push_back((warthog::sn_id_t)end_touch);
    return path;
}

// converts a full path to a list of bend nodes
std::vector<uint32_t>
warthog::piperouting::path_to_bends(std::vector<uint32_t> path)
{
    if(path.size() == 0) { return {}; }
    std::vector<uint32_t> bends = {};
    bends.push_back(path[0]); // add the start nozzle location
    // loop through the path and add a bend when the direction changes
    int i = 0; int j = 1;
    while(i < path.size() && j < path.size()-1)
    {
        // compute the direction of travel from node i to node j
        warthog::jps3D::direction dir = compute_direction(path[i], path[j]);
        // if the direction changes, add a bend
        if(dir != compute_direction(path[j], path[j+1]))
        {
            bends.push_back(path[j]);
            i = j;
        }
        j++;
    }   
    // add the end nozzle location
    bends.push_back(path[path.size()-1]);
    return bends;
}

// checks that all segments along the path are do not exceed thermal flexibility constraints
bool
warthog::piperouting::flexibility_check()
{
    std::vector<std::vector<double>> delta_xyz;
    std::vector<double> delta_max;              // max deflection in an axis so far
    std::vector<double> deltaUB;                // delta_bar = max(delta_x, delta_y, delta_z)
    std::vector<double> aS_E;                   // actual max stress allowed for each segment
    std::vector<double> thermal_expansion;      // thermal expansion in each axis (converted to ft)

    int num_fails = 0;
    flex_anal_metrics_.clear();                 // reset all flexibility metrics

    for (int inst = 0; inst < paths_xyz_.size(); inst++)
    {
        if(paths_xyz_[inst].size() == 0) { continue; }
        // fills segments with the corresponding segments along a path in the x, y, z directions
        std::vector<warthog::pipe_segment> segments = get_segment_lengths(paths_xyz_[inst], external_pipe_diameters_[inst]);
        int num_segments = segments.size();

        // calculates the sum of the lengths of the segments in each direction (x, y, z = 0, 1, 2)
        std::vector<double> cubed_sum_of_segment_lengths(3, 0.0);
        for (int i = 0; i < num_segments; i++)
        {
            cubed_sum_of_segment_lengths[segments[i].axis] += pow(segments[i].length, 3.0);
        }

        std::vector<uint32_t> path_start = paths_xyz_[inst].front();    // start nozzle
        std::vector<uint32_t> path_end = paths_xyz_[inst].back();       // end nozzle

        thermal_expansion.resize(3);
        for(int axis=0; axis < 3; axis++)
        {
            thermal_expansion[axis] = unit_thermal_expansion_[inst] * (1.0/dMmPerFt_) * fabs((int32_t)path_start[axis] - (int32_t)path_end[axis]);
        }

        delta_xyz.resize(num_segments);
        delta_max.clear();
        delta_max.resize(num_segments);
        deltaUB.resize(num_segments);
        aS_E.resize(num_segments);
        double max_stress = -1e100;

        for(int seg=0; seg < num_segments; seg++)
        {
            delta_xyz[seg].resize(3);
            for(int axis=3; axis--;)
            {
                if(axis == segments[seg].axis && segments[seg].length != 0)   // skip this coord (Length must be nonzero)
                // if(axis == segments[seg].axis)   // skip this coord (Length must be nonzero)
                {
                    continue;
                }
                delta_xyz[seg][axis] = pow(segments[seg].length, 3.0) * thermal_expansion[axis] / (cubed_sum_of_segment_lengths[(segments[seg].axis + 1) % 3] + cubed_sum_of_segment_lengths[(segments[seg].axis + 2) % 3]);
                if(delta_xyz[seg][axis] > delta_max[seg])
                {
                    delta_max[seg] = delta_xyz[seg][axis];
                }
            }
            // deltaUB[seg] = 48 * pow(segments[seg].length, 2) * allowable_stress_[inst] / modulus_of_elasticity_[inst] / (external_pipe_diameters_[inst] * dMmPer10Cm_ / dMmPerIn_); // note that we want to convert diameter to inches
            deltaUB[seg] = 48.0 * pow(segments[seg].length, 2.0) * allowable_stress_[inst] / modulus_of_elasticity_[inst] / ((1.0/dMmPerIn_) * external_pipe_diameters_[inst]); // assume that the diameters were read from .pipes in mm
            if(delta_max[seg]/deltaUB[seg] > max_stress)
            {
                max_stress = delta_max[seg]/deltaUB[seg];
            }
            aS_E[seg] = allowable_stress_[inst] * delta_max[seg] / deltaUB[seg];
            if(delta_max[seg]/deltaUB[seg] > 1)
            {
                num_fails++;
                flex_anal_metrics_.failed_segments.push_back(std::tuple(segments[seg],
                        inst, seg, segments[seg].start, segments[seg].end, aS_E[seg],
                        allowable_stress_[inst], deltaUB[seg], delta_max[seg]/deltaUB[seg]));
            }
            flex_anal_metrics_.segments.push_back(std::tuple(segments[seg],
                        inst, seg, segments[seg].start, segments[seg].end, aS_E[seg],
                        allowable_stress_[inst], deltaUB[seg], delta_max[seg]/deltaUB[seg]));
        }
        flex_anal_metrics_.max_stress = max_stress;
    }
    return num_fails == 0;
}

// collects segment lengths from each segment along a path, stores them separately in the x, y, z directions
std::vector<warthog::pipe_segment>
warthog::piperouting::get_segment_lengths(std::vector<std::vector<uint32_t>> path, double diameter)
{
    std::vector<warthog::pipe_segment> segments;
    segments.resize(path.size()-1);
    for (int i = 0; i < path.size()-1; i++)
    {
        warthog::jps3D::direction dir = compute_direction_xyz(path[i], path[i+1]);
        warthog::pipe_segment segment;
        segment.start = path[i];
        segment.end = path[i+1];
        segment.diameter = diameter;

        uint32_t x1, y1, z1, x2, y2, z2;
        x1 = segment.start[0]; y1 = segment.start[1]; z1 = segment.start[2];
        x2 = segment.end[0]; y2 = segment.end[1]; z2 = segment.end[2];

        if(dir == warthog::jps3D::direction::EAST || dir == warthog::jps3D::direction::WEST)
        {   
            segment.length = std::fabs((int32_t)x2 - (int32_t)x1);
            segment.axis = 0;
        }
        else if(dir == warthog::jps3D::direction::NORTH || dir == warthog::jps3D::direction::SOUTH)
        {
            segment.length = std::fabs((int32_t)y2 - (int32_t)y1);
            segment.axis = 1;
        }
        else if(dir == warthog::jps3D::direction::UP || dir == warthog::jps3D::direction::DOWN)
        {
            segment.length = std::fabs((int32_t)z2 - (int32_t)z1);
            segment.axis = 2;
        }
        else
        {
            std::cerr << "Invalid direction: " << dir << std::endl;
            exit(0);
        }
        segment.voxlength = segment.length;
        segment.length = (1.0/dMmPerFt_) * segment.length;
        segments[i] = segment;
    }
    return segments;
}

// calculates the thermal stress in one direction in respect to the two others
bool
warthog::piperouting::flexibility_constraint_check(int axis,
        warthog::pipe_segment segment, 
        uint32_t start_nozzle, uint32_t end_nozzle,
        float thermal_expansion, uint32_t tau,
        std::vector<uint32_t> cubed_sum_of_segment_lengths)
{
    uint32_t current_deflection = pow(segment.length, 3) * thermal_expansion / (cubed_sum_of_segment_lengths[(axis + 1) % 3] + cubed_sum_of_segment_lengths[(axis + 2) % 3]);
    bool overstressed = current_deflection > tau;
    // if(overstressed) { flex_anal_metrics_.failed_segments.push_back(std::tuple(0,0, segment.start, segment.end,0,0,0)); } // TODO: replace 0 with segment ID (not currently accessible here)
    std::cout << "seg length = " << segment.length << ", current_stress = " << current_deflection << " / " << (int32_t)cubed_sum_of_segment_lengths[(axis + 1) % 3] + (int32_t)cubed_sum_of_segment_lengths[(axis + 2) % 3] << ", overstressed = " << overstressed << std::endl;
    return !overstressed;
}

// checks that all nodes along a path are not inside the module safety seperation distance
bool
warthog::piperouting::min_separation_check(
        std::vector<std::vector<int32_t>> modules_sep_dist)
{
    // TODO:
    return true;
}

// checks that all nodes along a path do not exceed the maximum seperation distance from modules or support structures
bool
warthog::piperouting::supported_bends_check(uint32_t& num_unsupported_bends,
        std::vector<std::tuple<uint32_t, uint32_t>>& unsupported_bend_ids)
{
    bool flag = true;
    // for each pipe in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        // for each bend (jump point) along the path
        for(int j = 0; j < paths_[inst].size(); j++)
        {
            // verify the bend is supported by a module or support structure (or close to the ground)
            if(!support_map_->get_label(paths_[inst][j]))
            {
                flag = false;
                num_unsupported_bends++;
                unsupported_bend_ids.push_back({inst, j});
            }
        }
    }
    return flag;
}

// TODO: implementation will need to change if the modules are described by bounding boxes: then need to check between bounds
bool
warthog::piperouting::module_overlap_check(std::vector<std::vector<int32_t>> modules)
{
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        for(int j = 0; j < paths_[inst].size(); j++)
        {
            for(int k = 0; k < modules.size(); k++)
            {
                if(std::find(modules[k].begin(), modules[k].end(), paths_[inst][j]) != modules[k].end())
                {
                    return false;
                }
            }
        }
    }
    return true;
}

bool
warthog::piperouting::min_height_check()
{
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        for(int j = 0; j < paths_[inst].size(); j++)
        {
            int32_t x, y, z;
            expander_->get_xyz(paths_[inst][j], x, y, z);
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
warthog::piperouting::collision_check()
{
    // TODO: implement, will need to fill-in paths (or assume filled)
    return true;
}

// ensures all solution paths are valid: 1) do not intersect obstacles, and 2) are real, connected paths from start to target
bool
warthog::piperouting::solution_check(std::vector<int32_t> obstacles)
{
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        if(!obstacle_check(paths_[inst], obstacles)) { return false; }
        if(!valid_path(paths_[inst])) { return false; }
    }
    return true;
}

// ensures all nodes along a path do not intersect any obstacles
bool
 warthog::piperouting::obstacle_check(std::vector<uint32_t> path, std::vector<int32_t> obstacles)
{
    if(!(path.size() > 1)) { return false; }
    for(int inst = 0; inst < path.size(); inst++)
    {
        if(std::find(obstacles.begin(), obstacles.end(), path[inst]) != obstacles.end())
        {
            return false;
        }
    }
    return true;
}

// ensures nodes along a path are connected and take valid moves from start to target
bool
warthog::piperouting::valid_path(std::vector<uint32_t> path)
{
    if(!(path.size() > 1)) { return false; }
    // if(path[0] != expander_->get_start_id()) { return false; }
    // if(path[path.size()] != expander_->is_target()) { return false; }
    // for(int inst = 0; inst < path.size()-1; inst++)
    // {
    //     if(!valid_move(path[inst], path[inst+1]))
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
warthog::piperouting::get_solution_cost(std::vector<int32_t> supports)
{
    return get_cost_by_length() +
            get_cost_by_bends() +
            get_cost_by_supports(supports);
}

int32_t
warthog::piperouting::get_cost_by_length()
{
    int32_t cost = 0;
    // Loop through each pipe's path in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        // Loop through each segment along the path and add the cost of that segment to the total cost
        for(int j = 0; j < paths_[inst].size()-1; j++)
        {
            cost += costs_by_length[get_seg_length(paths_[inst][j], paths_[inst][j+1])];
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
warthog::piperouting::get_cost_by_bends()
{
    int32_t cost = 0;
    // Loop through each pipe's path in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        // Loop through each segment along the path and add the cost of that segment to the total cost
        for(int j = 1; j < paths_[inst].size()-1; j++)
        {
            cost += costs_by_bend[get_bend_type(paths_[inst][j-1], paths_[inst][j], paths_[inst][j+1])] * 
                    costs_by_support[get_support_type(paths_[inst][j])];
        }
    }
    return cost;
}

warthog::piperouting::support_type
warthog::piperouting::get_support_type(uint32_t nid)
{
    if(free_support_map_->get_label(nid)) { return warthog::piperouting::support_type::FREE; }
    else if(support_map_->get_label(nid)) { return warthog::piperouting::support_type::SUPP; }
    return warthog::piperouting::support_type::UNSUPP;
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


// computes the direction of travel; from a node n1 to a node n2.
warthog::jps3D::direction
warthog::piperouting::compute_direction(uint32_t n1_id, uint32_t n2_id)
{
    if(n1_id == warthog::GRID_ID_MAX) { return warthog::jps3D::NONE; }

    int32_t x, y, z, x2, y2, z2;
    warthog::helpers::index_to_xyz(n1_id, support_map_->width(), support_map_->height(), x, y, z);
    warthog::helpers::index_to_xyz(n2_id, support_map_->width(), support_map_->height(), x2, y2, z2);
    warthog::jps3D::direction dir = warthog::jps3D::NONE;

    if(z2 == z)
    {
        if(y2 == y)
        {
            if(x2 > x)
            {
                dir = warthog::jps3D::EAST;
            }
            else
            {
                dir = warthog::jps3D::WEST;
            }
        }
        else if(y2 < y)
        {
            dir = warthog::jps3D::NORTH;
        }
        else // y2 > y
        {
            dir = warthog::jps3D::SOUTH;
        }
    }
    else if(z2 < z)
    {
        dir = warthog::jps3D::DOWN;
    }
    else // z2 > z
    {
        dir = warthog::jps3D::UP;
    }
    assert(dir != warthog::jps3D::NONE);
    return dir;
}

// computes the direction of travel; from a node n1 to a node n2.
warthog::jps3D::direction
warthog::piperouting::compute_direction_xyz(std::vector<uint32_t> n1_id, std::vector<uint32_t> n2_id)
{
    // if(n1_id == warthog::GRID_ID_MAX) { return warthog::jps3D::NONE; }

    int32_t x, y, z, x2, y2, z2;
    x = n1_id[0]; y = n1_id[1]; z = n1_id[2];
    x2 = n2_id[0]; y2 = n2_id[1]; z2 = n2_id[2];
    warthog::jps3D::direction dir = warthog::jps3D::NONE;

    if(z2 == z)
    {
        if(y2 == y)
        {
            if(x2 > x)
            {
                dir = warthog::jps3D::EAST;
            }
            else
            {
                dir = warthog::jps3D::WEST;
            }
        }
        else if(y2 < y)
        {
            dir = warthog::jps3D::NORTH;
        }
        else // y2 > y
        {
            dir = warthog::jps3D::SOUTH;
        }
    }
    else if(z2 < z)
    {
        dir = warthog::jps3D::DOWN;
    }
    else // z2 > z
    {
        dir = warthog::jps3D::UP;
    }
    assert(dir != warthog::jps3D::NONE);
    return dir;
}
