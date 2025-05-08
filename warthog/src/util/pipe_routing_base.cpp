#include "pipe_routing_base.h"

warthog::piperouting::piperouting(warthog::voxelmap* support_map, warthog::voxelmap* free_support_map, warthog::voxelmap* rack_map)
    : support_map_(support_map), free_support_map_(free_support_map), rack_map_(rack_map) { }

// overall feasibility check: ensures all constraints are met
bool
warthog::piperouting::feasibility_check(
        std::vector<std::vector<int32_t>> modules,
        std::vector<std::vector<int32_t>> modules_sep_dist,
        std::vector<int32_t> supports,
        std::vector<int32_t> obstacles,
        uint32_t& num_supported_bends,
        uint32_t& num_unsupported_bends,
        std::vector<std::tuple<uint32_t, uint32_t>>& supported_bend_ids,
        std::vector<std::tuple<uint32_t, uint32_t>>& unsupported_bend_ids)
{
    return
        // Do we exceed minimum safety distances?
        min_separation_check(modules) &&
        // Are all bends supported?
        supported_bends_check() &&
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
    if(path.size() == 0) { return {}; } // ignore paths without solutions
    std::vector<uint32_t> bends = {};
    bends.push_back(path.front()); // add the start nozzle location
    // loop through the path and add a bend when the direction changes
    int i = 0; int j = 0;
    warthog::jps3D::direction curr_dir = compute_direction(path[i], path[j+1]);
    warthog::jps3D::direction next_dir;
    // compute the direction of travel from node i to node j
    while(i < path.size() && j < path.size()-1)
    {
        // if the direction changes, add a bend
        next_dir = compute_direction(path[j], path[j+1]);
        if(curr_dir != next_dir)
        {
            bends.push_back(path[j]);
            curr_dir = next_dir;
            i = j;
        }
        j++;
    }
    // add the end nozzle location
    if(path.back() != bends.back())
    {
        bends.push_back(path.back());
    }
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

    for (int inst = 0; inst < paths_.size(); inst++)
    {
        if(paths_[inst].size() == 0) { continue; } // ignore paths without solutions
        // fills segments with the corresponding segments along a path in the x, y, z directions
        std::vector<warthog::pipe_segment> segments = get_segment_lengths(paths_[inst], external_pipe_diameters_[inst]);
        int num_segments = segments.size();

        // calculates the sum of the lengths of the segments in each direction (x, y, z = 0, 1, 2)
        std::vector<double> cubed_sum_of_segment_lengths(3, 0.0);
        for (int i = 0; i < num_segments; i++)
        {
            cubed_sum_of_segment_lengths[segments[i].axis] += pow(segments[i].length, 3.0);
        }

        // std::cout << "cubed_sum_of_segment_lengths = " << cubed_sum_of_segment_lengths[0] << ", " << cubed_sum_of_segment_lengths[1] << ", " << cubed_sum_of_segment_lengths[2] << std::endl;
        uint32_t start_nozzle = paths_[inst][0];
        uint32_t end_nozzle = paths_[inst][paths_[inst].size()-1];
        uint32_t sx, sy, sz, ex, ey, ez;
        support_map_->to_unpadded_xyz_uid(start_nozzle, sx, sy, sz);
        support_map_->to_unpadded_xyz_uid(end_nozzle, ex, ey, ez);
        std::vector<uint32_t> path_start = {sx, sy, sz};
        std::vector<uint32_t> path_end = {ex, ey, ez};

        thermal_expansion.resize(3);
        for(int axis=0; axis < 3; axis++)
        {
            thermal_expansion[axis] = unit_thermal_expansion_[inst] * d10CmToFt_ * fabs((int32_t)path_start[axis] - (int32_t)path_end[axis]);
        }

        delta_xyz.clear();
        delta_xyz.resize(num_segments);
        delta_max.clear();
        delta_max.resize(num_segments);
        deltaUB.clear();
        deltaUB.resize(num_segments);
        aS_E.clear();
        aS_E.resize(num_segments);
        double max_stress = 0.0;

        for(int seg=0; seg < num_segments; seg++)
        {
            // std::cout << "segment " << seg << " of length " << segments[seg].length << std::endl;
            delta_xyz[seg].resize(3);
            for(int axis=0; axis < 3; axis++)
            {
                if(axis == segments[seg].axis && segments[seg].length != 0)   // skip this coord (Length must be nonzero)
                {
                    continue;
                }
                delta_xyz[seg][axis] = pow(segments[seg].length, 3.0) * thermal_expansion[axis] / (cubed_sum_of_segment_lengths[(axis + 1) % 3] + cubed_sum_of_segment_lengths[(axis + 2) % 3]);
                if(delta_xyz[seg][axis] > delta_max[seg])
                {
                    delta_max[seg] = delta_xyz[seg][axis];
                }
            }
            deltaUB[seg] = 48.0 * pow(segments[seg].length, 2.0) * allowable_stress_[inst] / modulus_of_elasticity_[inst] / ((1.0/dMmPerIn_) * (external_pipe_diameters_[inst])); // note that we want to convert diameter to inches
            if(delta_max[seg]/deltaUB[seg] > max_stress)
            {
                max_stress = delta_max[seg]/deltaUB[seg];
            }
            // std::cout << "delta_max = " << delta_max[seg] << ", deltaUB = " << deltaUB[seg] << ", stress ratio = " << delta_max[seg]/deltaUB[seg] << ", aS_E = " << allowable_stress_[inst] * delta_max[seg] / deltaUB[seg] << std::endl;
            aS_E[seg] = allowable_stress_[inst] * delta_max[seg] / deltaUB[seg];
            if(delta_max[seg]/deltaUB[seg] > 1)
            {
                num_fails++;
                flex_anal_metrics_.failed_segments.push_back(std::tuple(segments[seg],
                        inst, seg, segments[seg].touch, segments[seg].start, aS_E[seg],
                        allowable_stress_[inst], deltaUB[seg], delta_max[seg]/deltaUB[seg]));
            }
            flex_anal_metrics_.segments.push_back(std::tuple(segments[seg],
                        inst, seg, segments[seg].touch, segments[seg].start, aS_E[seg],
                        allowable_stress_[inst], deltaUB[seg], delta_max[seg]/deltaUB[seg]));
        }
        // std::cout << "max_stress = " << max_stress << std::endl;
        flex_anal_metrics_.max_stress = max_stress;
    }
    return num_fails == 0;
}

// collects segment lengths from each segment along a path, stores them separately in the x, y, z directions
std::vector<warthog::pipe_segment>
warthog::piperouting::get_segment_lengths(std::vector<uint32_t> path, double diameter)
{
    std::vector<warthog::pipe_segment> segments;
    segments.resize(path.size()-1);
    for (int i = 0; i < path.size()-1; i++)
    {
        warthog::jps3D::direction dir = compute_direction(path[i], path[i+1]);
        warthog::pipe_segment segment;
        segment.touch = path[i];
        segment.start = path[i+1];
        segment.diameter = diameter;

        uint32_t x1, y1, z1, x2, y2, z2;
        support_map_->to_unpadded_xyz_uid(segment.touch, x1, y1, z1);
        support_map_->to_unpadded_xyz_uid(segment.start, x2, y2, z2);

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
        segment.length = dMmPer10Cm_ * (1.0/dMmPerFt_) * segment.length;
        segments[i] = segment;
    }
    return segments;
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
warthog::piperouting::supported_bends_check()
{
    bool supported = true;
    // for each pipe in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        std::vector<uint32_t> bends = path_to_bends(paths_[inst]);
        // for each bend (jump point) along the path
        for(int j = 1; j < bends.size()-1 ; j++) // ignore first & last points (nozzle attachments, not bends)
        {
            bool free = !free_support_map_->get_label(free_support_map_->to_padded_id(bends[j]));
            // verify the bend is supported by a module or support structure (or close to the ground)
            if(support_map_->get_label(support_map_->to_padded_id(bends[j])))
            {
                supported = false;
                supp_bend_metrics_.bends.push_back(std::tuple(inst, j, bends[j], false, free));
            }
            else
            {
                supp_bend_metrics_.bends.push_back(std::tuple(inst, j, bends[j], true, free));
            }
        }
    }
    return supported;
}

// checks that all segment lengths along a path are within min/max allowed lengths
bool
warthog::piperouting::segment_length_check()
{
    bool valid = true;
    // for each pipe in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        // for each segment (between two jump points) along the path
        for(int j = 0; j < paths_[inst].size()-1; j++)
        {
            // verify the segment length is within the min/max allowed lengths
            uint32_t segment_length = get_seg_length(paths_[inst][j], paths_[inst][j+1]);
            if(segment_length < min_segment_lengths_[inst])
            {
                valid = false;
                seg_len_metrics_.min_seg_lens.push_back(std::tuple(inst, j, min_segment_lengths_[inst], segment_length, false));
            }
            else
            {
                // <pipe_id, seg_id, allowed_min_seg_length, seg_length, is_valid>
                seg_len_metrics_.min_seg_lens.push_back(std::tuple(inst, j, min_segment_lengths_[inst],  segment_length, true));
            }
            // repeat procedure for max segment lengths
            if(segment_length > max_segment_lengths_[inst])
            {
                valid = false;
                seg_len_metrics_.max_seg_lens.push_back(std::tuple(inst, j, max_segment_lengths_[inst], segment_length, false));
            }
            else
            {
                // <pipe_id, seg_id, allowed_max_seg_length, seg_length, is_valid>
                seg_len_metrics_.max_seg_lens.push_back(std::tuple(inst, j, max_segment_lengths_[inst],  segment_length, true));
            }
        }
    }
    return valid;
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
            support_map_->to_unpadded_xyz_uid(paths_[inst][j], (uint32_t&)x, (uint32_t&)y, (uint32_t&)z);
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
double
warthog::piperouting::get_solution_cost()
{
    double objective = 
            get_cost_by_length() +
            get_cost_by_bends() +
            get_cost_by_supports();
    objective_metrics_.tot_cost = objective;
    return objective;
}

double
warthog::piperouting::get_cost_by_length()
{
    double tot_len_cost = 0;
    // Loop through each pipe's path in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        double pipe_length_m = 0;
        // Loop through each segment along the path and add the cost of that segment to the total cost
        for(int j = 0; j < paths_[inst].size()-1; j++)
        {            
            int32_t vox_length = get_seg_length(paths_[inst][j], paths_[inst][j+1]);
            double seg_len = vox_length; // converted to meters
            // double seg_len = vox_length * d10CmToM_; // converted to meters
            pipe_length_m += seg_len;
        }
        double pipe_cost = costs_by_length[inst] * pipe_length_m;
        tot_len_cost += pipe_cost; // per-meter-cost * seg-len-in-meters
        objective_metrics_.cost_by_length.push_back(pipe_cost);
    }
    objective_metrics_.tot_len_cost = tot_len_cost;
    return tot_len_cost;
}

void
warthog::piperouting::set_cost_by_length(std::vector<double> costs)
{
    costs_by_length = costs;
}

uint32_t
warthog::piperouting::get_seg_length(int32_t nid1, int32_t nid2)
{
    int32_t x1, y1, z1, x2, y2, z2;
    support_map_->to_unpadded_xyz_uid(nid1, (uint32_t&)x1, (uint32_t&)y1, (uint32_t&)z1);
    support_map_->to_unpadded_xyz_uid(nid2, (uint32_t&)x2, (uint32_t&)y2, (uint32_t&)z2);
    return std::ceil(abs(x1-x2) + abs(y1-y2) + abs(z1-z2));
}

double
warthog::piperouting::get_cost_by_bends()
{
    double tot_bend_cost = 0;
    // Loop through each pipe's path in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        double pipe_bend_cost = 0;
        // loop through each bend along the path and add the cost of that bend to the total cost
        std::vector<uint32_t> bends = path_to_bends(paths_[inst]);
        for(int j = 1; j < bends.size()-1; j++) // ignore first & last points (nozzle attachments, not bends)
        {
            double bend_cost = costs_by_bend[inst];
            pipe_bend_cost += bend_cost;
            // cost += costs_by_bend[get_bend_type(paths_[inst][j-1], paths_[inst][j], paths_[inst][j+1])] * 
            //         costs_by_support[get_support_type(paths_[inst][j])];
        }
        tot_bend_cost += pipe_bend_cost;
        objective_metrics_.cost_by_bends.push_back(pipe_bend_cost);
    }
    objective_metrics_.tot_bend_cost = tot_bend_cost;
    return tot_bend_cost;
}

void
warthog::piperouting::set_cost_by_bends(std::vector<double> costs)
{
    costs_by_bend = costs;
}

warthog::piperouting::support_type
warthog::piperouting::get_support_type(uint32_t nid)
{
    uint32_t padded_id = support_map_->to_padded_id(nid);
    if(!free_support_map_->get_label(padded_id)) { return warthog::piperouting::support_type::FREE; } // obs = supp (filled)
    if(!support_map_->get_label(padded_id)) { return warthog::piperouting::support_type::SUPP; } // obs = supp (filled)
    if(!rack_map_->get_label(padded_id)) { return warthog::piperouting::support_type::FREE; } // obs = supp (filled)
    return warthog::piperouting::support_type::UNSUPP;
}


warthog::piperouting::bend_type
warthog::piperouting::get_bend_type(int32_t nid1, int32_t nid2, int32_t nid3)
{
    int32_t x1, y1, z1, x2, y2, z2, x3, y3, z3;
    support_map_->to_unpadded_xyz_uid(nid1, (uint32_t&)x1, (uint32_t&)y1, (uint32_t&)z1);
    support_map_->to_unpadded_xyz_uid(nid2, (uint32_t&)x2, (uint32_t&)y2, (uint32_t&)z2);
    support_map_->to_unpadded_xyz_uid(nid3, (uint32_t&)x3, (uint32_t&)y3, (uint32_t&)z3);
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

double
warthog::piperouting::get_cost_by_supports()
{
    bool path_is_supported = true;
    double tot_supp_cost = 0;
    // for each pipe in the solution
    for(int inst = 0; inst < paths_.size(); inst++)
    {
        // for each bend (jump point) along the path
        for(int j = 1; j < paths_[inst].size()-1; j++)
        {
            warthog::piperouting::support_type supp_type = get_support_type(paths_[inst][j]);
            if(supp_type == warthog::piperouting::support_type::UNSUPP) { path_is_supported = false; }
            double supp_cost = costs_by_supp_type[supp_type];
            tot_supp_cost += supp_cost;
            objective_metrics_.cost_by_supports.push_back(supp_cost);
        }        
    }
    objective_metrics_.tot_supp_cost = tot_supp_cost;
    assert(path_is_supported);
    return tot_supp_cost;
}

void
warthog::piperouting::set_cost_by_supports(std::vector<double> costs)
{
    costs_by_support = costs;
}

void
warthog::piperouting::set_cost_by_supp_type(std::unordered_map<warthog::piperouting::support_type, double> cost_map)
{
    costs_by_supp_type = cost_map;
}

// computes the direction of travel; from a node n1 to a node n2.
warthog::jps3D::direction
warthog::piperouting::compute_direction(uint32_t n1_id, uint32_t n2_id)
{
    if(n1_id == warthog::GRID_ID_MAX) { return warthog::jps3D::NONE; }

    uint32_t x, y, z, x2, y2, z2;
    support_map_->to_unpadded_xyz_uid(n1_id, x, y, z);
    support_map_->to_unpadded_xyz_uid(n2_id, x2, y2, z2);

    if(z2 == z)
    {
        if(y2 == y)
        {
            if(x2 > x)
            {
                return warthog::jps3D::EAST;
            }
            else if(x2 < x)
            {
                return warthog::jps3D::WEST;
            }
            else { assert((void("Invalid direction from n1_id to n2_id"), false)); }
        }
        else if(y2 < y)
        {
            return warthog::jps3D::NORTH;
        }
        else if(y2 > y)
        {
            return warthog::jps3D::SOUTH;
        }
        else { assert((void("Invalid direction from n1_id to n2_id"), false)); }
    }
    else if(z2 < z)
    {
        return warthog::jps3D::DOWN;
    }
    else if(z2 > z)
    {
        return warthog::jps3D::UP;
    }
    assert((void("Invalid direction from n1_id to n2_id"), false));
    return warthog::jps3D::NONE;
}
