#ifndef PIPE_ROUTING_BASE_H
#define PIPE_ROUTING_BASE_H

#include "expansion_policy.h"
#include "jps3D.h"
#include "voxelmap.h"

#include <vector>
#include <cmath>

namespace warthog
{

struct pipe_segment
{
    uint32_t touch;
    uint32_t start;
    double length;
    double voxlength;
    double diameter;
    int axis;
};

struct pipe_instance
{
    pipe_segment start_nozzle;
    pipe_segment end_nozzle;
};

struct bounding_box
{
    uint32_t x1;
    uint32_t y1;
    uint32_t z1;
    uint32_t x2;
    uint32_t y2;
    uint32_t z2;
};

struct flexanal
{
    void
    clear()
    {
        max_stress = 0;
        axis_max_deflection.clear();
        failed_segments.clear();
    }
    // metrics
    double max_stress;
    std::vector<double> axis_max_deflection;
    std::vector<std::tuple<warthog::pipe_segment, int, int, uint32_t, uint32_t, double, double, double, double>> segments; // <pipe_id, segment_id, start_node, end_node, aS_E, S_A, stress_ratio>
    std::vector<std::tuple<warthog::pipe_segment, int, int, uint32_t, uint32_t, double, double, double, double>> failed_segments; // <pipe_id, segment_id, start_node, end_node, aS_E, S_A, stress_ratio>
};

struct support
{
    void
    clear()
    {
        bends.clear();
    }
    std::vector<std::tuple<uint32_t, uint32_t, uint32_t, bool, bool>> bends; // <pipe_id, bend_id, node_id, is_supported, free_support>
};

struct seglen
{
    void
    clear()
    {
        min_seg_lens.clear();
        max_seg_lens.clear();
    }
    std::vector<std::tuple<uint32_t, uint32_t, uint32_t, uint32_t, bool>> min_seg_lens; // <pipe_id, seg_id, allowed_min_seg_length, seg_length, is_valid>
    std::vector<std::tuple<uint32_t, uint32_t, uint32_t, uint32_t, bool>> max_seg_lens; // <pipe_id, seg_id, allowed_max_seg_length, seg_length, is_valid>
};

struct objective
{
    void
    clear()
    {
        tot_cost = 0;
        tot_len_cost = 0;
        tot_bend_cost = 0;
        tot_supp_cost = 0;
        cost_by_length.clear();
        cost_by_bends.clear();
        cost_by_supports.clear();
    }
    double tot_cost;
    double tot_len_cost;
    double tot_bend_cost;
    double tot_supp_cost;
    std::vector<int32_t> pipe_ids;
    std::vector<double> cost_by_length;
    std::vector<double> cost_by_bends;
    std::vector<double> cost_by_supports;
};

class piperouting
{
    public:
        piperouting(warthog::voxelmap* support_map,
            warthog::voxelmap* free_support_map,
            warthog::voxelmap* rack_map);
        ~piperouting() {};

        enum bend_type
        {
            STRAIGHT = 0,   // 180 degree bend
            RIGHT = 1,      // 90 degree bend
            FACE = 2,       // 45 degree bend (2D)
            AXIAL = 3,      // double 45 degree bend (3D)
            CUSTOM = 4,     // any other angle bend
        };

        enum support_type
        {
            FREE = 0,       // ground & rack zone 
            SUPP = 1,       // module zone
            UNSUPP = 2,     // no valid support zones
        };

        // overall feasibility check: ensures all constraints are met
        bool
        feasibility_check(std::vector<std::vector<int32_t>> modules,
                std::vector<std::vector<int32_t>> modules_sep_dist,
                std::vector<int32_t> supports,
                std::vector<int32_t> obstacles,
                uint32_t& num_supported_bends,
                uint32_t& num_unsupported_bends,
                std::vector<std::tuple<uint32_t, uint32_t>>& supported_bend_ids,
                std::vector<std::tuple<uint32_t, uint32_t>>& unsupported_bend_ids);

        // used for adding the touch points to the start and end of pipe path
        std::vector<warthog::sn_id_t>
        add_touch_points(std::vector<warthog::sn_id_t> path, uint32_t start, uint32_t end);

        // checks that all segments along the path are do not exceed thermal flexibility constraints
        bool
        flexibility_check();

        // collects segment lengths from each segment along a path, stores them separately in the x, y, z directions
        std::vector<warthog::pipe_segment>
        get_segment_lengths(std::vector<uint32_t> path, double diameter);

        // calculates the thermal stress in one direction in respect to the two others
        bool
        flexibility_constraint_check(int index,
                warthog::pipe_segment segment,
                uint32_t start_nozzle, uint32_t end_nozzle,
                float thermal_expansion, uint32_t tau,
                std::vector<uint32_t> cubed_sum_of_segment_lengths);
        
        // checks that all nodes along a path are not inside the module safety seperation distance
        bool
        min_separation_check(std::vector<std::vector<int32_t>> modules_sep_dist);
        
        // checks that all nodes along a path do not exceed the maximum seperation distance from modules or support structures
        bool
        supported_bends_check();
        
        // checks that all segment lengths along a path are within min/max allowed lengths
        bool
        segment_length_check();

        // TODO: implementation will need to change if the modules are described by bounding boxes: then need to check between bounds
        bool
        module_overlap_check(std::vector<std::vector<int32_t>> modules);

        bool
        min_height_check();

        // ensures no path collides with another
        bool
        collision_check();

        // ensures all solution paths are valid: 1) do not intersect obstacles, and 2) are real, connected paths from start to target
        bool
        solution_check(std::vector<int32_t> obstacles);

        // ensures all nodes along a path do not intersect any obstacles
        bool
        obstacle_check(std::vector<uint32_t> path, std::vector<int32_t> obstacles);
        
        // ensures nodes along a path are connected and take valid moves from start to target
        bool
        valid_path(std::vector<uint32_t> path);

        // Total solution cost is determined by the summation of the following costs:
        //      1) Summ over: the cost of each type of pipe sregment multiplied by the length of that segment
        //      2) Summ over: the cost of each bend (angle) multiplied by the number of that type of bends across all paths
        //      3) Summ over: the cost of each support region multiplied by the number of supports
        double
        get_solution_cost();

        double
        get_cost_by_length();

        void
        set_cost_by_length(std::vector<double> costs);

        uint32_t
        get_seg_length(int32_t nid1, int32_t nid2);

        double
        get_cost_by_bends();

        void
        set_cost_by_bends(std::vector<double> costs);

        warthog::piperouting::bend_type
        get_bend_type(int32_t nid1, int32_t nid2, int32_t nid3);
        
        warthog::piperouting::support_type
        get_support_type(uint32_t nid);

        double
        get_cost_by_supports();

        void
        set_cost_by_supports(std::vector<double> costs);

        void
        set_cost_by_supp_type(std::unordered_map<warthog::piperouting::support_type, double> costs);

        void
        set_len_unit(int32_t unit)
        {
            mzn_len_unit_mm_ = unit;
        }

        // computes the direction of travel; from a node n1 to a node n2.
        warthog::jps3D::direction
        compute_direction(uint32_t n1_id, uint32_t n2_id);
        
        void
        add_path(std::vector<warthog::sn_id_t> path)
        {
            // update paths_ to paths (convert sn_id_t to uint32_t)
            std::vector<uint32_t> p;
            for(sn_id_t node : path)
            {
                p.push_back((uint32_t)node);
            }
            paths_.push_back(p);
        }

        void
        add_path(std::vector<uint32_t> path)
        {
            paths_.push_back(path);
        }
        
        // creates a path from start to end (EXCLUDES end node)
        // assumes that start and end are seperated only in one axis
        std::vector<warthog::sn_id_t>
        nozzle_path(uint32_t start, uint32_t end)
        {
            std::vector<warthog::sn_id_t> path = {0, 0};
            // check direction from start to end node
            warthog::jps3D::direction dir = compute_direction(start, end);
            // find the node one step before the end node (i.e., subtract one step in )
            uint32_t before_end = 0;
            if(dir == warthog::jps3D::direction::NORTH)
            {
                before_end = end + support_map_->header_width();
            }
            else if(dir == warthog::jps3D::direction::SOUTH)
            {
                before_end = end - support_map_->header_width();
            }
            else if(dir == warthog::jps3D::direction::EAST)
            {
                before_end = end - 1;
            }
            else if(dir == warthog::jps3D::direction::WEST)
            {
                before_end = end + 1;
            }
            else if(dir == warthog::jps3D::direction::UP)
            {
                before_end = end - support_map_->header_width() * support_map_->header_height();
            }
            else if(dir == warthog::jps3D::direction::DOWN)
            {
                before_end = end + support_map_->header_width() * support_map_->header_height();
            }
            else
            {
                std::cerr << "Invalid direction for nozzle path" << std::endl;
                return path;
            }
            path = {(warthog::sn_id_t)start, (warthog::sn_id_t)before_end};
            return path;
        }

        void
        shift_nozzle(uint32_t& id, warthog::jps3D::direction dir, int dilation_radius)
        {
            switch(dir)
            {
                case warthog::jps3D::direction::NORTH:
                    id -= dilation_radius * support_map_->width();
                    break;
                case warthog::jps3D::direction::SOUTH:
                    id += dilation_radius * support_map_->width();
                    break;
                case warthog::jps3D::direction::EAST:
                    id += dilation_radius;
                    break;
                case warthog::jps3D::direction::WEST:
                    id -= dilation_radius;
                    break;
                case warthog::jps3D::direction::UP:
                    id += dilation_radius * support_map_->width() * support_map_->height();
                    break;
                case warthog::jps3D::direction::DOWN:
                    id -= dilation_radius * support_map_->width() * support_map_->height();
                    break;
                default:
                    std::cerr << "Invalid direction for nozzle path" << std::endl;
                    break;
            }
        }

        void
        shift_nozzles(uint32_t start_touchid, uint32_t goal_touchid, uint32_t& startid, uint32_t& goalid, int dilation_radius)
        {
            // NB - assumes that the nozzle direction is in the same direction as the closest wall is dilated,
            //      and that the nozzle does not get shifted the dilated wall of another obstacle. TODO: remove these assumptions
            
            // calculate the direction from touch point to node
            warthog::jps3D::direction start_dir = compute_direction(start_touchid, startid);
            warthog::jps3D::direction goal_dir = compute_direction(goal_touchid, goalid);
            // shift the start and goal nodes by dilation radius
            shift_nozzle(startid, start_dir, dilation_radius+1);
            shift_nozzle(goalid, goal_dir, dilation_radius+1);
        }
        
        void
        set_paths(std::vector<std::vector<uint32_t>> paths)
        {
            paths_ = paths;
        }
        
        // converts a full path to a list of bend nodes
        std::vector<uint32_t>
        path_to_bends(std::vector<uint32_t> path);

        std::vector<std::vector<uint32_t>>
        get_paths()
        {
            return paths_;
        }

        warthog::pipe_segment
        init_segment(uint32_t touch, uint32_t start, double diameter)
        {
            warthog::jps3D::direction dir = compute_direction(touch, start);
            uint32_t x1, y1, z1, x2, y2, z2;
            support_map_->to_unpadded_xyz_uid(touch, x1, y1, z1);
            support_map_->to_unpadded_xyz_uid(start, x2, y2, z2);
            double length = std::fabs((int32_t)x2 - (int32_t)x1 + (int32_t)y2 - (int32_t)y1 + (int32_t)z2 - (int32_t)z1);
            int axis;
            switch(dir)
            {
                case warthog::jps3D::direction::NORTH:
                case warthog::jps3D::direction::SOUTH:
                    axis = 0;
                    break;
                case warthog::jps3D::direction::EAST:
                case warthog::jps3D::direction::WEST:
                    axis = 1;
                    break;
                case warthog::jps3D::direction::UP:
                case warthog::jps3D::direction::DOWN:
                    axis = 2;
                    break;
                default:
                    assert(false);
            }
            return warthog::pipe_segment{
                touch,                  // segment start node
                start,                  // segment end node
                d10CmToFt_ * length,    // segment length in feet
                length,                 // segment length in voxels (10cm)
                diameter,               // segment diameter
                0,                      // segment axis
            };
        }

        warthog::bounding_box
        dilate_nozzle(uint32_t id1, uint32_t id2, int dilation_radius)
        {
            // convert current and next node_ids to x, y, z coords
            uint32_t u_x1, u_y1, u_z1, u_x2, u_y2, u_z2;
            int32_t x1, y1, z1, x2, y2, z2;
            int32_t front_x, front_y, front_z, back_x, back_y, back_z;
            support_map_->to_unpadded_xyz_uid(id1, u_x1, u_y1, u_z1);
            support_map_->to_unpadded_xyz_uid(id2, u_x2, u_y2, u_z2);
            // calculate the direction of the nozzle
            warthog::jps3D::direction dir = compute_direction(id1, id2);
            // create a new bounding box around the nozzle.
            // we do not dilate the nozzle in the direction of travel
            x1 = (int32_t)u_x1; y1 = (int32_t)u_y1; z1 = (int32_t)u_z1;
            x2 = (int32_t)u_x2; y2 = (int32_t)u_y2; z2 = (int32_t)u_z2;
            // if(dilation_radius > 0) { 
                // std::cout << "dilation radius: " << dilation_radius << "\n";
                // std::cout << "nozzle: " << x1 << " " << y1 << " " << z1 << " " << x2 << " " << y2 << " " << z2 << std::endl;
                // std::cout << "dilation axis: " << dir << "\n";
            // }
            if(dir == warthog::jps3D::EAST || dir == warthog::jps3D::WEST)
            {
                front_x = std::min(x1, x2);
                front_y = std::max(std::min(y1, y2) - dilation_radius, 0);
                front_z = std::max(std::min(z1, z2) - dilation_radius, 0);
                back_x = std::max(x1, x2);
                back_y = std::min(std::max(y1, y2) + dilation_radius, (int32_t)support_map_->header_height());
                back_z = std::min(std::max(z1, z2) + dilation_radius, (int32_t)support_map_->header_depth());
            }
            else if(dir == warthog::jps3D::NORTH || dir == warthog::jps3D::SOUTH)
            {
                front_x = std::max(std::min(x1, x2) - dilation_radius, 0);
                front_y = std::min(y1, y2);
                front_z = std::max(std::min(z1, z2) - dilation_radius, 0);
                back_x = std::min(std::max(x1, x2) + dilation_radius, (int32_t)support_map_->header_width());
                back_y = std::max(y1, y2);
                back_z = std::min(std::max(z1, z2) + dilation_radius, (int32_t)support_map_->header_depth());
            }
            else if(dir == warthog::jps3D::DOWN || dir == warthog::jps3D::UP)
            {
                front_x = std::max(std::min(x1, x2) - dilation_radius, 0);
                front_y = std::max(std::min(y1, y2) - dilation_radius, 0);
                front_z = std::min(z1, z2);
                back_x = std::min(std::max(x1, x2) + dilation_radius, (int32_t)support_map_->header_width());
                back_y = std::min(std::max(y1, y2) + dilation_radius, (int32_t)support_map_->header_height());
                back_z = std::max(z1, z2);
            }
            else // warthog::jps3D::NONE
            {
                assert(x1 == x2 && y1 == y2 && z1 == z2);
                front_x = std::min(x1, x2);
                front_y = std::min(y1, y2);
                front_z = std::min(z1, z2);
                back_x = std::max(x1, x2);
                back_y = std::max(y1, y2);
                back_z = std::max(z1, z2);
            }
            // if(dilation_radius > 0) { std::cout << "dilate: " << front_x << " " << front_y << " " << front_z << " " << back_x << " " << back_y << " " << back_z << std::endl; }
            return warthog::bounding_box{(uint32_t)front_x, (uint32_t)front_y, (uint32_t)front_z, (uint32_t)back_x, (uint32_t)back_y, (uint32_t)back_z};
        }

        void
        set_unit_thermal_expansion(std::vector<double> thermal_expansion)
        {
            unit_thermal_expansion_ = thermal_expansion;
        }

        void
        set_external_pipe_diameters(std::vector<std::tuple<double, int>> diameters)
        {
            std::vector<double> diams;
            for(auto& d : diameters)
            {
                diams.push_back(std::get<0>(d));
            }
            external_pipe_diameters_ = diams;
        }
        
        std::vector<uint32_t>
        get_min_segment_lengths()
        {
            return min_segment_lengths_;
        }

        void
        set_min_segment_lengths(std::vector<std::tuple<double, int>> diameters)
        {
            std::vector<uint32_t> lengths;
            for(auto& d : diameters)
            {
                // min segment length is 2 * diameter
                // convert to voxel units
                lengths.push_back((uint32_t)std::ceil((2 * std::get<0>(d)) / dMmPer10Cm_));
                // std::cout << 
            }
            min_segment_lengths_ = lengths; 
        }
        
        void
        set_max_segment_lengths(int num_pipes)
        {
            std::vector<uint32_t> lengths;
            for(int i = 0; i < num_pipes; i++)
            {
                // max segment length is 6 meters
                // convert to voxel units
                lengths.push_back((uint32_t)std::ceil(6000 / dMmPer10Cm_));
            }
            max_segment_lengths_ = lengths;
        }

        void
        set_allowable_stress(std::vector<double> stress)
        {
            allowable_stress_ = stress;
        }

        void
        set_modulus_of_elasticity(std::vector<double> elasticity)
        {
            modulus_of_elasticity_ = elasticity;
        }

        void
        set_dMmPer10Cm(double dMmPer10Cm)
        {
            dMmPer10Cm_ = dMmPer10Cm;
        }

        void
        print_flex_anal_metrics(std::ostream& os)
        {
            os << "Flexibility Analysis Metrics: " << std::endl;
            os << "Max Stress: " << flex_anal_metrics_.max_stress << std::endl;
            os << "Axis Max Deflection: " << std::endl;
            for(auto& axis : flex_anal_metrics_.axis_max_deflection)
            {
                os << axis << " ";
            }
            std::cout << std::endl;
            
            std::vector<int> f_i = {};
            for(auto& segment : flex_anal_metrics_.failed_segments)
            {
                f_i.push_back(std::get<1>(segment));
            }
            std::sort(f_i.begin(), f_i.end());
            int num_failed_instances = std::unique(f_i.begin(), f_i.end()) - f_i.begin();
            os << "Failed Instances: " << num_failed_instances << "\n";
            os << "Failed Segments (" << flex_anal_metrics_.failed_segments.size() << "):\n";
            for(auto& segment : flex_anal_metrics_.failed_segments)
            {
                int32_t sx, sy, sz, ex, ey, ez;
                support_map_->to_unpadded_xyz(std::get<3>(segment), (uint32_t&)sx, (uint32_t&)sy, (uint32_t&)sz);
                support_map_->to_unpadded_xyz(std::get<4>(segment), (uint32_t&)ex, (uint32_t&)ey, (uint32_t&)ez);
                os << "Inst " << std::get<1>(segment)
                        << ", Segment " << std::get<2>(segment)
                        << ": " << std::get<3>(segment) << " ("
                        << sx << ", " << sy << ", " << sz << ")" 
                        << " --> " << std::get<3>(segment) << " ("
                        << ex << ", " << ey << ", " << ez << ")"
                        << ". aS_E: " << std::get<5>(segment)
                        << ", S_A: " << std::get<6>(segment)
                        << ", deltaUB: " << std::get<7>(segment)
                        << ", Stress Ratio: " << std::get<8>(segment)
                        << "\n";
            }
        }

        void
        write_fa_metrics(std::string out)
        {
            std::ofstream outfile;
            outfile.open(out);
            outfile << "id\tseg_id\tstart\tend\tlen\tvoxlen\taxis\tdiameter\taS_E\tS_A\tdeltaUB\tstress_ratio\n";
            for(auto& segment : flex_anal_metrics_.segments)
            {
                outfile << std::get<1>(segment) << "\t"             // pipe_id
                        << std::get<2>(segment) << "\t"             // seg_id
                        << std::get<3>(segment) << "\t"             // start node_id
                        << std::get<4>(segment) << "\t"             // end node_id
                        << std::get<0>(segment).length << "\t"      // segment length
                        << std::get<0>(segment).voxlength << "\t"   // segment length (voxels)
                        << std::get<0>(segment).axis << "\t"        // axis (direction)
                        << std::get<0>(segment).diameter << "\t"    // diameter
                        << std::get<5>(segment) << "\t"             // actual stress aS_E
                        << std::get<6>(segment) << "\t"             // allowable stress S_A
                        << std::get<7>(segment) << "\t"             // delta Upper Bound
                        << std::get<8>(segment) << "\n";            // stress ratio
            }
            outfile.close();
        }

        void
        write_fa_metrics(std::ostream& out)
        {
            out << "id\tseg_id\tstart\tend\tlen\tvoxlen\taxis\tdiameter\taS_E\tS_A\tdeltaUB\tstress_ratio\n";
            for(auto& segment : flex_anal_metrics_.segments)
            {
                out << std::get<1>(segment) << "\t"             // pipe_id
                    << std::get<2>(segment) << "\t"             // seg_id
                    << std::get<3>(segment) << "\t"             // start node_id
                    << std::get<4>(segment) << "\t"             // end node_id
                    << std::get<0>(segment).length << "\t"      // segment length
                    << std::get<0>(segment).voxlength << "\t"   // segment length (voxels)
                    << std::get<0>(segment).axis << "\t"        // axis (direction)
                    << std::get<0>(segment).diameter << "\t"    // diameter
                    << std::get<5>(segment) << "\t"             // actual stress aS_E
                    << std::get<6>(segment) << "\t"             // allowable stress S_A
                    << std::get<7>(segment) << "\t"             // delta Upper Bound
                    << std::get<8>(segment) << "\n";            // stress ratio
            }
        }

        void
        write_supp_bend_metrics(std::ostream& out)
        {
            out << "id\tbend_id\tnode_id\tsupported\tfree\n";
            for(auto& bend : supp_bend_metrics_.bends)
            {
                out << std::get<0>(bend) << "\t"            // pipe_id: 
                    << std::get<1>(bend) << "\t"            // bend_id
                    << std::get<2>(bend) << "\t"            // node_id (of bend)
                    << std::get<3>(bend) << "\t"            // is_supported: bool
                    << std::get<4>(bend) << "\n";           // free_supp: bool
            }
        }

        void
        write_seg_len_metrics(std::ostream& out)
        {
            out << "id\tseg_id\tmin_seglen\tmax_seglen\tseglen\tvalid\n";
            for(int i = 0; i < seg_len_metrics_.min_seg_lens.size(); i++)
            {
                auto& seg_min = seg_len_metrics_.min_seg_lens[i];
                auto& seg_max = seg_len_metrics_.max_seg_lens[i];
                out << std::get<0>(seg_min) << "\t"            // pipe_id: 
                    << std::get<1>(seg_min) << "\t"            // seg_id
                    << std::get<2>(seg_min) << "\t"            // allowed minimum segment length
                    << std::get<2>(seg_max) << "\t"            // allowed maximum segment length
                    << std::get<3>(seg_min) << "\t"            // segment length
                    << std::get<4>(seg_min) << "\n";           // is_valid: bool
            }
        }

        void
        write_objective_metrics(std::ostream& out)
        {
            out << "objective_metrics:\n"
                << "objective\tlen_cost\tbend_cost\tsupp_cost\n"
                << objective_metrics_.tot_cost << "\t"            // total cost
                << objective_metrics_.tot_len_cost << "\t"        // total length cost
                << objective_metrics_.tot_bend_cost << "\t"       // total bend cost
                << objective_metrics_.tot_supp_cost << "\n";      // total support cost
            out
                << "pipe_id\tlen_cost\tbend_cost\tsupp_cost\tC_l\tC_b\tC_sz\n";
            for(int i = 0; i < objective_metrics_.cost_by_length.size(); i++)
            {
                out << i << "\t"                                        // pipe_id: 
                    << objective_metrics_.cost_by_length[i] << "\t"     // cost of pipe length
                    << objective_metrics_.cost_by_bends[i] << "\t"      // cost of pipe bends
                    << objective_metrics_.cost_by_supports[i] << "\t"   // cost of supporting pipe
                    // per unit costs - differ w/ pipe diameter, material, routing requirements
                    << costs_by_length[i] << "\t"   // C_l
                    << costs_by_bend[i] << "\t"     // C_b
                    << costs_by_support[i] << "\n"; // C_sz
            }
        }

    private:
        warthog::voxelmap* support_map_;                     // map of module support zones (for bends)
        warthog::voxelmap* free_support_map_;                // map of free support zones (for bends)
        warthog::voxelmap* rack_map_;                // map of full support rack (for bends)

        std::vector<std::vector<uint32_t>> paths_;           // solution paths for each pipe (each path is a vector of jumpnode ids - bends)
        std::vector<std::vector<uint32_t>> alternatives_;    // alternative paths for each pipe that satisfy constraints

        int32_t min_height_cutoff_;                          // min height allowed for pipes to be near the ground

        std::vector<double> costs_by_length;                // pipe segment length
        std::vector<double> costs_by_bend;                  // bend angle (type)
        std::vector<double> costs_by_support;               // support zone cost
        std::unordered_map<support_type, double> costs_by_supp_type; // support zone (free/SZ/unsupported)

        std::vector<double> unit_thermal_expansion_;         // thermal expansion of each pipe material
        std::vector<double> modulus_of_elasticity_;          // modulus of elasticity
        std::vector<double> external_pipe_diameters_;        // external pipe diameter
        std::vector<double> allowable_stress_;               // allowable stress

        std::vector<uint32_t> min_segment_lengths_;          // minimum allowed segment lengths for each pipe (2 * diameter)
        std::vector<uint32_t> max_segment_lengths_;          // maximum allowed segment lengths for each pipe (6 meters)

        // statistic tracking
        warthog::flexanal flex_anal_metrics_;
        warthog::support supp_bend_metrics_;
        warthog::seglen seg_len_metrics_;
        warthog::objective objective_metrics_;

        // for MZN challenge comparisons
        int32_t mzn_len_unit_mm_;                            // length unit in mm

    public:
        static constexpr double dMmPerM_ = 1000.0;           // conversion factor from mm to meter
        static constexpr double dMmPerFt_ = 304.8;           // conversion factor from mm to ft
        static constexpr double dInPerFt_ = 12.0;            // conversion factor from in to ft
        static constexpr double dMmPerIn_ = dMmPerFt_ / dInPerFt_;
        double dMmPer10Cm_ = 100.0;         // conversion factor from 10cm to mm
        double d10CmToFt_ = dMmPer10Cm_ * (1.0/dMmPerFt_);
        double d10CmToM_ = dMmPer10Cm_ * (1.0/dMmPerM_);
};

}

#endif // PIPE_ROUTING_BASE_H
