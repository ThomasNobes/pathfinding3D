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
    std::vector<uint32_t> start;
    std::vector<uint32_t> end;
    double length;
    double voxlength;
    double diameter;
    int axis;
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
    std::vector<std::tuple<warthog::pipe_segment, int, int, std::vector<uint32_t>, std::vector<uint32_t>, double, double, double, double>> segments; // <pipe_id, segment_id, start_node, end_node, aS_E, S_A, stress_ratio>
    std::vector<std::tuple<warthog::pipe_segment, int, int, std::vector<uint32_t>, std::vector<uint32_t>, double, double, double, double>> failed_segments; // <pipe_id, segment_id, start_node, end_node, aS_E, S_A, stress_ratio>
};

class piperouting
{
    public:
        piperouting(warthog::expansion_policy* expander, warthog::voxelmap* support_map);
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
                uint32_t& num_unsupported_bends,
                std::vector<std::tuple<uint32_t, uint32_t>>& unsupported_bend_ids);

        // used for adding the touch points to the start and end of pipe path
        std::vector<warthog::sn_id_t>
        add_touch_points(std::vector<warthog::sn_id_t> path, uint32_t start, uint32_t end);

        // checks that all segments along the path are do not exceed thermal flexibility constraints
        bool
        flexibility_check();

        // collects segment lengths from each segment along a path, stores them separately in the x, y, z directions
        std::vector<warthog::pipe_segment>
        get_segment_lengths(std::vector<std::vector<uint32_t>> path, double diameter);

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
        supported_bends_check(uint32_t& num_unsupported_bends, std::vector<std::tuple<uint32_t, uint32_t>>& unsupported_bend_ids);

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
        int32_t
        get_solution_cost(std::vector<int32_t> supports);

        int32_t
        get_cost_by_length();

        int32_t
        get_seg_length(int32_t nid1, int32_t nid2);

        int32_t
        get_cost_by_bends();

        warthog::piperouting::bend_type
        get_bend_type(int32_t nid1, int32_t nid2, int32_t nid3);
        
        warthog::piperouting::support_type
        get_support_type(uint32_t nid);

        int32_t
        get_cost_by_supports(std::vector<int32_t> supports);
        
        // computes the direction of travel; from a node n1 to a node n2.
        warthog::jps3D::direction
        compute_direction(uint32_t n1_id, uint32_t n2_id);

        // computes the direction of travel; from a node n1 to a node n2.
        warthog::jps3D::direction
        compute_direction_xyz(std::vector<uint32_t> n1_id, std::vector<uint32_t> n2_id);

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
                before_end = end - support_map_->width();
            }
            else if(dir == warthog::jps3D::direction::SOUTH)
            {
                before_end = end + support_map_->width();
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
                before_end = end - support_map_->width() * support_map_->height();
            }
            else if(dir == warthog::jps3D::direction::DOWN)
            {
                before_end = end + support_map_->width() * support_map_->height();
            }
            else
            {
                std::cerr << "Invalid direction for nozzle path" << std::endl;
                return path;
            }
            path = {(warthog::sn_id_t)start, (warthog::sn_id_t)before_end};
            return path;
        }
        
        // read a .pipe file
        std::vector<std::vector<double>>
        read_pipe_file(std::string filename)
        {
            std::vector<std::vector<double>> pipes;
            std::ifstream infile;
            infile.open(filename);
            if(infile.is_open())
            {
                std::string header;
                std::getline(infile, header);
                int num_pipes = std::stoi(header);
                // std::cout << "Reading " << num_pipes << " pipes from " << filename << std::endl;
                
                // read as many pipes as the header indicates
                for(int i = 0; i < num_pipes; i++)
                {
                    std::string line;
                    std::getline(infile, line);
                    std::vector<double> pipe;
                    std::istringstream iss(line);
                    std::string pipe_id_str;
                    iss >> pipe_id_str; // need to remove P[129]
                    // std::cout << "Pipe ID: " << pipe_id_str.substr(1) << std::endl;
                    double pipe_id = (double)std::stoi(pipe_id_str.substr(1));
                    pipe.push_back(pipe_id);
                    double val;
                    while(iss >> val)
                    {
                        pipe.push_back(val);
                    }
                    
                    // read as many segments as the pipe indicates
                    int num_segs = pipe[1];
                    for(int j = 0; j < num_segs; j++)
                    {
                        std::getline(infile, line);
                        std::istringstream iss(line);
                        std::string seg_id_str;
                        iss >> seg_id_str;  // need to remove Pipe_P129_Segm_[0001]_
                        // std::cout << "Segment ID: " << seg_id_str.substr(15,4) << std::endl;
                        double seg_id = (double)std::stoi(seg_id_str.substr(15, 4));
                        pipe.push_back(seg_id);
                        while(iss >> val)
                        {
                            pipe.push_back(val);
                        }
                    }
                    // print(pipe)
                    // for(auto& p : pipe)
                    // {
                    //     std::cout << p << " ";
                    // }
                    // std::cout << std::endl;
                    pipes.push_back(pipe);
                }
            }
            else
            {
                std::cerr << "Error: could not open file " << filename << std::endl;
            }
            infile.close();
            return pipes;
        }

        std::vector<std::vector<uint32_t>>
        get_bends_path_from_pipe(std::vector<double> pipe)
        {
            std::vector<std::vector<uint32_t>> path;
            int num_segs = pipe[1];
            for(int i = 0; i < num_segs; i++)
            {
                int seg_ind = 3 + i * 8;
                uint32_t bend_id = pipe[seg_ind];
                uint32_t bend_sx = pipe[seg_ind + 1];
                uint32_t bend_sy = pipe[seg_ind + 2];
                uint32_t bend_sz = pipe[seg_ind + 3];
                path.push_back({bend_sz, bend_sy, bend_sx});
            }
            int seg_ind = 3 + (num_segs-1) * 8;
            uint32_t bend_ex = pipe[seg_ind + 4];
            uint32_t bend_ey = pipe[seg_ind + 5];
            uint32_t bend_ez = pipe[seg_ind + 6];
            path.push_back({bend_ez, bend_ey, bend_ex});
            return path;
        }

        std::vector<std::tuple<int, double>>
        get_stress_from_pipe(std::vector<double> pipe)
        {
            std::vector<std::tuple<int, double>> overstressed;
            int num_segs = pipe[1];
            for(int i = 0; i < num_segs; i++)
            {
                int seg_ind = 3 + i * 8;
                double stress = pipe[seg_ind + 7];
                if (stress >= 1.0)
                {
                    overstressed.push_back(std::tuple(i, stress));
                }
            }
            return overstressed;
        }
        
        void
        set_paths(std::vector<std::vector<uint32_t>> paths)
        {
            paths_ = paths;
        }

        void
        set_paths_xyz(std::vector<std::vector<std::vector<uint32_t>>> paths)
        {
            paths_xyz_ = paths;
        }
        
        // converts a full path to a list of bend nodes
        std::vector<uint32_t>
        path_to_bends(std::vector<uint32_t> path);

        std::vector<std::vector<uint32_t>>
        get_paths()
        {
            return paths_;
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
        get_flex_anal_metrics(std::ostream& os)
        {
            os << "Flexibility Analysis Metrics: " << std::endl;
            os << "Max Stress: " << flex_anal_metrics_.max_stress << std::endl;
            os << "Axis Max Deflection: " << std::endl;
            for(auto& axis : flex_anal_metrics_.axis_max_deflection)
            {
                os << axis << " ";
            }

            std::vector<int> f_i = {};
            for(auto& segment : flex_anal_metrics_.failed_segments)
            {
                f_i.push_back(std::get<1>(segment));
            }
            std::sort(f_i.begin(), f_i.end());
            int num_failed_instances = std::unique(f_i.begin(), f_i.end()) - f_i.begin();

            os << "\nFailed Instances: " << num_failed_instances << "\n";
            os << "Failed Segments (" << flex_anal_metrics_.failed_segments.size() << "): " << std::endl;
            for(auto& segment : flex_anal_metrics_.failed_segments)
            {
                int32_t sx, sy, sz, ex, ey, ez;
                sx = std::get<3>(segment)[0]; sy = std::get<3>(segment)[1]; sz = std::get<3>(segment)[2];
                ex = std::get<4>(segment)[0]; ey = std::get<4>(segment)[1]; ez = std::get<4>(segment)[2];
                os << "Inst " << std::get<1>(segment)
                        << ", Segment " << std::get<2>(segment)
                        << ": " << " ("
                        << sx << ", " << sy << ", " << sz << ")" 
                        << " --> " << "("
                        << ex << ", " << ey << ", " << ez << ")"
                        << ". aS_E: " << std::get<5>(segment)
                        << ", S_A: " << std::get<6>(segment)
                        << ", sUB: " << std::get<7>(segment)
                        << ", Stress Ratio: " << std::get<8>(segment)
                        << "\n";
            }
        }

        warthog::flexanal
        access_flex_anal_metrics()
        {
            return flex_anal_metrics_;
        }

        void
        write_metrics(std::string out)
        {
            std::ofstream outfile;
            outfile.open(out);
            outfile
                << "id\tseg_id\tstart\tend\tlen\tvoxlen\taxis\tdiameter\taS_E\tS_A\tsUB\tdeltaMax\tstress_ratio\n";
            for(auto& segment : flex_anal_metrics_.segments)
            {
                outfile << std::get<1>(segment) << "\t"             // pipe_id
                        << std::get<2>(segment) << "\t"             // seg_id
                        << 0 << "\t"             // start node_id
                        << 0 << "\t"             // end node_id
                        << std::get<0>(segment).length << "\t"      // segment length
                        << std::get<0>(segment).voxlength << "\t"   // segment length (voxels)
                        << std::get<0>(segment).axis << "\t"        // axis (direction)
                        << std::get<0>(segment).diameter << "\t"    // diameter
                        << std::get<5>(segment) << "\t"             // actual stress aS_E
                        << std::get<6>(segment) << "\t"             // allowable stress S_A
                        << std::get<7>(segment) << "\t"             // stress Upper Bound
                        << std::get<7>(segment) * std::get<8>(segment) << "\t"             // maximum deflection (deltaMax)
                        << std::get<8>(segment) << "\n";            // stress ratio
            }
            outfile.close();
        }

    private:
        warthog::expansion_policy* expander_;
        warthog::voxelmap* support_map_;                     // map of module support zones (for bends)
        warthog::voxelmap* free_support_map_;                // map of free support zones (for bends)
        
        
        std::vector<std::vector<uint32_t>> paths_;           // solution paths for each pipe (each path is a vector of jumpnode ids - bends)
        std::vector<std::vector<std::vector<uint32_t>>> paths_xyz_;           // solution paths for each pipe (each path is a vector of {x,y,z} - bends)
        std::vector<std::vector<uint32_t>> alternatives_;    // alternative paths for each pipe that satisfy constraints
        
        int32_t min_height_cutoff_;                          // min height allowed for pipes to be near the ground
        
        static constexpr double dMmPerFt_ = 304.8;           // conversion factor from mm to ft
        static constexpr double dInPerFt_ = 12.0;            // conversion factor from in to ft
        static constexpr double dMmPerIn_ = dMmPerFt_ / dInPerFt_;
        static constexpr double dMmPer10Cm_ = 100.0;         // conversion factor from 10cm to mm
                
        std::vector<double> unit_thermal_expansion_;       // thermal expansion of each pipe material (assume same ordering by pipe ID as paths_)
        std::vector<double> costs_by_length;               // pipe segment length
        std::vector<double> costs_by_bend;                 // bend angle (type)
        std::vector<double> costs_by_support;              // support zone (free/SZ/unsupported)
        
        std::vector<double> modulus_of_elasticity_;                    // modulus of elasticity
        std::vector<double> external_pipe_diameters_;                   // external pipe diameter
        std::vector<double> allowable_stress_;                         // allowable stress
        
        // statistic tracking
        warthog::flexanal flex_anal_metrics_;
};

}

#endif // PIPE_ROUTING_BASE_H
