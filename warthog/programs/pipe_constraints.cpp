// pipe_constraints.cpp
//
// Used for running post-processing feasibility checks
// on existing solutions for pipes routing problems.
//
// @author: tnobes
// @created: 04/07/2024
//

#include "cfg.h"
#include "flexible_astar.h"
#include "voxelmap.h"
#include "voxelmap_expansion_policy.h"
#include "jps6c_expansion_policy.h"
#include "jps26c_expansion_policy.h"
#include "manhattan3D_heuristic.h"
#include "voxel_heuristic.h"
#include "scenario_manager.h"
#include "timer.h"
#include "getopt.h"
#include "pipe_routing_base.h"

#include <filesystem>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <memory>

// display program help on startup
int print_help = 0;
// add all constraints to checks
int all_constraints = 0;
// add thermal flexibility check
int flex_analysis = 0;
//  halts execution if FA failed (similar to check_optimal)
int check_fa = 0;
// add supported bends check
int supp_bends = 0;
// add segment lengths check
int seg_lengths = 0;
// add safety distance check
int safety_dist = 0;
// define costs for objective function
int len_cost = 0;
int bend_cost = 0;
int supp_cost = 0;
int unsupp_cost = 0;
int mzn_unit = 0;
// add nozzle lengths and directions check
int nozzle_lengths = 0;

void
help()
{
	std::cerr
	<< "The following are valid parameters for RUNNING feasibility checks:\n"
	<< "\t--sol [solution_file] (required; provide search output - MUST include solution paths)\n"
	<< "\t--supp_map [map_file] (required; provide path to a .3dmap)\n"
	<< "\t--all optional; enables all feasibility checks) \n"
    << "\t--fa optional; enables flexibility analysis\n"
	<< "\n";
}

void
feasibility_checks(warthog::scenario_manager& scenmgr, std::string suppname, std::string free_suppname, std::string rackname)
{
    // initialise pipe routing utils & solutions
    warthog::voxelmap supp_map(suppname.c_str());
    warthog::voxelmap free_supp_map(free_suppname.c_str());
    warthog::voxelmap rack_map(rackname.c_str());
    warthog::piperouting pr(&supp_map, &free_supp_map, &rack_map); // NB: requires a voxelmap to convert IDs to coords
    warthog::search_output so = scenmgr.get_search_output();
    pr.set_paths(so.spaths);
    
    // convert paths from node_ids to bends
    std::vector<std::vector<uint32_t>> bends;
    for(int k=0; k < pr.get_paths().size(); k++)
    {
        bends.push_back(pr.path_to_bends(pr.get_paths()[k]));
    }
    pr.set_paths(bends);
    
    // initialise important constants
    std::vector<std::tuple<double, int>> diameters;
    for(int k=0; k < so.diams.size(); k++)
    {
        diameters.push_back(std::make_tuple(so.diams[k], k));
    }
    pr.set_external_pipe_diameters(diameters);
    pr.set_min_segment_lengths(diameters);
    pr.set_max_segment_lengths(diameters.size());
    
    // flexibility analysis
    if(flex_analysis)
    {
        // initialise flex analaysis constants
        pr.set_unit_thermal_expansion(std::vector<double>(diameters.size(), 0.078));
        pr.set_allowable_stress(std::vector<double>(diameters.size(), 21625.0));
        pr.set_modulus_of_elasticity(std::vector<double>(diameters.size(), 29.0e6));
        
        // perform flexibility analysis
        int num_failed_segs = pr.flexibility_check();
        
        // halt execution if we demand pipes to be flexible
        if(check_fa && num_failed_segs > 0)
        {
            std::cout << "FA: " << num_failed_segs << " segments failed\n";
        }
        
        // write fa metrics for each pipe
        pr.write_fa_metrics(std::cout);
    }
    
    // supported bends check
    if(supp_bends)
    {
        int supp_feas = pr.supported_bends_check();
        pr.write_supp_bend_metrics(std::cout);
        if(!supp_feas)
        {
            std::cout << "Supported bends check failed\n";
        }
    }
    
    // minimum and maximum segment lengths check
    if(seg_lengths)
    {
        int seg_feas = pr.segment_length_check();
        pr.write_seg_len_metrics(std::cout);
        if(!seg_feas)
        {
            std::cout << "Segment length check failed\n";
        }
    }
    
    // if(safety_dist)
    // {
    //     check_safety_distance();
    // }
    
    // if(nozzle_lengths)
    // {
    //     check_nozzle_lengths_and_directions();
    // }
}

void
mzn_chall_checks(warthog::scenario_manager& scenmgr, std::string suppname, std::string free_suppname, std::string rackname,
                std::vector<std::string> len_costs, std::vector<std::string> bend_costs,
                std::vector<std::string> supp_costs, std::vector<std::string> unsupp_costs,
                std::vector<std::string> mzn_len_unit_mm_vals, double mm_per_vox)
{
    // initialise pipe routing utils & solutions
    warthog::voxelmap supp_map(suppname.c_str());
    warthog::voxelmap free_supp_map(free_suppname.c_str());
    warthog::voxelmap rack_map(rackname.c_str());
    warthog::piperouting pr(&supp_map, &free_supp_map, &rack_map); // NB: requires a voxelmap to convert IDs to coords
    pr.set_dMmPer10Cm(mm_per_vox); // default 200mm (MZN Chall 2017)
    warthog::search_output so = scenmgr.get_search_output();
    
    // // hardcode paths
    // std::vector<std::vector<int32_t>> path = {
    //     {649, 92, 145}, {649, 62, 145}, {652, 62, 145}, {652, 62, 17},
    //     {650, 62, 17}, {650, 54, 17}, {650, 54, 15}
    // };
    // // Convert all (x, y, z) coordinates in the path to padded node IDs
    // std::vector<uint32_t> unpadded_node_ids;
    // for (const auto& coord : path)
    // {
    //     uint32_t node_id = supp_map.to_unpadded_id(coord[0], coord[1], coord[2]);
    //     unpadded_node_ids.push_back(node_id);
    // }
    // // Replace the hardcoded path with the padded node IDs
    // std::vector<std::vector<uint32_t>> unpadded_paths = {unpadded_node_ids};
    // pr.set_paths(unpadded_paths);
    
    
    pr.set_paths(so.spaths);
    
    // convert paths from node_ids to bends
    std::vector<std::vector<uint32_t>> bends;
    for(int k=0; k < pr.get_paths().size(); k++)
    {
        bends.push_back(pr.path_to_bends(pr.get_paths()[k]));
    }
    pr.set_paths(bends);
    
    // initialise important constants
    std::vector<std::tuple<double, int>> diameters;
    for(int k=0; k < so.diams.size(); k++)
    {
        diameters.push_back(std::make_tuple(so.diams[k], k));
    }
    pr.set_external_pipe_diameters(diameters);
    pr.set_min_segment_lengths(diameters);
    pr.set_max_segment_lengths(diameters.size());
    
    // flexibility analysis
    if(flex_analysis)
    {
        // initialise flex analaysis constants
        pr.set_unit_thermal_expansion(std::vector<double>(diameters.size(), 0.078));
        pr.set_allowable_stress(std::vector<double>(diameters.size(), 21625.0));
        pr.set_modulus_of_elasticity(std::vector<double>(diameters.size(), 29.0e6));
        
        // perform flexibility analysis
        int num_failed_segs = pr.flexibility_check();
        
        // halt execution if we demand pipes to be flexible
        if(check_fa && num_failed_segs > 0)
        {
            std::cout << "FA: " << num_failed_segs << " segments failed\n";
        }
        
        // write fa metrics for each pipe
        pr.write_fa_metrics(std::cout);
    }

    // minimum and maximum segment lengths check
    if(seg_lengths)
    {
        std::cout << "Segment length check\n";
        int seg_feas = pr.segment_length_check();
        pr.write_seg_len_metrics(std::cout);
        if(!seg_feas)
        {
            std::cout << "Segment length check failed\n";
        }
    }

    // supported bends check
    if(supp_bends)
    {
        std::cout << "Supported bends check\n";
        int supp_feas = pr.supported_bends_check();
        pr.write_supp_bend_metrics(std::cout);
        if(!supp_feas)
        {
            std::cout << "Supported bends check failed\n";
        }
    }
    
    std::cout << "Calculating objective cost\n";
    // calculate the OBJECTIVE solution cost
    double p_m_cost = std::stod(len_costs[0].c_str());
    double b_cost = std::stod(bend_costs[0].c_str());
    double sz_cost = std::stod(supp_costs[0].c_str());
    double unsupp_cost;
    if(unsupp_costs.size() == 0) { unsupp_cost = DBL_MAX; }
    else { unsupp_cost = std::stod(unsupp_costs[0].c_str()); }
    double mzn_len_unit_mm = std::stod(mzn_len_unit_mm_vals[0].c_str());
    pr.set_cost_by_length(std::vector<double>(diameters.size(), p_m_cost)); // default $200 p/ meter (MZN Chall 2017)
    pr.set_cost_by_bends(std::vector<double>(diameters.size(), b_cost)); // default 2x per meter cost (MZN Chall 2017)
    pr.set_cost_by_supports(std::vector<double>(diameters.size(), sz_cost)); // default 10x per meter cost (MZN Chall 2017)
    pr.set_cost_by_supp_type(std::unordered_map<warthog::piperouting::support_type, double>{
        {warthog::piperouting::support_type::FREE, 0},
        {warthog::piperouting::support_type::UNSUPP, unsupp_cost},
        {warthog::piperouting::support_type::SUPP, sz_cost}
    });
    pr.set_len_unit(mzn_len_unit_mm); // default 200mm (MZN Chall 2017)
    int32_t objective = pr.get_solution_cost();
    pr.write_objective_metrics(std::cout);
    
}

int
main(int argc, char** argv)
{
	// parse arguments
	warthog::util::param valid_args[] =
	{
		{"sol",  required_argument, 0, 0},
		{"supp_map",  required_argument, 0, 0},
		{"free_supp_map",  required_argument, 0, 0},
		{"rack_map",  required_argument, 0, 0},
        {"len_cost", required_argument, &len_cost, 1},
        {"bend_cost",  required_argument, &bend_cost, 1},
        {"supp_cost",  required_argument, &supp_cost, 1},
        {"unsupp_cost",  required_argument, &unsupp_cost, 1},
        {"mzn_len_unit_mm", required_argument, &mzn_unit, 1},
        {"mm_per_vox", required_argument, 0, 1},
		{"all",  no_argument, &all_constraints, 1},
        {"fa",  no_argument, &flex_analysis, 1},
        {"sb",  no_argument, &supp_bends, 1},
        {"sl",  no_argument, &seg_lengths, 1},
        {"sd",  no_argument, &safety_dist, 1},
        {"nl",  no_argument, &nozzle_lengths, 1},
		{"help", no_argument, &print_help, 1},
		{0, 0, 0, 0}
	};

	warthog::util::cfg cfg;
	cfg.parse_args(argc, argv, "a:b:c:def", valid_args);

	if(argc == 1 || print_help)
	{
		help();
		exit(0);
	}

	std::string solfile = cfg.get_param_value("sol");
	if(solfile == "")
	{
		help();
		exit(0);
	}
	std::string supp_map = cfg.get_param_value("supp_map");
    if(supp_map == "")
	{
		help();
		exit(0);
	}
	std::string free_supp_map = cfg.get_param_value("free_supp_map");
    if(free_supp_map == "")
	{
		help();
		exit(0);
	}
	std::string rack_map = cfg.get_param_value("rack_map");
    if(rack_map == "")
	{
		help();
		exit(0);
	}

	// sets the voxel size in mm per voxel
    double mm_per_vox;
	if(cfg.get_num_values("mm_per_vox") > 0)
    {
        std::string val = cfg.get_param_value("mm_per_vox");
        mm_per_vox = std::stod(val);
    }
    else
    {
        // default value is 10cm per voxel
        mm_per_vox = 100.0;
    }

    // specify objective costs
	std::vector<std::string> len_costs;
	while(cfg.get_num_values("len_cost") > 0)
	{
		std::string val = cfg.get_param_value("len_cost");
		len_costs.push_back(val);
	}
	std::vector<std::string> bend_costs;
	while(cfg.get_num_values("bend_cost") > 0)
	{
		std::string val = cfg.get_param_value("bend_cost");
		bend_costs.push_back(val);
	}
	std::vector<std::string> supp_costs;
	while(cfg.get_num_values("supp_cost") > 0)
	{
		std::string val = cfg.get_param_value("supp_cost");
		supp_costs.push_back(val);
	}
	std::vector<std::string> unsupp_costs;
    while(cfg.get_num_values("unsupp_cost") > 0)
	{
		std::string val = cfg.get_param_value("unsupp_cost");
		unsupp_costs.push_back(val);
	}
	std::vector<std::string> mzn_len_unit_val;
	while(cfg.get_num_values("mzn_len_unit_mm") > 0)
	{
		std::string val = cfg.get_param_value("mzn_len_unit_mm");
		mzn_len_unit_val.push_back(val);
	}

	// load up the instances
	warthog::scenario_manager scenmgr;
	scenmgr.load_search_output(solfile.c_str());
    
    if(all_constraints)
    {
        flex_analysis = true;
        supp_bends = true;
        seg_lengths = true;
        safety_dist = true;
        nozzle_lengths = true;
    }
    // feasibility_checks(scenmgr, supp_map);
    
    mzn_chall_checks(scenmgr, supp_map, free_supp_map, rack_map, len_costs, bend_costs, supp_costs, unsupp_costs, mzn_len_unit_val, mm_per_vox);
}


