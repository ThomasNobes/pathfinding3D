// pipe_routing.cpp
//
// Pulls together a variety of different algorithms
// for pathfinding on grid graphs.
//
// @author: tnobes, dharabor
// @created: 2024-07-31
//

#include "cfg.h"
#include "constants.h"
#include "pr_astar.h"
#include "voxelmap.h"
#include "voxelmap_expansion_policy.h"
#include "jps6c_pr_expansion_policy.h"
#include "jps6c_pr_prune_expansion_policy.h"
#include "voxel_heuristic.h"
#include "scenario_manager.h"
#include "timer.h"
#include "unbounded_bounding_policy.h"
#include "constant_bounding_policy.h"
#include "adaptive_bounding_policy.h"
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

// check computed solutions are optimal
int checkopt = 0;
// print debugging info during search
int verbose = 0;
// add solution path and map dims to output
int solpath = 0;
// add map dimensions to output
int mapdims = 0;
// ignore loading map an additional time for sanity checking start/goal locations
int scen_sanity_check = 1;
// swap priority queue for a heap-on-top queue
int hotq = 0;
// run as a Pipe-Routing (PR) problem (previous paths are blocked)
int piperoute = 0;
// run Pipe-Routing with obstacle dilation (by pipe radius)
int dilation = 0;
// order pipe radius by increasing diameter (defualt is decreasing)
int rev_dilation = 0;
// run Pipe-Routing with pruning of nodes by constraint feasibility
int constraint_pruning = 0;
// display program help on startup
int print_help = 0;

void
help()
{
	std::cerr
		<< "==> manual <==\n"
		<< "This program solves pipe routing problems\n\n";

	std::cerr
	<< "The following are valid parameters for SOLVING instances:\n"
	<< "\t--alg [alg] (required) [val] (optional; provide an algorithm-specific parameter)\n"
	<< "\t--scen [scen file] (required) \n"
	<< "\t--map [map file] (optional; specify this to override map values in scen file) \n"
	<< "\t--hotq [hotq_weight] (optional; specify this to use a Heap-on-Top queue)\n"
	<< "\t--piperoute (optional; runs as a Pipe-Routing problem where previous paths are filled-in)\n"
	<< "\t--checkopt (optional; compare solution costs against values in the scen file)\n"
	<< "\t--verbose (optional; prints debugging info when compiled with debug symbols)\n"
	<< "\t--mapdims (optional; adds map dimensions to output)\n"
	<< "\t--sol (optional; adds solution path and map dimensions to output)\n"
	<< "Invoking the program this way solves all instances in [scen file] with algorithm [alg]\n"
	<< "Currently recognised values for [alg]:\n"
	<< "\tpr\n\n";
}

bool
check_optimality(warthog::solution& sol, warthog::experiment* exp)
{
	uint32_t precision = 2;
	double epsilon = (1.0 / (int)pow(10, precision)) / 2;
	double delta = fabs(sol.sum_of_edge_costs_ - exp->distance());

	if( fabs(delta - epsilon) > epsilon)
	{
		std::stringstream strpathlen;
		strpathlen << std::fixed << std::setprecision(exp->precision());
		strpathlen << sol.sum_of_edge_costs_;

		std::stringstream stroptlen;
		stroptlen << std::fixed << std::setprecision(exp->precision());
		stroptlen << exp->distance();

		std::cerr << std::setprecision(exp->precision());
		std::cerr << "optimality check failed!" << std::endl;
		std::cerr << std::endl;
		std::cerr << "optimal path length: "<<stroptlen.str()
			<<" computed length: ";
		std::cerr << strpathlen.str()<<std::endl;
		std::cerr << "precision: " << precision << " epsilon: "<<epsilon<<std::endl;
		std::cerr<< "delta: "<< delta << std::endl;
		exit(1);
	}
	return true;
}

void
flip_instances(warthog::piperouting pr, warthog::experiment* exp, warthog::experiment* pr_exp,
        uint32_t& start_touchid, uint32_t& goal_touchid, uint32_t& startid, uint32_t& goalid)
{
    // height of ground support region (3 meters) -> 3000mm = 30 x 10cm(voxel)
    uint32_t voxel_dist_from_ground = 3000 / pr.dMmPer10Cm_;
    
    // flip instance in order to search from higher Z-val to lower Z-val
    if(exp->goalz() > exp->startz())
    {
        // if one nozzle is outside of the ground-supported region (3 meters)
        if(std::max(exp->startz(), exp->goalz()) > voxel_dist_from_ground)
        {
            uint32_t tmpid = startid;
            startid = goalid;
            goalid = tmpid;

            tmpid = start_touchid;
            start_touchid = goal_touchid;
            goal_touchid = tmpid;
        }
        // if both nozzles are below the ground-supported region (3 meters) 
        // then instead swap the order based on which smaller diff between dx, dy
        else
        {
            // TODO: is there a preferred direction in the x/y axis? 
            // perhaps preference the start/goal inside a skirt.
        }
    }
}


template <class Astar, class Expander>
void
run_experiment(warthog::scenario_manager& scenmgr, Astar& astar, 
        Expander& expander, warthog::piperouting& pr, std::string alg_name)
{
    // initialise output formatting header
	std::cout
		<< "id\talg\texpanded\tgenerated\treopen\tsurplus\theapops"
		<< "\tnanos\tpcost\tplen\tpfill\tdiam\tscanned\tmap";
	if(mapdims || solpath){ std::cout << "\tmapwidth\tmapheight\tmapdepth"; }
    if(constraint_pruning) { std::cout << "\tpruned_supp\tpruned_seglen"; }
    if(dilation) { std::cout << "\trestore_nanos\tdilation_nanos"; }
	if(solpath) { std::cout << "\tsolpath"; }
	std::cout << "\n";

    
    // reads and stores the diameter of each experiment
    std::vector<std::tuple<double, int>> diameters;
    for(int i=0; i < scenmgr.num_experiments(); i++)
    {
        warthog::experiment* exp = scenmgr.get_experiment(i);
        double diameter = exp->distance(); // diameter is stored in the distance variable
        diameters.push_back(std::make_tuple(diameter, i));
    }
    // order instances by diameter
    std::sort(diameters.begin(), diameters.end());
    // reverse order to search from largest to smallest diameter
    if(!rev_dilation) { std::reverse(diameters.begin(), diameters.end()); }

    // set a series of pipe_routing constraint constants
    pr.set_unit_thermal_expansion(std::vector<double>(diameters.size(), 0.078));
    pr.set_external_pipe_diameters(diameters);
    pr.set_allowable_stress(std::vector<double>(diameters.size(), 21625.0));
    pr.set_modulus_of_elasticity(std::vector<double>(diameters.size(), 29.0e6));    
    pr.set_min_segment_lengths(diameters);
    pr.set_max_segment_lengths(diameters.size());

    // used for initialising nozzle segments & their dilated represenation.
    std::vector<warthog::pipe_instance> nozzle_segments;
    std::vector<std::array<warthog::bounding_box, 2>> dilated_nozzle_segments;
    for(unsigned int j=0; j < scenmgr.num_experiments(); j++)
	{
        int i = std::get<1>(diameters[j]);
        double diameter = std::get<0>(diameters[j]);
        
		warthog::experiment* exp = scenmgr.get_experiment(i);
        warthog::experiment* pr_exp = scenmgr.get_pr_experiment(i);

		uint32_t startid = exp->startz() * exp->mapwidth() * exp->mapheight()
				+ exp->starty() * exp->mapwidth() + exp->startx();
		uint32_t goalid = exp->goalz() * exp->mapwidth() * exp->mapheight()
				+ exp->goaly() * exp->mapwidth()+ exp->goalx();
        
        uint32_t start_touchid = pr_exp->startz() * pr_exp->mapwidth() * pr_exp->mapheight()
                + pr_exp->starty() * pr_exp->mapwidth() + pr_exp->startx();
        uint32_t goal_touchid = pr_exp->goalz() * pr_exp->mapwidth() * pr_exp->mapheight()
                + pr_exp->goaly() * pr_exp->mapwidth()+ pr_exp->goalx();

        warthog::pipe_instance pipe = {
            pr.init_segment(start_touchid, startid, diameter),
            pr.init_segment(goal_touchid, goalid, diameter)
        };
        nozzle_segments.push_back(pipe);
        
        if(dilation)
        {
            int dilation_radius = std::ceil(diameter / 2.0 / pr.dMmPer10Cm_);
            // construct the dilated bounding box for nozzle segments of each pipe
            std::array<warthog::bounding_box, 2> dilated_nozzles = {
                pr.dilate_nozzle(pipe.start_nozzle.touch, pipe.start_nozzle.start, dilation_radius),
                pr.dilate_nozzle(pipe.end_nozzle.touch, pipe.end_nozzle.start, dilation_radius)
            };
            dilated_nozzle_segments.push_back(dilated_nozzles);
        }
    }

    bool first_run = true;
    int curr_diam = 0;
	for(unsigned int j=0; j < scenmgr.num_experiments(); j++)
	{
        // load instances by diameter
        int i = std::get<1>(diameters[j]);
        // load instances in scenario order
        // int i = j;

		warthog::experiment* exp = scenmgr.get_experiment(i);
        warthog::experiment* pr_exp = scenmgr.get_pr_experiment(i);
        warthog::experiment* skirt_box = scenmgr.get_skirt_bounding_box(i);

        warthog::pipe_instance curr_pipe = nozzle_segments[j];
        uint32_t start_touchid = curr_pipe.start_nozzle.touch;
        uint32_t startid = curr_pipe.start_nozzle.start;
        uint32_t goal_touchid = curr_pipe.end_nozzle.touch;
        uint32_t goalid = curr_pipe.end_nozzle.start;

        // change direction of search for better pipe-favourable behaviour
        flip_instances(pr, exp, pr_exp, start_touchid, goal_touchid, startid, goalid);

        // prepare for dilation by restoring the map to its original state
        double restore_time, dilation_time;
        double next_diam = std::get<0>(diameters[j]);
        int dilation_radius = std::ceil(next_diam / 2.0 / pr.dMmPer10Cm_);
        if(dilation)
        // if(dilation && curr_diam != dilation_radius)
        {
            // restore map to original state
            warthog::timer dilation_timer;
            dilation_timer.start();
            if(!first_run) { expander.restore_map(); }
            expander.restore_map();
            restore_time = dilation_timer.elapsed_time_nano();
        }
        
        // remove skirt voxels from obstacles for current instance (if we start inside a skirt)
        bool in_skirt = skirt_box->distance(); // in_skirt is stored in the distance variable
        if(in_skirt)
        {
            // need to free skirt voxels (only if the current instance nozzles start inside a skirt)
            bool free = true;
            bool update_base_map = false;
            expander.set_wall_voxels(free, update_base_map, skirt_box->startx(), skirt_box->starty(), skirt_box->startz(),
                skirt_box->goalx(), skirt_box->goaly(), skirt_box->goalz());
            // TODO: ensure skirt voxels dont overlap obstacles (allow entry into modules)
        }

        // dilate the map by the current pipe's radius (we search a feasible path for pipe center)
        if(dilation && dilation_radius > 0) // ignore dilation if at voxel resolution
        // if(dilation && curr_diam != dilation_radius && dilation_radius > 0)
        { 
            // std::cout << "dilating the nozzles" << std::endl;
            warthog::timer dilation_timer;
            dilation_timer.start();
            bool free = false, update_base_map = false;
            // fill-in pipe nozzles as obstacles prio to dilation
            for(int k = 0; k < nozzle_segments.size(); k++)
            {
                // std::cout << "filling in pipe " << k << " | " << i << std::endl;
                if(k == i) { continue; } // skip the current pipe to avoid double dilation
                std::array<warthog::bounding_box, 2> pipe = dilated_nozzle_segments[k];
                for(int n = 0; n < 2; n++)
                {
                    int front_x = pipe[n].x1;
                    int front_y = pipe[n].y1;
                    int front_z = pipe[n].z1;
                    int back_x = pipe[n].x2;
                    int back_y = pipe[n].y2;
                    int back_z = pipe[n].z2;
                    
                    expander.set_wall_voxels(free, update_base_map, front_x, front_y, front_z, back_x, back_y, back_z);
                }
            }
            // dilate map according to the current diameter
            // std::cout << "dilating the map" << std::endl;
            expander.dilate3D(dilation_radius);
            dilation_time = dilation_timer.elapsed_time_nano();
            curr_diam = next_diam;
            first_run = false;
            
            // shift current nozzles to be outside of dilated obstacles
            pr.shift_nozzles(start_touchid, goal_touchid, startid, goalid, dilation_radius);
        }

        // need to free the start/goal locations (were obstacles for higher priority pipes)
        expander.fill({(warthog::sn_id_t)startid}, true); // free = true,
        expander.fill({(warthog::sn_id_t)goalid}, true);  // filled = false

		warthog::problem_instance pi(startid, goalid, verbose);
		warthog::solution sol;

        expander.set_min_seglen(pr.get_min_segment_lengths()[i]);
		astar.get_path(pi, sol);

		std::cout
			<< i<<"\t"
			<< alg_name << "\t"
			<< sol.met_.nodes_expanded_ << "\t"
			<< sol.met_.nodes_generated_ << "\t"
			<< sol.met_.nodes_reopen_ << "\t"
			<< sol.met_.nodes_surplus_ << "\t"
			<< sol.met_.heap_ops_ << "\t"
			<< sol.met_.time_elapsed_nano_ << "\t"
			<< sol.sum_of_edge_costs_ << "\t"
			<< (sol.path_.size()-1) << "\t"
            << piperoute << "\t"
            << std::get<0>(diameters[j]) << "\t"
            << expander.get_nodes_scanned() << "\t"
			<< scenmgr.last_file_loaded();
		if(mapdims || solpath)
		{
			std::cout
				<< "\t" << exp->mapwidth()
				<< "\t" << exp->mapheight()
				<< "\t" << exp->mapdepth();
		}
        if(constraint_pruning)
        {
            std::cout
                << "\t" << expander.get_nodes_pruned_supp()
                << "\t" << expander.get_nodes_pruned_seglen();
        }
        if(dilation)
        {
            std::cout
                << "\t" << restore_time
                << "\t" << dilation_time;
        }
		if(solpath && !piperoute) { sol.print_path(std::cout); }

        // post-processing for pipe routing feasibility & metrics
        if(sol.path_.size() > 0)
        {
            // adds touch points to the path ahead of flexibility analysis
            std::vector<warthog::sn_id_t> path_with_touches = pr.add_touch_points(sol.path_, start_touchid, goal_touchid);
            std::vector<uint32_t> filled_path = expander.fill_path(path_with_touches);
            pr.add_path(filled_path);
            if(solpath && piperoute)
            {
                std::cout << "\tpath=";
                for(auto &state : path_with_touches) { std::cout << state << " "; }
            }
        }
        else
        {
            pr.add_path(sol.path_);
        }

        // terminate metric line
        std::cout << std::endl;

		if(checkopt) { check_optimality(sol, exp); }

		if(piperoute) { astar.fill(sol.path_, false, true); } // fill-in path as an obstacle for future pipes
        
        if(in_skirt)
        {
            bool free = false;
            bool update_base_map = false;
            // need to re-fill skirts as obstacles for future pipes
            expander.set_wall_voxels(free, update_base_map, skirt_box->startx(), skirt_box->starty(), skirt_box->startz(),
                skirt_box->goalx(), skirt_box->goaly(), skirt_box->goalz());
        }
	}
}

void
run_pipe_routing(warthog::scenario_manager& scenmgr, std::string mapname,
        std::vector<std::string> pr_vals, std::string alg_name, double mm_per_vox)
{
    // search with 6-connected JPS
	warthog::voxelmap map(mapname.c_str());
    warthog::voxelmap supp_map(pr_vals[1].c_str());
    warthog::voxelmap free_supp_map(pr_vals[2].c_str());
    warthog::voxelmap rack_map(pr_vals[3].c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps6c_pr_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &supp_map, &jumplimit);
	warthog::pqueue_min open;

    // initiliase search framework
	warthog::pr_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_pr_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

    // initiliase pipe routing framework
    warthog::piperouting pr(&supp_map, &free_supp_map, &rack_map);
    pr.set_dMmPer10Cm(mm_per_vox);

    // run the experiments
    run_experiment(scenmgr, astar, expander, pr, alg_name);
}

void
run_pruning_pipe_routing(warthog::scenario_manager& scenmgr, std::string mapname,
        std::vector<std::string> pr_vals, std::string alg_name, double mm_per_vox)
{
    // // search with 6-connected JPS
	warthog::voxelmap map(mapname.c_str());
    warthog::voxelmap supp_map(pr_vals[1].c_str());
    warthog::voxelmap free_supp_map(pr_vals[2].c_str());
    warthog::voxelmap rack_map(pr_vals[3].c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps6c_pr_prune_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &supp_map, &jumplimit);
	warthog::pqueue_min open;

    // initiliase search framework
	warthog::pr_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_pr_prune_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

    // initiliase pipe routing framework
    warthog::piperouting pr(&supp_map, &free_supp_map, &rack_map);
    pr.set_dMmPer10Cm(mm_per_vox);

    // run the experiments
    run_experiment(scenmgr, astar, expander, pr, alg_name);
}

int
main(int argc, char** argv)
{
	// parse arguments
	warthog::util::param valid_args[] =
	{
		{"alg",  required_argument, 0, 1},
		{"scen",  required_argument, 0, 0},
		{"map",  required_argument, 0, 1},
		{"hotq", required_argument, &hotq, 1},
		{"pr", required_argument, &piperoute, 0},
        {"mm_per_vox", required_argument, 0, 1},
		{"dilate", no_argument, &dilation, 1},
		{"rev_dil", no_argument, &rev_dilation, 1},
		{"prune", no_argument, &constraint_pruning, 1},
		{"help", no_argument, &print_help, 1},
		{"checkopt",  no_argument, &checkopt, 1},
		{"verbose",  no_argument, &verbose, 1},
		{"mapdims",  no_argument, &mapdims, 1},
        {"skip_ssc",  no_argument, &scen_sanity_check, 0},
		{"sol",  no_argument, &solpath, 1},
		{0, 0, 0, 0}
	};

	warthog::util::cfg cfg;
	cfg.parse_args(argc, argv, "a:b:c:def", valid_args);

	if(argc == 1 || print_help)
	{
		help();
		exit(0);
	}

	std::string sfile = cfg.get_param_value("scen");
	std::string alg = cfg.get_param_value("alg");
	std::string mapfile = cfg.get_param_value("map");

	// specific algs may take additional arguments
	std::vector<std::string> alg_vals;
	while(cfg.get_num_values("alg") > 0)
	{
		std::string val = cfg.get_param_value("alg");
		alg_vals.push_back(val);
	}

	// heap-on-top queue takes additional arguments
	std::vector<std::string> hotq_vals;
	while(cfg.get_num_values("hotq") > 0)
	{
		std::string val = cfg.get_param_value("hotq");
		hotq_vals.push_back(val);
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
    
    // piperouting takes additional arguments
    std::vector<std::string> pr_vals;
    while(cfg.get_num_values("pr") > 0)
    {
        std::string val = cfg.get_param_value("pr");
        pr_vals.push_back(val);
    }
    if(pr_vals.size() > 0) { piperoute = std::stoi(pr_vals[0]); }

	// running experiments
	if(alg == "" || sfile == "")
	{
		help();
		exit(0);
	}

	// load up the instances
	warthog::scenario_manager scenmgr;
	scenmgr.load_scenario(sfile.c_str(), scen_sanity_check);

	if(scenmgr.num_experiments() == 0)
	{
		std::cerr << "err; scenario file does not contain any instances\n";
		exit(0);
	}

	// the map filename can be given or (default) taken from the scenario file
	if(mapfile == "")
	{
		// first, try to load the map from the scenario file
		mapfile = scenmgr.get_experiment(0)->map().c_str();
		if(!std::filesystem::exists(std::filesystem::path(mapfile)))
		{
			// else, look for the map in the current directory
			mapfile = std::filesystem::path(mapfile).filename();
			if(!std::filesystem::exists(std::filesystem::path(mapfile)))
			{
				// else, try to infer the map name from the scenario filename
				std::filesystem::path p(sfile);
				mapfile = std::filesystem::path(sfile).replace_extension("");
				if(!std::filesystem::exists(std::filesystem::path(mapfile)))
				{
					std::cerr << "could not locate a corresponding map file\n";
					help();
					exit(0);
				}
			}
		}
	}
	std::cerr << "mapfile=" << mapfile <<std::endl;

    if(alg == "pr")
    {
        if(constraint_pruning)
        {
            run_pruning_pipe_routing(scenmgr, mapfile, pr_vals, alg, mm_per_vox);
        }
        else
        {
            run_pipe_routing(scenmgr, mapfile, pr_vals, alg, mm_per_vox);
        }
        
    }

	else
	{
		std::cerr << "err; invalid search algorithm: " << alg << "\n";
	}
}


