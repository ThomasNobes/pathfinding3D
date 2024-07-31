// warthog.cpp
//
// Pulls together a variety of different algorithms
// for pathfinding on grid graphs.
//
// @author: dharabor
// @created: 2016-11-23
//

#include "cbs.h"
#include "cbs_ll_expansion_policy.h"
#include "cbs_ll_heuristic.h"
#include "cfg.h"
#include "constants.h"
#include "cost_table.h"
#include "depth_first_search.h"
#include "flexible_astar.h"
#include "pr_astar.h"
#include "four_connected_jps_locator.h"
#include "greedy_depth_first_search.h"
#include "gridmap.h"
#include "gridmap_expansion_policy.h"
#include "voxelmap.h"
#include "voxelmap_expansion_policy.h"
#include "jps_expansion_policy.h"
#include "jps2_expansion_policy.h"
#include "jps2plus_expansion_policy.h"
#include "jps4c_expansion_policy.h"
#include "jpsplus_expansion_policy.h"
#include "jps6c_expansion_policy.h"
#include "jps6c_pr_expansion_policy.h"
#include "jps6c_iprun_expansion_policy.h"
#include "jps26c_expansion_policy.h"
#include "jps26c_iprun_expansion_policy.h"
#include "jps26c_cc_expansion_policy.h"
#include "ll_expansion_policy.h"
#include "manhattan_heuristic.h"
#include "octile_heuristic.h"
#include "manhattan3D_heuristic.h"
#include "voxel_heuristic.h"
#include "scenario_manager.h"
#include "timer.h"
#include "labelled_gridmap.h"
#include "sipp_expansion_policy.h"
#include "vl_gridmap_expansion_policy.h"
#include "jpsw_expansion_policy.h"
#include "zero_heuristic.h"
#include "unbounded_bounding_policy.h"
#include "constant_bounding_policy.h"
#include "adaptive_bounding_policy.h"
#include "getopt.h"
#include "time_constraints.h"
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
// swap priority queue for a heap-on-top queue
int hotq = 0;
// run as a Pipe-Routing (PR) problem (previous paths are blocked)
int piperoute = 0;
// display program help on startup
int print_help = 0;

void
help()
{
	std::cerr
		<< "==> manual <==\n"
		<< "This program solves/generates grid-based pathfinding problems using the\n"
		<< "map/scenario format from the 2014 Grid-based Path Planning Competition.\n"
		<< "This format is consistent through present (last updated: 2023).\n\n";

	std::cerr
	<< "The following are valid parameters for SOLVING instances:\n"
	<< "\t--alg [alg] (required) [val] (optional; provide an algorithm-specific parameter)\n"
	<< "\t--scen [scen file] (required) \n"
	<< "\t--map [map file] (optional; specify this to override map values in scen file) \n"
	<< "\t--costs [costs file] (required if using a weighted terrain algorithm)\n"
	<< "\t--hotq [hotq_weight] (optional; specify this to use a Heap-on-Top queue)\n"
	<< "\t--piperoute (optional; runs as a Pipe-Routing problem where previous paths are filled-in)\n"
	<< "\t--checkopt (optional; compare solution costs against values in the scen file)\n"
	<< "\t--verbose (optional; prints debugging info when compiled with debug symbols)\n"
	<< "\t--mapdims (optional; adds map dimensions to output)\n"
	<< "\t--sol (optional; adds solution path and map dimensions to output)\n"
	<< "Invoking the program this way solves all instances in [scen file] with algorithm [alg]\n"
	<< "Currently recognised values for [alg]:\n"
	<< "\tcbs_ll, cbs_ll_w, dijkstra, astar, astar_wgm, astar4c, sipp, sssp\n"
	<< "\tjps, jps2, jpsw, jps+, jps2+, jps4c, jps6c\n"
    << "\tjps6c_iprun, jps6c_iprun_csl [bound], jps26c_iprun_asl [slack]\n"
	<< "\tjps26c, jps26c_iprun, jps26c_cc\n"
	<< "\tjps26c_csl [bound], jps26c_iprun_csl [bound],"
	<< "\tjps26c_asl [slack], jps26c_iprun_asl [slack],\n"
	<< "\tdfs, gdfs\n\n"
	<< ""
	<< "The following are valid parameters for GENERATING instances:\n"
	<< "\t --gen [map file (required)]\n"
	<< "Invoking the program this way generates at random 1000 valid problems for \n"
	<< "gridmap [map file]\n";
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

template<typename Callable = std::function<void(std::vector<std::pair<std::string, double>>)>>
void
run_experiments(warthog::search* algo, std::string alg_name,
		warthog::scenario_manager& scenmgr, bool verbose, bool checkopt,
		bool mapdims, bool solpath, std::ostream& out,
		Callable get_metrics = [](std::vector<std::pair<std::string, double>>){})
{
	std::vector<std::pair<std::string, double>> extra_metrics;
	get_metrics(extra_metrics);

	out
		<< "id\talg\texpanded\tgenerated\treopen\tsurplus\theapops"
		<< "\tnanos\tpcost\tplen\tmap";
	for(auto p : extra_metrics) { out << "\t" << p.first; }
	if(mapdims || solpath){ out << "\tmapwidth\tmapheight\tmapdepth"; }
	if(solpath) { out << "\tsolpath"; }
	out << "\n";
    
    // create a vector of length number of experiments which stores the diameter of each experiment
    std::vector<std::tuple<int, int>> diameters;
    for(unsigned int i=0; i < scenmgr.num_experiments(); i++)
    {
        warthog::experiment* exp = scenmgr.get_experiment(i);
        int diameter = exp->distance();
        diameters.push_back(std::make_tuple(diameter, i));
    }
    // sort to order instances by diameter
    // std::sort(diameters.begin(), diameters.end());

	for(unsigned int j=0; j < scenmgr.num_experiments(); j++)
	{
        // load instances by diameter instead
        // int i = std::get<1>(diameters[j]);
        int i = j;
        
		warthog::experiment* exp = scenmgr.get_experiment(i);

		uint32_t startid = exp->startz() * exp->mapwidth() * exp->mapheight()
				+ exp->starty() * exp->mapwidth() + exp->startx();
		uint32_t goalid = exp->goalz() * exp->mapwidth() * exp->mapheight()
				+ exp->goaly() * exp->mapwidth()+ exp->goalx();
                
        // // flip instance in order to search from higher Z-val to lower Z-val
        // if(exp->startz() > exp->goalz())
        // {
        //     startid = exp->goalz() * exp->mapwidth() * exp->mapheight()
        //         + exp->goaly() * exp->mapwidth() + exp->goalx();
        //     goalid = exp->startz() * exp->mapwidth() * exp->mapheight()
        //         + exp->starty() * exp->mapwidth() + exp->startx();
        // }

		warthog::problem_instance pi(startid, goalid, verbose);
		warthog::solution sol;

		algo->get_path(pi, sol);

		extra_metrics.clear();
		get_metrics(extra_metrics);

		out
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
			<< scenmgr.last_file_loaded();
		for (auto p : extra_metrics)
		{
			out << "\t" << p.second;
		}
		if(mapdims || solpath)
		{
			out
				<< "\t" << exp->mapwidth()
				<< "\t" << exp->mapheight()
				<< "\t" << exp->mapdepth();
		}
		if(solpath) { sol.print_path(out); }
		out << std::endl;

		if(checkopt) { check_optimality(sol, exp); }

		if(piperoute) { algo->fill(sol.path_); }
	}
}


void
run_jpsplus(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::jpsplus_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::jpsplus_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);

	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps2plus(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::jps2plus_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::octile_heuristic,
		warthog::jps2plus_expansion_policy,
		warthog::pqueue_min> astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);

	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps2(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::jps2_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::jps2_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::jps_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::jps_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps4c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::jps4c_expansion_policy expander(&map);
	warthog::manhattan_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan_heuristic,
	   	warthog::jps4c_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps6c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::voxelmap map(mapname.c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps6c_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_pipe_routing(warthog::scenario_manager& scenmgr, std::string mapname,
        std::vector<std::string> pr_vals, std::string alg_name)
{
    
    std::string suppname = pr_vals[1];
    
    // search with 6-connected JPS
	warthog::voxelmap map(mapname.c_str());
    warthog::voxelmap supp_map(suppname.c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps6c_pr_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &supp_map, &jumplimit);
	warthog::pqueue_min open;

	warthog::pr_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_pr_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);
    
    std::string flexanal_outfile = pr_vals[2];
    warthog::piperouting pr(&supp_map);

	std::cout
		<< "id\talg\texpanded\tgenerated\treopen\tsurplus\theapops"
		<< "\tnanos\tpcost\tplen\tpfill\tdiam\tscanned\tpruned_supp\tpruned_seglen\tmap";
	if(mapdims || solpath){ std::cout << "\tmapwidth\tmapheight\tmapdepth"; }
	if(solpath) { std::cout << "\tsolpath"; }
	std::cout << "\n";

    
    // create a vector of length number of experiments which stores the diameter of each experiment
    std::vector<std::tuple<double, int>> diameters;
    for(int i=0; i < scenmgr.num_experiments(); i++)
    {
        warthog::experiment* exp = scenmgr.get_experiment(i);
        double diameter = exp->distance(); // diameter is stored in the distance variable
        diameters.push_back(std::make_tuple(diameter, i));
    }
    // sort to order instances by diameter
    // std::sort(diameters.begin(), diameters.end());
    pr.set_unit_thermal_expansion(std::vector<double>(diameters.size(), 0.078));
    pr.set_external_pipe_diameters(diameters);
    pr.set_allowable_stress(std::vector<double>(diameters.size(), 21625.0));
    pr.set_modulus_of_elasticity(std::vector<double>(diameters.size(), 29.0e6));    
    pr.set_min_segment_lengths(diameters);
    pr.set_max_segment_lengths(diameters.size());

    // used for adding initial nozzle segments as obstacles.
    // this avoids earlier paths routing through what is a required nozzle for a later pipe
    for(unsigned int j=0; j < scenmgr.num_experiments(); j++)
	{
        int i = j;
        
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

        if(piperoute)
        {
            // fills in the path from start and target to their corresponding touch points
            astar.fill({(warthog::sn_id_t)start_touchid, (warthog::sn_id_t)startid}, false);
            astar.fill({(warthog::sn_id_t)goal_touchid, (warthog::sn_id_t)goalid}, false);
        }
    }

    double curr_diam = std::get<1>(diameters[0]);
	for(unsigned int j=0; j < scenmgr.num_experiments(); j++)
	{
        // load instances by diameter instead
        int i = std::get<1>(diameters[j]);
        double next_diam = std::get<0>(diameters[j]);
        if(curr_diam != next_diam)
        {
            // restore map to original state (before other dilations - but still includes pipe paths)
            expander.restore_map();
            // dilate map according to the current diameter
            map.dilate3D(curr_diam);
        }
        // load instances in scenario order
        // int i = j;
        
		warthog::experiment* exp = scenmgr.get_experiment(i);
        warthog::experiment* pr_exp = scenmgr.get_pr_experiment(i);
        warthog::experiment* skirt_box = scenmgr.get_skirt_bounding_box(i);

		uint32_t startid = exp->startz() * exp->mapwidth() * exp->mapheight()
				+ exp->starty() * exp->mapwidth() + exp->startx();
		uint32_t goalid = exp->goalz() * exp->mapwidth() * exp->mapheight()
				+ exp->goaly() * exp->mapwidth()+ exp->goalx();
        
        uint32_t start_touchid = pr_exp->startz() * pr_exp->mapwidth() * pr_exp->mapheight()
                + pr_exp->starty() * pr_exp->mapwidth() + pr_exp->startx();
        uint32_t goal_touchid = pr_exp->goalz() * pr_exp->mapwidth() * pr_exp->mapheight()
                + pr_exp->goaly() * pr_exp->mapwidth()+ pr_exp->goalx();

        // need to free the start/goal locations (were obstacles for higher priority pipes)
        expander.fill({(warthog::sn_id_t)startid}, true); // free = true,
        expander.fill({(warthog::sn_id_t)goalid}, true);  // filled = false

        bool in_skirt = skirt_box->distance(); // in_skirt is stored in the distance variable
        if(in_skirt)
        {
            // need to free skirt voxels (only if the current instance nozzles start inside a skirt)
            expander.set_wall_voxels(true, skirt_box->startx(), skirt_box->starty(), skirt_box->startz(),
                skirt_box->goalx(), skirt_box->goaly(), skirt_box->goalz());
        }
                
        // flip instance in order to search from higher Z-val to lower Z-val
        if(exp->goalz() > exp->startz())
        {
            startid = exp->goalz() * exp->mapwidth() * exp->mapheight()
                + exp->goaly() * exp->mapwidth() + exp->goalx();
            goalid = exp->startz() * exp->mapwidth() * exp->mapheight()
                + exp->starty() * exp->mapwidth() + exp->startx();

            start_touchid = pr_exp->goalz() * pr_exp->mapwidth() * pr_exp->mapheight()
                + pr_exp->goaly() * pr_exp->mapwidth() + pr_exp->goalx();
            goal_touchid = pr_exp->startz() * pr_exp->mapwidth() * pr_exp->mapheight()
                + pr_exp->starty() * pr_exp->mapwidth() + pr_exp->startx();
        }
        
        // TODO: perhaps if the Z-distances are below the zupported region (3 meters) 
        // then instead swap the order based on which smaller diff between dx, dy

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
            << expander.get_nodes_pruned_supp() << "\t"
            << expander.get_nodes_pruned_seglen() << "\t"
			<< scenmgr.last_file_loaded();
		if(mapdims || solpath)
		{
			std::cout
				<< "\t" << exp->mapwidth()
				<< "\t" << exp->mapheight()
				<< "\t" << exp->mapdepth();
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

		if(piperoute) { astar.fill(sol.path_); } // fill-in path as an obstacle for future pipes
        
        if(in_skirt)
        {
            // need to re-fill skirts as obstacles for future pipes
            expander.set_wall_voxels(false, skirt_box->startx(), skirt_box->starty(), skirt_box->startz(),
                skirt_box->goalx(), skirt_box->goaly(), skirt_box->goalz());
        }
	}
    std::vector<std::vector<uint32_t>> bends;
    for(int k=0; k < pr.get_paths().size(); k++)
    {
        bends.push_back(pr.path_to_bends(pr.get_paths()[k]));
    }
    pr.set_paths(bends);
    int num_failed_segs = pr.flexibility_check();
    if(verbose){pr.print_flex_anal_metrics(std::cout); }
    pr.write_fa_metrics(flexanal_outfile);
    if(num_failed_segs > 0)
    {
        std::cerr << "flexibility analysis failed: " << num_failed_segs << " segments\n";
    }
    
    // uint32_t num_supported_bends = 0;
    // uint32_t num_unsupported_bends = 0;
    // std::vector<std::tuple<uint32_t, uint32_t>> supported_bend_ids, unsupported_bend_ids;
    // bool path_is_supported = pr.supported_bends_check(num_supported_bends, num_unsupported_bends,
    //                                 supported_bend_ids, unsupported_bend_ids);
    
    // int32_t pr_sol_cost = pr.get_solution_cost();

    
    // std::cout << "path is supported: " << path_is_supported << std::endl;
    // std::vector<uint32_t> tmp;
    // for(auto &bend : unsupported_bend_ids)
    // {
    //     tmp.push_back(std::get<0>(bend));
    // }
    // std::sort(tmp.begin(), tmp.end());
    // int uniqueCount = std::unique(tmp.begin(), tmp.end()) - tmp.begin();
    // std::cout << "num unique instances unsupported:" << uniqueCount << std::endl;
    // std::cout << "num supported: " << num_supported_bends << std::endl;
    // std::cout << "num unsupported: " << num_unsupported_bends << std::endl;
    // std::cout << "supported bend ids: ";
    // for(auto &bend : supported_bend_ids)
    // {
    //     std::cout << std::get<0>(bend) << " ";
    // }
    // std::cout << std::endl;
    // std::cout << "unsupported bend ids: ";
    // for(auto &bend : unsupported_bend_ids)
    // {
    //     std::cout << std::get<0>(bend) << " ";
    // }
    // std::cout << std::endl;
}

void
run_jps6c_iprun(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    // runs JPS6c w/ intermediate jumpnode pruning
	warthog::voxelmap map(mapname.c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps6c_iprun_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_iprun_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps6c_iprun_csl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::vector<std::string> alg_vals)
{
    // runs JPS6c w/ intermediate jumpnode pruning and a constant bounding policy
    if(alg_vals[0] == "")
	{
		std::cerr
			<< "err; constant bounding policy requires specification of an integer bound\n"
			<< "usage: --alg jps6c_iprun_csl [bound]\n";
		exit(0);
	}
	uint32_t bound = std::stoul(alg_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::constant_bounding_policy jumplimit(bound);
	warthog::jps6c_iprun_expansion_policy<warthog::constant_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_iprun_expansion_policy<warthog::constant_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps6c_iprun_asl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::vector<std::string> alg_vals)
{
    // runs JPS6c w/ intermediate jumpnode pruning and an adaptive scanning limit
    if(alg_vals[0] == "")
	{
		std::cerr
			<< "err; adaptive bounding policy requires specification of a slack parameter\n"
			<< "usage: --alg jps6c_iprun_asl [slack]\n";
		exit(0);
	}
	double slack = std::stod(alg_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::adaptive_bounding_policy jumplimit(&heuristic, slack);
	warthog::jps6c_iprun_expansion_policy<
        warthog::adaptive_bounding_policy<warthog::manhattan3D_heuristic>> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
		warthog::jps6c_iprun_expansion_policy<
            warthog::adaptive_bounding_policy<warthog::manhattan3D_heuristic>>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	// runs vanilla JPS-3D for 26-connected voxel maps
	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps26c_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name,
		std::vector<std::string> hotq_vals)
{
	// runs JPS-3D w/ a Heap-on-Top queue (HOT-Q)
	if(hotq_vals[0] == "")
	{
		std::cerr
			<< "err; constant hotq requires an weight (w) parameter, where f_max = w * f_curr\n"
			<< "usage: --hotq [hotq_weight]\n";
		exit(0);
	}
	double hotq_weight = std::stod(hotq_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps26c_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);
	warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::hotqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("hotq_w", hotq_weight));
		vec.push_back(std::pair<std::string, double> ("heapmaint", open.get_heap_maint()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	// runs JPS-3D w/ intermediate jumpnode pruning
	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps26c_iprun_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name,
		std::vector<std::string> hotq_vals)
{
	// runs JPS-3D w/ a Heap-on-Top queue (HOT-Q) and intermediate jumpnode pruning
	if(hotq_vals[0] == "")
	{
		std::cerr
			<< "err; constant hotq requires an weight (w) parameter, where f_max = w * f_curr\n"
			<< "usage: --hotq [hotq_weight]\n";
		exit(0);
	}
	double hotq_weight = std::stod(hotq_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps26c_iprun_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);
	warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::hotqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("hotq_w", hotq_weight));
		vec.push_back(std::pair<std::string, double> ("heapmaint", open.get_heap_maint()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_csl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::vector<std::string> alg_vals)
{
	// runs JPS-3D w/ a constant bounding policy
	if(alg_vals[0] == "")
	{
		std::cerr
			<< "err; constant bounding policy requires an integer bound\n"
			<< "usage: --alg jps26c_csl [bound]\n";
		exit(0);
	}
	uint32_t bound = std::stoul(alg_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::constant_bounding_policy jumplimit(bound);
	warthog::jps26c_expansion_policy<warthog::constant_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_expansion_policy<warthog::constant_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("bound", jumplimit.get_bound()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_csl_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name,
		std::vector<std::string> alg_vals, std::vector<std::string> hotq_vals)
{
	// runs JPS-3D w/ a Heap-on-Top queue (HOT-Q) and a constant bounding policy
	if(alg_vals[0] == "" || hotq_vals[0] == "")
	{
		std::cerr
			<< "err; constant bounding policy requires specification of an integer bound\n"
			<< "err; constant hotq requires an weight (w) parameter, where f_max = w * f_curr\n"
			<< "usage: --alg jps26c_csl [bound] --hotq [hotq_weight]\n";
		exit(0);
	}
	uint32_t bound = std::stoul(alg_vals[0].c_str());
	double hotq_weight = std::stod(hotq_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::constant_bounding_policy jumplimit(bound);
	warthog::jps26c_iprun_expansion_policy<warthog::constant_bounding_policy> expander(&map, &jumplimit);
	warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<warthog::constant_bounding_policy>,
		warthog::hotqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("bound", jumplimit.get_bound()));
		vec.push_back(std::pair<std::string, double> ("hotq_w", hotq_weight));
		vec.push_back(std::pair<std::string, double> ("heapmaint", open.get_heap_maint()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun_csl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::vector<std::string> alg_vals)
{
	// runs JPS-3D w/ intermediate jumpnode pruning and a constant bounding policy
	if(alg_vals[0] == "")
	{
		std::cerr
			<< "err; constant bounding policy requires specification of an integer bound\n"
			<< "usage: --alg jps26c_iprun_csl [bound]\n";
		exit(0);
	}
	uint32_t bound = std::stoul(alg_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::constant_bounding_policy jumplimit(bound);
	warthog::jps26c_iprun_expansion_policy<warthog::constant_bounding_policy> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<warthog::constant_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("bound", jumplimit.get_bound()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun_csl_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name,
		std::vector<std::string> alg_vals, std::vector<std::string> hotq_vals)
{
	// runs JPS-3D w/ intermediate jumpnode pruning and a constant bounding policy
	if(alg_vals[0] == "" || hotq_vals[0] == "")
	{
		std::cerr
			<< "err; constant bounding policy requires specification of an integer bound\n"
			<< "err; constant hotq requires an weight (w) parameter, where f_max = w * f_curr\n"
			<< "usage: --alg jps26c_iprun_csl [bound] --hotq [hotq_weight]\n";
		exit(0);
	}
	uint32_t bound = std::stoul(alg_vals[0].c_str());
	double hotq_weight = std::stoul(hotq_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::constant_bounding_policy jumplimit(bound);
	warthog::jps26c_iprun_expansion_policy<warthog::constant_bounding_policy> expander(&map, &jumplimit);
	warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<warthog::constant_bounding_policy>,
		warthog::hotqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("bound", jumplimit.get_bound()));
		vec.push_back(std::pair<std::string, double> ("hotq_w", hotq_weight));
		vec.push_back(std::pair<std::string, double> ("heapmaint", open.get_heap_maint()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_asl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::vector<std::string> alg_vals)
{
	// runs JPS-3D w/ an adaptive scanning limit
	if(alg_vals[0] == "")
	{
		std::cerr
			<< "err; adaptive bounding policy requires specification of a slack parameter\n"
			<< "usage: --alg jps26c_asl [slack]\n";
		exit(0);
	}
	double slack = std::stod(alg_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::adaptive_bounding_policy jumplimit(&heuristic, slack);
	warthog::jps26c_expansion_policy<
        warthog::adaptive_bounding_policy<warthog::voxel_heuristic>> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_expansion_policy<
            warthog::adaptive_bounding_policy<warthog::voxel_heuristic>>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("slack", jumplimit.get_slack()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_asl_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name,
		std::vector<std::string> alg_vals, std::vector<std::string> hotq_vals)
{
	// runs JPS-3D w/ an adaptive scanning limit and a Heap-on-Top queue (HOT-Q)
	if(alg_vals[0] == "" || hotq_vals[0] == "")
	{
		std::cerr
			<< "err; adaptive bounding policy requires specification of a slack parameter\n"
			<< "err; constant hotq requires an weight (w) parameter, where f_max = w * f_curr\n"
			<< "usage: --alg jps26c_asl [slack] --hotq [hotq_weight]\n";
		exit(0);
	}
	double slack = std::stod(alg_vals[0].c_str());
	double hotq_weight = std::stod(hotq_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::adaptive_bounding_policy jumplimit(&heuristic, slack);
	warthog::jps26c_expansion_policy<
        warthog::adaptive_bounding_policy<warthog::voxel_heuristic>> expander(&map, &jumplimit);
	warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_expansion_policy<
            warthog::adaptive_bounding_policy<warthog::voxel_heuristic>>,
		warthog::hotqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("slack", jumplimit.get_slack()));
		vec.push_back(std::pair<std::string, double> ("hotq_w", hotq_weight));
		vec.push_back(std::pair<std::string, double> ("heapmaint", open.get_heap_maint()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun_asl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::vector<std::string> alg_vals)
{
	// runs JPS-3D w/ intermediate jumpnode pruning and an adaptive scanning limit
	if(alg_vals[0] == "")
	{
		std::cerr
			<< "err; adaptive bounding policy requires specification of a slack parameter\n"
			<< "usage: --alg jps26c_iprun_asl [slack]\n";
		exit(0);
	}
	double slack = std::stod(alg_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::adaptive_bounding_policy jumplimit(&heuristic, slack);
	warthog::jps26c_iprun_expansion_policy<
        warthog::adaptive_bounding_policy<warthog::voxel_heuristic>> expander(&map, &jumplimit);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<
            warthog::adaptive_bounding_policy<warthog::voxel_heuristic>>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("slack", jumplimit.get_slack()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);

	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun_asl_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name,
		std::vector<std::string> alg_vals, std::vector<std::string> hotq_vals)
{
	// runs JPS-3D w/ intermediate jumpnode pruning and an adaptive scanning limit
	if(alg_vals[0] == "" || hotq_vals[0] == "")
	{
		std::cerr
			<< "err; adaptive bounding policy requires specification of a slack parameter\n"
			<< "err; constant hotq requires an weight (w) parameter, where f_max = w * f_curr\n"
			<< "usage: --alg jps26c_iprun_asl [slack] --hotq [hotq_weight]\n";
		exit(0);
	}
	double slack = std::stod(alg_vals[0].c_str());
	double hotq_weight = std::stod(hotq_vals[0].c_str());

	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::adaptive_bounding_policy jumplimit(&heuristic, slack);
	warthog::jps26c_iprun_expansion_policy<
        warthog::adaptive_bounding_policy<warthog::voxel_heuristic>> expander(&map, &jumplimit);
	warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_iprun_expansion_policy<
            warthog::adaptive_bounding_policy<warthog::voxel_heuristic>>,
		warthog::hotqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
		vec.push_back(std::pair<std::string, double> ("slack", jumplimit.get_slack()));
		vec.push_back(std::pair<std::string, double> ("hotq_w", hotq_weight));
		vec.push_back(std::pair<std::string, double> ("heapmaint", open.get_heap_maint()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);

	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_cc(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	// runs JPS-3D with allowed corner-cutting
	warthog::voxelmap map(mapname.c_str());
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::unbounded_bounding_policy jumplimit;
	warthog::jps26c_cc_expansion_policy<warthog::unbounded_bounding_policy> expander(&map, &jumplimit);

	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::jps26c_cc_expansion_policy<warthog::unbounded_bounding_policy>,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	auto extra_metrics = [&](std::vector<std::pair<std::string, double>> &vec)
	{
		vec.push_back(std::pair<std::string, double> ("scanned", expander.get_nodes_scanned()));
		vec.push_back(std::pair<std::string, double> ("jumptime", expander.get_jumptime()));
	};

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, extra_metrics);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_astar(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::gridmap_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::gridmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_astar4c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::gridmap_expansion_policy expander(&map, true); // true for 4c
	warthog::manhattan_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan_heuristic,
	   	warthog::gridmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_astar6c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::voxelmap map(mapname.c_str());
	warthog::voxelmap_expansion_policy expander(&map, true); // true for 6c
	warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
		warthog::voxelmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_astar26c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::voxelmap map(mapname.c_str());
	warthog::voxelmap_expansion_policy expander(&map);
	warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
		warthog::voxelmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_sipp(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap gm(mapname.c_str());
	warthog::manhattan_heuristic heuristic(gm.header_width(), gm.header_height());
	warthog::sipp_gridmap sipp_map(&gm);
	warthog::sipp_expansion_policy expander(&sipp_map);
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan_heuristic,
		warthog::sipp_expansion_policy,
		warthog::pqueue_min> astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_cbs_ll(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap gm(mapname.c_str());
	warthog::cbs_ll_heuristic heuristic(&gm);
	warthog::cbs_ll_expansion_policy expander(&gm, &heuristic);

	// the reservation table is just here as an example
	// for single agent search, or prioritised/rule planning, we
	// don't need it. only for decomposition-based algos like CBS
	warthog::reservation_table restab(gm.width()*gm.height());
	warthog::cbs::cmp_cbs_ll_lessthan lessthan(&restab);
	warthog::cbs::pqueue_cbs_ll open(&lessthan);

	warthog::flexible_astar<
		warthog::cbs_ll_heuristic,
		warthog::cbs_ll_expansion_policy,
		warthog::cbs::pqueue_cbs_ll>
			astar(&heuristic, &expander, &open);

	std::cout
		<< "id\talg\texpanded\tgenerated\treopen\tsurplus\theapops"
		<< "\tnanos\tpcost\tplen\tmap\n";
	for(unsigned int i=0; i < scenmgr.num_experiments(); i++)
	{
		warthog::experiment* exp = scenmgr.get_experiment(i);

		uint32_t startid = exp->starty() * exp->mapwidth() + exp->startx();
		uint32_t goalid = exp->goaly() * exp->mapwidth() + exp->goalx();
		warthog::problem_instance pi(startid, goalid, verbose);
		warthog::solution sol;

		// solve and print results
		astar.get_path(pi, sol);
		std::cout
			<< i<<"\t"
			<< alg_name << "\t"
			<< sol.met_.nodes_expanded_ << "\t"
			<< sol.met_.nodes_generated_ << "\t"
			<< sol.met_.nodes_reopen_ << "\t"
			<< sol.met_.heap_ops_ << "\t"
			<< sol.met_.time_elapsed_nano_ << "\t"
			<< sol.sum_of_edge_costs_ << "\t"
			<< (sol.path_.size()-1) << "\t"
			<< scenmgr.last_file_loaded()
			<< std::endl;
	}
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() + restab.mem() << "\n";
}

// cbs low-level with variable edge costs
// (each action still takes one timestep, regardless of cost)
void
run_cbs_ll_w(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap gm(mapname.c_str());
	warthog::cbs_ll_heuristic heuristic(&gm);
	warthog::ll_expansion_policy expander(&gm, &heuristic);

	warthog::reservation_table restab(gm.width()*gm.height());
	warthog::cbs::cmp_cbs_ll_lessthan lessthan(&restab);
	warthog::cbs::pqueue_cbs_ll open(&lessthan);

	warthog::flexible_astar<
		warthog::cbs_ll_heuristic,
		warthog::ll_expansion_policy,
		warthog::cbs::pqueue_cbs_ll>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";

}

void
run_dijkstra(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::gridmap_expansion_policy expander(&map);
	warthog::zero_heuristic heuristic;
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::zero_heuristic,
	   	warthog::gridmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_wgm_astar(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::string costfile)
{
	warthog::cost_table costs(costfile.c_str());
	warthog::vl_gridmap map(mapname.c_str());
	warthog::vl_gridmap_expansion_policy expander(&map, costs);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	double lowest_cost = costs.lowest_cost(map);
	if (std::isnan(lowest_cost))
	{
		std::cerr << "err; costs file does not specify cost of some terrains" << std::endl;
		exit(1);
	}
	heuristic.set_hscale(lowest_cost);

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::vl_gridmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jpsw(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::string costfile)
{
	warthog::cost_table costs(costfile.c_str());
	warthog::vl_gridmap map(mapname.c_str());
	warthog::nbcache nbs(costs);
	warthog::jpsw_expansion_policy expander(nbs, map, costs);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	double lowest_cost = costs.lowest_cost(map);
	if (std::isnan(lowest_cost))
	{
		std::cerr << "err; costs file does not specify cost of some terrains" << std::endl;
		exit(1);
	}
	heuristic.set_hscale(lowest_cost);

	expander.fill_nb_cache();

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::jpsw_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_wgm_sssp(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, std::string costfile)
{
	warthog::cost_table costs(costfile.c_str());
	warthog::vl_gridmap map(mapname.c_str());
	warthog::vl_gridmap_expansion_policy expander(&map, costs);
	warthog::zero_heuristic heuristic;
	warthog::pqueue_min open;

	double lowest_cost = costs.lowest_cost(map);
	if (std::isnan(lowest_cost))
	{
		std::cerr << "err; costs file does not specify cost of some terrains" << std::endl;
		exit(1);
	}

	warthog::flexible_astar<
		warthog::zero_heuristic,
	   	warthog::vl_gridmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_sssp(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::gridmap_expansion_policy expander(&map);
	warthog::zero_heuristic heuristic;
	warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::zero_heuristic,
	   	warthog::gridmap_expansion_policy,
		warthog::pqueue_min>
			astar(&heuristic, &expander, &open);

	run_experiments(&astar, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_dfs(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::gridmap_expansion_policy expander(&map);
	warthog::zero_heuristic heuristic;
	warthog::pqueue_min open;

	warthog::depth_first_search<
		warthog::zero_heuristic,
		warthog::gridmap_expansion_policy,
		warthog::pqueue_min>
			alg(&heuristic, &expander, &open);

	run_experiments(&alg, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, [](std::vector<std::pair<std::string, double>>){});
	std::cerr << "done. total memory: "<< alg.mem() + scenmgr.mem() << "\n";
}

void
run_gdfs(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
	warthog::gridmap map(mapname.c_str());
	warthog::gridmap_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
	warthog::pqueue_min open;

	warthog::greedy_depth_first_search<
		warthog::octile_heuristic,
		warthog::gridmap_expansion_policy,
		warthog::pqueue_min>
			alg(&heuristic, &expander, &open);

	run_experiments(&alg, alg_name, scenmgr,
			verbose, checkopt, mapdims, solpath, std::cout, [](std::vector<std::pair<std::string, double>>){});
	std::cerr << "done. total memory: "<< alg.mem() + scenmgr.mem() << "\n";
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
		{"gen", required_argument, 0, 3},
		{"costs", required_argument, 0, 1},
		{"hotq", required_argument, &hotq, 1},
		{"pr", required_argument, &piperoute, 0},
		{"help", no_argument, &print_help, 1},
		{"checkopt",  no_argument, &checkopt, 1},
		{"verbose",  no_argument, &verbose, 1},
		{"mapdims",  no_argument, &mapdims, 1},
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
	std::string gen = cfg.get_param_value("gen");
	std::string mapfile = cfg.get_param_value("map");
	std::string costfile = cfg.get_param_value("costs");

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
    
    // piperouting takes additional arguments
    std::vector<std::string> pr_vals;
    while(cfg.get_num_values("pr") > 0)
    {
        std::string val = cfg.get_param_value("pr");
        pr_vals.push_back(val);
    }
    if(pr_vals.size() > 0) { piperoute = std::stoi(pr_vals[0]); }

	if(gen != "")
	{
		warthog::scenario_manager sm;
		warthog::gridmap gm(gen.c_str());
		sm.generate_experiments(&gm, 1000) ;
		sm.write_scenario(std::cout);
		exit(0);
	}

	// running experiments
	if(alg == "" || sfile == "")
	{
		help();
		exit(0);
	}

	// load up the instances
	warthog::scenario_manager scenmgr;
	scenmgr.load_scenario(sfile.c_str());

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

	if(alg == "jps+")
	{
		run_jpsplus(scenmgr, mapfile, alg);
	}

	else if(alg == "jps2")
	{
		run_jps2(scenmgr, mapfile, alg);
	}

	else if(alg == "jps2+")
	{
		run_jps2plus(scenmgr, mapfile, alg);
	}

	else if(alg == "jps")
	{
		run_jps(scenmgr, mapfile, alg);
	}

	else if(alg == "jps4c")
	{
		run_jps4c(scenmgr, mapfile, alg);
	}

	else if(alg == "jps6c")
	{
		run_jps6c(scenmgr, mapfile, alg);
	}
    else if(alg == "jps6c_iprun")
    {
        run_jps6c_iprun(scenmgr, mapfile, alg);
    }
    else if(alg == "jps6c_iprun_csl")
    {
        run_jps6c_iprun_csl(scenmgr, mapfile, alg, alg_vals);
    }
    else if(alg == "jps6c_iprun_asl")
    {
        run_jps6c_iprun_asl(scenmgr, mapfile, alg, alg_vals);
    }

	else if(alg == "jps26c")
	{
		if(!hotq) { run_jps26c(scenmgr, mapfile, alg); }
		else { run_jps26c_hotq(scenmgr, mapfile, alg, hotq_vals); }
	}
	else if(alg == "jps26c_iprun")
	{
		if(!hotq) { run_jps26c_iprun(scenmgr, mapfile, alg); }
		else { run_jps26c_iprun_hotq(scenmgr, mapfile, alg, hotq_vals); }
	}
	else if(alg == "jps26c_csl")
	{
		if(!hotq) { run_jps26c_csl(scenmgr, mapfile, alg, alg_vals); }
		else { run_jps26c_csl_hotq(scenmgr, mapfile, alg, alg_vals, hotq_vals); }
	}
	else if(alg == "jps26c_iprun_csl")
	{
		if(!hotq) { run_jps26c_iprun_csl(scenmgr, mapfile, alg, alg_vals); }
		else { run_jps26c_iprun_csl_hotq(scenmgr, mapfile, alg, alg_vals, hotq_vals); }
	}
	else if(alg == "jps26c_asl")
	{
		if(!hotq) { run_jps26c_asl(scenmgr, mapfile, alg, alg_vals); }
		else { run_jps26c_asl_hotq(scenmgr, mapfile, alg, alg_vals, hotq_vals); }
	}
	else if(alg == "jps26c_iprun_asl")
	{
		if(!hotq) { run_jps26c_iprun_asl(scenmgr, mapfile, alg, alg_vals); }
		else { run_jps26c_iprun_asl_hotq(scenmgr, mapfile, alg, alg_vals, hotq_vals); }
	}
	else if(alg == "jps26c_cc")
	{
		run_jps26c_cc(scenmgr, mapfile, alg);
	}

	else if(alg == "dijkstra")
	{
		run_dijkstra(scenmgr, mapfile, alg);
	}

	else if(alg == "astar")
	{
		run_astar(scenmgr, mapfile, alg);
	}
	else if(alg == "astar4c")
	{
		run_astar4c(scenmgr, mapfile, alg);
	}
	else if(alg == "astar6c")
	{
		run_astar6c(scenmgr, mapfile, alg);
	}
	else if(alg == "astar26c")
	{
		run_astar26c(scenmgr, mapfile, alg);
	}

	else if(alg == "cbs_ll")
	{
		run_cbs_ll(scenmgr, mapfile, alg);
	}
	else if(alg == "cbs_ll_w")
	{
		run_cbs_ll_w(scenmgr, mapfile, alg);
	}
	else if(alg == "sipp")
	{
		run_sipp(scenmgr, mapfile, alg);
	}

	else if(alg == "astar_wgm")
	{
		run_wgm_astar(scenmgr, mapfile, alg, costfile);
	}

	else if(alg == "jpsw")
	{
		run_jpsw(scenmgr, mapfile, alg, costfile);
	}

	else if(alg == "sssp")
	{
		run_sssp(scenmgr, mapfile, alg);
	}

	else if(alg == "sssp")
	{
		run_wgm_sssp(scenmgr, mapfile, alg, costfile);
	}
	else if(alg == "dfs")
	{
		run_dfs(scenmgr, mapfile, alg);
	}
	else if(alg == "gdfs")
	{
		run_gdfs(scenmgr, mapfile, alg);
	}

    else if(alg == "pr")
    {
        run_pipe_routing(scenmgr, mapfile, pr_vals, alg);
    }

	else
	{
		std::cerr << "err; invalid search algorithm: " << alg << "\n";
	}
}


