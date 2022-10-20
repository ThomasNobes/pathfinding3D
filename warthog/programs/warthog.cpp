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
#include "depth_first_search.h"
#include "flexible_astar.h"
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
#include "jps6c_iprun_expansion_policy.h"
#include "jps26c_expansion_policy.h"
#include "jps26c_iprun_expansion_policy.h"
#include "jps26c_asl_expansion_policy.h"
#include "jps26c_csl_expansion_policy.h"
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
#include "zero_heuristic.h"

#include "getopt.h"

#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <memory>

#include "time_constraints.h"

// check computed solutions are optimal
int checkopt = 0;
// print debugging info during search
int verbose = 0;
// add solution path and map dims to output
int solpath = 0;
// add number of nodes scanned to output
int scanned = 0;
// add time spent jumping (scanning) to output
int jump_time = 0;
// display program help on startup
int print_help = 0;
// slack parameter for adaptive scanning limit
double slack_param = 0;
// weight parameter w for fcutoff = f*w with hot queue
double hotq_weight = 0;
bool heapmaint = false;
// use the optimal solution distance to bound hot queue cutoff
int hotq_opt = 0;

void
help()
{
    std::cerr 
        << "==> manual <==\n"
        << "This program solves/generates grid-based pathfinding problems using the\n"
        << "map/scenario format from the 2014 Grid-based Path Planning Competition\n\n";

	std::cerr 
    << "The following are valid parameters for SOLVING instances:\n"
	<< "\t--alg [alg] (required)\n"
    << "\t--scen [scen file] (required) \n"
    << "\t--map [map file] (optional; specify this to override map values in scen file) \n"
	<< "\t--checkopt (optional; compare solution costs against values in the scen file)\n"
	<< "\t--verbose (optional; prints debugging info when compiled with debug symbols)\n"
	<< "\t--solpath (optional; adds solution path and map dimensions to output)\n"
	<< "\t--solpath (optional; adds number of nodes scanned to output)\n"
    << "Invoking the program this way solves all instances in [scen file] with algorithm [alg]\n"
    << "Currently recognised values for [alg]:\n"
    << "\tcbs_ll, cbs_ll_w, dijkstra, astar, astar_wgm, astar4c, sipp\n"
    << "\tsssp, jps, jps2, jps+, jps2+, jps, jps4c\n"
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

void
run_experiments(warthog::search* algo, std::string alg_name,
        warthog::scenario_manager& scenmgr, bool verbose, bool checkopt,
        bool solpath, bool scanned, bool heapmaint, bool hotq_opt, std::ostream& out)
{
	std::cout 
        << "id\talg\texpanded\tgenerated\treopen\tsurplus\theapops"
        << "\tnanos\tpcost\tplen\tmap";
    if(heapmaint){ std::cout << "\theapmaint\theap_surplus"; }
    if(scanned){ std::cout << "\tscanned"; }
    if(solpath){ std::cout << "\twidth\theight\tspath"; }
    std::cout << "\n";
	for(unsigned int i=0; i < scenmgr.num_experiments(); i++)
	{
		warthog::experiment* exp = scenmgr.get_experiment(i);

		uint32_t startid = exp->startz() * exp->mapwidth() * exp->mapheight()
                + exp->starty() * exp->mapwidth() + exp->startx();
		uint32_t goalid = exp->goalz() * exp->mapwidth() * exp->mapheight()
                + exp->goaly() * exp->mapwidth()+ exp->goalx();
        warthog::problem_instance pi(startid, goalid, verbose);
        warthog::solution sol;

        if(hotq_opt) {algo->set_f_opt(exp->distance()); }
        algo->get_path(pi, sol);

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
        if(jump_time)
        {
            out << "\t" << sol.met_.jump_time_nano_;
        }
        if(heapmaint)
        {
            out << "\t" << sol.met_.heap_maint_;
            out << "\t" << sol.met_.heap_surplus_;
        }
        if(scanned)
        {
            out << "\t" << sol.met_.nodes_scanned_;
        }
        if(solpath)
        {
            out
                << "\t"
                << exp->mapwidth() << "\t"
                << exp->mapheight() << "\t";
            sol.print_path(out);
        }
        out << std::endl;

        if(checkopt) { check_optimality(sol, exp); }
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);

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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);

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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps6c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::voxelmap map(mapname.c_str());
	warthog::jps6c_expansion_policy expander(&map);
    warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
	   	warthog::jps6c_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps6c_iprun(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::voxelmap map(mapname.c_str());
	warthog::jps6c_iprun_expansion_policy expander(&map);
    warthog::manhattan3D_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::manhattan3D_heuristic,
	   	warthog::jps6c_iprun_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::voxelmap map(mapname.c_str());
	warthog::jps26c_expansion_policy expander(&map);
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, double hotq_weight)
{
    if(hotq_weight < 1)
    {
        std::cerr << "must specify --hotq_weight >= 1" << std::endl;
        exit(0);
    }
    warthog::voxelmap map(mapname.c_str());
	warthog::jps26c_expansion_policy expander(&map);
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_expansion_policy,
        warthog::hotqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_hotq_opt(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::voxelmap map(mapname.c_str());
	warthog::jps26c_expansion_policy expander(&map);
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::hotqueue_min open(1);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_expansion_policy,
        warthog::hotqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_iprun(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::voxelmap map(mapname.c_str());
	warthog::jps26c_iprun_expansion_policy expander(&map);
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_iprun_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_asl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, double slack_param)
{
    if(slack_param < 1)
    {
        std::cerr << "Error: must specify --slack_param >= 1" << std::endl;
        exit(0);
    }
    // runs JPS-3D w/ an adaptive scanning limit
    warthog::voxelmap map(mapname.c_str());
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::jps26c_asl_expansion_policy expander(&map, &heuristic, slack_param);
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_asl_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_asl_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, double hotq_weight, double slcak_param)
{
    if(hotq_weight < 1)
    {
        std::cerr << "must specify --hotq_weight >= 1" << std::endl;
        exit(0);
    }
    if(slack_param < 1)
    {
        std::cerr << "Error: must specify --hotq_weight >= 1" << std::endl;
        exit(0);
    }
    warthog::voxelmap map(mapname.c_str());
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::jps26c_asl_expansion_policy expander(&map, &heuristic, slack_param);
    warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_asl_expansion_policy,
        warthog::hotqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned, heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_asl_hotq(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name, double hotq_weight, double slcak_param)
{
    if(hotq_weight < 1)
    {
        std::cerr << "must specify --hotq_weight >= 1" << std::endl;
        exit(0);
    }
    if(slack_param < 1)
    {
        std::cerr << "Error: must specify --hotq_weight >= 1" << std::endl;
        exit(0);
    }
    warthog::voxelmap map(mapname.c_str());
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
	warthog::jps26c_asl_expansion_policy expander(&map, &heuristic, slack_param);
    warthog::hotqueue_min open(hotq_weight);

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_asl_expansion_policy,
        warthog::hotqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned, heapmaint, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_csl(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    // runs JPS-3D w/ a constant scanning limit
    warthog::voxelmap map(mapname.c_str());
	warthog::jps26c_csl_expansion_policy expander(&map);
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_csl_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
    std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_jps26c_cc(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    // runs JPS-3D with allowed corner-cutting
    warthog::voxelmap map(mapname.c_str());
	warthog::jps26c_cc_expansion_policy expander(&map);
    warthog::voxel_heuristic heuristic(map.width(), map.height(), map.depth());
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::voxel_heuristic,
	   	warthog::jps26c_cc_expansion_policy,
        warthog::pqueue_min>
            astar(&heuristic, &expander, &open);
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
    astar.set_three_dim(true);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_wgm_astar(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::vl_gridmap map(mapname.c_str());
	warthog::vl_gridmap_expansion_policy expander(&map);
	warthog::octile_heuristic heuristic(map.width(), map.height());
    warthog::pqueue_min open;
    
    // cheapest terrain (movingai benchmarks) has ascii value '.'; we scale
    // all heuristic values accordingly (otherwise the heuristic doesn't 
    // impact f-values much and search starts to behave like dijkstra)
    heuristic.set_hscale('.');

	warthog::flexible_astar<
		warthog::octile_heuristic,
	   	warthog::vl_gridmap_expansion_policy,
        warthog::pqueue_min> 
            astar(&heuristic, &expander, &open);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_wgm_sssp(warthog::scenario_manager& scenmgr, std::string mapname, std::string alg_name)
{
    warthog::vl_gridmap map(mapname.c_str());
	warthog::vl_gridmap_expansion_policy expander(&map);
	warthog::zero_heuristic heuristic;
    warthog::pqueue_min open;

	warthog::flexible_astar<
		warthog::zero_heuristic,
	   	warthog::vl_gridmap_expansion_policy,
        warthog::pqueue_min> 
            astar(&heuristic, &expander, &open);

    run_experiments(&astar, alg_name, scenmgr, 
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
            verbose, checkopt, solpath, scanned,
            heapmaint, hotq_opt, std::cout);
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
		{"slack_param", required_argument, 0, 2},
		{"hotq_weight", required_argument, 0, 2},
		{"hotq_opt", no_argument, &hotq_opt, 1},
		{"help", no_argument, &print_help, 1},
		{"checkopt",  no_argument, &checkopt, 1},
		{"verbose",  no_argument, &verbose, 1},
		{"solpath",  no_argument, &solpath, 1},
		{"scanned",  no_argument, &scanned, 1},
		{"jump_time",  no_argument, &jump_time, 1},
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
    std::string s_slack_param = cfg.get_param_value("slack_param");
    std::string s_hotq_weight = cfg.get_param_value("hotq_weight");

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

    if(s_slack_param != "")
    {
        slack_param = std::stod(s_slack_param);
    }
    if(s_hotq_weight != "")
    {
        hotq_weight = std::stod(s_hotq_weight);
        heapmaint = true;
    }
    if(hotq_opt == 1) { heapmaint = true; }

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

    else if(alg == "jps26c")
    {
        run_jps26c(scenmgr, mapfile, alg);
    }
    else if(alg == "jps26c_hotq")
    {
        run_jps26c_hotq(scenmgr, mapfile, alg, hotq_weight);
    }
    else if(alg == "jps26c_hotq_opt")
    {
        run_jps26c_hotq_opt(scenmgr, mapfile, alg);
    }
    else if(alg == "jps26c_iprun")
    {
        run_jps26c_iprun(scenmgr, mapfile, alg);
    }
    else if(alg == "jps26c_asl")
    {
        run_jps26c_asl(scenmgr, mapfile, alg, slack_param);
    }
    else if(alg == "jps26c_asl_hotq")
    {
        run_jps26c_asl_hotq(scenmgr, mapfile, alg, hotq_weight, slack_param);
    }
    else if(alg == "jps26c_csl")
    {
        run_jps26c_csl(scenmgr, mapfile, alg);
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
        run_wgm_astar(scenmgr, mapfile, alg); 
    }

    else if(alg == "sssp")
    {
        run_sssp(scenmgr, mapfile, alg);
    }

    else if(alg == "sssp")
    {
        run_wgm_sssp(scenmgr, mapfile, alg); 
    }
    else if(alg == "dfs")
    {
        run_dfs(scenmgr, mapfile, alg); 
    }
    else if(alg == "gdfs")
    {
        run_gdfs(scenmgr, mapfile, alg); 
    }
    else
    {
        std::cerr << "err; invalid search algorithm: " << alg << "\n";
    }
}


