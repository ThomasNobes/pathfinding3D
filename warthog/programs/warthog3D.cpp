// warthog3D.cpp
//
// Pulls together a variety of 3D algorithms 
// for pathfinding on voxel grid maps.
//
// @author: dharabor, tnobes
// @created: 2024-04-10
//

#include "cbs.h"
#include "cfg.h"
#include "constants.h"
#include "cost_table.h"
#include "depth_first_search.h"
#include "flexible_astar.h"
#include "voxelmap.h"
#include "voxelmap_expansion_policy.h"

#include "manhattan3D_heuristic.h"
#include "voxel_heuristic.h"
#include "scenario_manager3D.h"
#include "timer.h"

#include "getopt.h"

#include <filesystem>
#include <cmath>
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
// display program help on startup
int print_help = 0;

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
    << "\t--costs [costs file] (required if using a weighted terrain algorithm)\n"
	<< "\t--checkopt (optional; compare solution costs against values in the scen file)\n"
	<< "\t--verbose (optional; prints debugging info when compiled with debug symbols)\n"
    << "Invoking the program this way solves all instances in [scen file] with algorithm [alg]\n"
    << "Currently recognised values for [alg]:\n"
    << "\tastar6c, astar26c\n\n";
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
        warthog::scenario_manager3D& scenmgr, bool verbose, bool checkopt,
        std::ostream& out)
{
	std::cout 
        << "id\talg\texpanded\tgenerated\treopen\tsurplus\theapops"
        << "\tnanos\tpcost\tplen\tmap\n";
	for(unsigned int i=0; i < scenmgr.num_experiments(); i++)
	{
		warthog::experiment* exp = scenmgr.get_experiment(i);

        uint32_t startid = exp->starty() * exp->mapwidth() + exp->startx()
                + exp->startz() * exp->mapwidth() * exp->mapheight();
		uint32_t goalid = exp->goaly() * exp->mapwidth()+ exp->goalx()
                + exp->goalz() * exp->mapwidth() * exp->mapheight();
        warthog::problem_instance pi(startid, goalid, verbose);
        warthog::solution sol;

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
            << scenmgr.last_file_loaded()
            << std::endl;

        if(checkopt) { check_optimality(sol, exp); }
	}
}

void
run_astar6c(warthog::scenario_manager3D& scenmgr, std::string mapname, std::string alg_name)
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
			verbose, checkopt, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
}

void
run_astar26c(warthog::scenario_manager3D& scenmgr, std::string mapname, std::string alg_name)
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
			verbose, checkopt, std::cout);
	std::cerr << "done. total memory: "<< astar.mem() + scenmgr.mem() << "\n";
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
		{"help", no_argument, &print_help, 1},
		{"checkopt",  no_argument, &checkopt, 1},
		{"verbose",  no_argument, &verbose, 1},
        {"costs", required_argument, 0, 1},
		{0,  0, 0, 0}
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

	if(gen != "")
	{
		warthog::scenario_manager3D sm;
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
	warthog::scenario_manager3D scenmgr;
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

    if(alg == "astar6c")
    {
        run_astar6c(scenmgr, mapfile, alg); 
    }
    else if(alg == "astar26c")
    {
        run_astar26c(scenmgr, mapfile, alg); 
    }
    else
    {
        std::cerr << "err; invalid search algorithm: " << alg << "\n";
    }
}


