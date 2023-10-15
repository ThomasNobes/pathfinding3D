#ifndef WARTHOG_LNS2_H
#define WARTHOG_LNS2_H

// mapf/lns.h
//
// Utilities for working with Large Neighbourhood Search 2.
//
// @author: tnobes
// @created: 2023-10-10
//

#include "grid.h"
#include "gridmap.h"
#include "pqueue.h"
#include "reservation_table.h"
#include "search_node.h"
#include "basic_lns.h"

#include <vector>
#include <unordered_set>

namespace warthog
{

namespace mapf
{
enum destroy_heuristic { RANDOMAGENTS, RADOMWALK, INTERSECTION, DESTROY_COUNT };
};


class lns2: public basic_lns
{
    public:
        lns2(const Instance& instance, double time_limit,
            const std::string & init_algo_name, const std::string & replan_algo_name, const std::string & destory_name,
            int neighbor_size, int num_of_iterations, bool init_lns, const std::string & init_destory_name, int screen);
        ~lns2()
        {
            delete init_lns;
        }

        std::vector<warthog::mapf::agent> agents;
        double preprocessing_time = 0;
        double initial_solution_runtime = 0;
        int initial_sum_of_costs = -1;
        int sum_of_costs_lowerbound = -1;
        int sum_of_distances = -1;
        int restart_times = 0;


        bool getInitialSolution();
        bool run();
        void validateSolution() const;
        void writeIterStatsToFile(const std::string & file_name) const;
        void writeResultToFile(const std::string & file_name) const;
        void writePathsToFile(const std::string & file_name) const;
        std::string getSolverName() const override { return "LNS(" + init_algo_name + ";" + replan_algo_name + ")"; }

    private:
        InitLNS* init_lns = nullptr;
        std::string init_algo_name;
        std::string replan_algo_name;
        bool use_init_lns; // use LNS to find initial solutions
        destroy_heuristic destroy_strategy = RANDOMWALK;
        int num_of_iterations;
        std::string init_destory_name;

        std::unordered_set<int> tabu_list; // used by randomwalk strategy

        bool runPP();

        void chooseDestroyHeuristicbyALNS();

        bool generateNeighborByRandomWalk();
        bool generateNeighborByIntersection();

        int findMostDelayedAgent();
        int findRandomAgent() const;
        void randomWalk(int agent_id, int start_location, int start_timestep,
                        std::set<int>& neighbor, int neighbor_size, int upperbound);
};


}

#endif
