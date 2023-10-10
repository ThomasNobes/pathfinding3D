#ifndef WARTHOG_BASIC_LNS_H
#define WARTHOG_BASIC_LNS_H

// mapf/basic_lns.h
//
// Utilities for working with Large Neighbourhood Search.
//
// @author: tnobes
// @created: 2023-10-10
//

#include "grid.h"
#include "gridmap.h"
#include "pqueue.h"
#include "reservation_table.h"
#include "search_node.h"

#include <vector>

namespace warthog
{

namespace mapf
{

struct Agent
{
    int id;
    SingleAgentSolver* path_planner = nullptr; // start, goal, and heuristics are stored in the path planner
    Path path;

    Agent(const Instance& instance, int id, bool sipp) : id(id)
    {
        if(sipp)
            path_planner = new SIPP(instance, id);
        else
            path_planner = new SpaceTimeAStar(instance, id);
    }
    ~Agent(){ delete path_planner; }

    int getNumOfDelays() const
    {
        return (int) path.size() - 1 - path_planner->my_heuristic[path_planner->start_location];
    }
};

struct Instance
{
    int num_agents = 0;
};

struct IterationStats
{
    int num_of_agents;
    int sum_of_costs;
    double runtime;
    std::string algorithm;
    int sum_of_costs_lowerbound;
    int num_of_colliding_pairs;
    IterationStats(int num_of_agents, int sum_of_costs, double runtime, const std::string& algorithm,
                   int sum_of_costs_lowerbound = 0, int num_of_colliding_pairs = 0) :
            num_of_agents(num_of_agents), sum_of_costs(sum_of_costs), runtime(runtime), algorithm(algorithm),
            sum_of_costs_lowerbound(sum_of_costs_lowerbound), num_of_colliding_pairs(num_of_colliding_pairs) {}
};

class basic_lns
{
    public:
        basic_lns(const Instance& instance, double time_limit, int neighbor_size, int screen);
        ~basic_lns();
        virtual std::string getSolverName() const = 0;

        // statistics
        int num_of_failures = 0; // #replanning that fails to find any solutions
        std::vector<warthog::mapf::IterationStats> iteration_stats; //stats about each iteration
        double runtime = 0;
        double average_group_size = -1;
        int sum_of_costs = 0;

    protected:
        // input params
        const Instance& instance; // avoid making copies of this variable as much as possible
        double time_limit;
        double replan_time_limit; // time limit for replanning
        int neighbor_size;
        int screen;

        // adaptive LNS
        bool ALNS = false;
        double decay_factor = -1;
        double reaction_factor = -1;
        std::vector<double> destroy_weights;
        int selected_neighbor;

        // helper variables
        double start_time;

        void rouletteWheel();
};

};

}

#endif
