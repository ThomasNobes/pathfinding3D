#include "basic_lns.h"

warthog::mapf::basic_lns::basic_lns(const Instance& instance, double time_limit, int neighbor_size, int screen) :
        instance(instance), time_limit(time_limit), neighbor_size(neighbor_size), screen(screen) {}

void
warthog::mapf::basic_lns::rouletteWheel()
{
    double sum = 0;
    for (const auto& h : destroy_weights)
        sum += h;
    if (screen >= 2)
    {
        std::cout << "destroy weights = ";
        for (const auto& h : destroy_weights)
            std::cout << h / sum << ",";
    }
    double r = (double) rand() / RAND_MAX;
    double threshold = destroy_weights[0];
    selected_neighbor = 0;
    while (threshold < r * sum)
    {
        selected_neighbor++;
        threshold += destroy_weights[selected_neighbor];
    }
}
