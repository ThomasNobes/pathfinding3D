from data_parser import read_data_from_dir, read_data, read_scens_from_dir, write_scen, read_map_obs
from map_generation import get_space_voxels


def gen_bloated_scen(mapname: str, spaceVoxels: list, N: int):
    import random
    from time import time
    start_t = time()
    f = open(mapname + ".3dscen", "w")
    f.write("version 1\n")
    f.write(mapname + ".3dmap\n")
    scenarios = []
    while len(scenarios) < N:
        if len(scenarios) % 5 == 0:
            end = time()
            print(f"{round(len(scenarios)/N * 100, 2)}% | Have Generated {len(scenarios)} scenarios | t= {round((end - start_t)/60, 2)} mins")
        rand1 = random.randrange(0, len(spaceVoxels), 1)
        rand2 = random.randrange(0, len(spaceVoxels), 1)
        while rand1 == rand2:
            rand2 = random.randrange(len(spaceVoxels))
        s = spaceVoxels[rand1]
        g = spaceVoxels[rand2]
        scenario = [s, g]
        if scenario not in scenarios:
            scenarios.append(scenario)
            f.write(f"{s[0]} {s[1]} {s[2]} {g[0]} {g[1]} {g[2]} 1 1\n")
    f.close()
    end = time()
    print("total time taken:", round((end - start_t)/60, 2), "mins")
    return scenarios


def gen_bloated_scens_from_dir(map_loc, base_loc, map_names, num_instances):
    for i in range(len(map_names)):
        map_dir = base_loc + map_names[i] + "/"
        space_vox = get_space_voxels(map_loc + map_names[i] + "_2d25um.3dmap")
        gen_bloated_scen(map_names[i], space_vox, num_instances)


def write_cost_file(data, filename):
    # writes a cost file based on the number of nodes expanded by A*.
    with open(filename, 'w') as f:
        for i in range(len(data)):
            f.write(str(data["nodes_expanded"][i]) + "\n")
    print(f"successfully generated cost file {filename}")


def write_multiple_cost_files(base_loc, map_names):
    # writes multiple cost files for each map in map_names
    for i in range(len(map_names)):
        map_dir = base_loc + map_names[i] + "/"
        astar = read_data_from_dir(map_dir)
        write_cost_file(astar, map_dir + map_names[i] + ".cost")


def cull_data(data, indices):
    # returns a dataframe after culling all instances that are 
    # not returned from the bucketing procedure laid out in 
    # [Hechenberger, Ryan et. al. Benchmarks for Pathfinding Search: Iron Harvest]
    int_indices = [int(indices[i]) for i in range(len(indices))]
    df = data.iloc[int_indices,:]
    df = df.reset_index()
    return df


def gen_culled_scen(data_filename, bucket_filename, scen_filename):
    # generates and writes a culled scenario from a bucket file
    # and data for nodes expanded by A*
    buckets = []
    with open(bucket_filename, "r") as f:
        num_instances = int(f.readline().strip().split()[0])
        while True:
            line = f.readline().strip().split()
            if not line:
                break
            buckets.append(line)
    indices = []
    num_buckets = len(buckets)
    for i in range(num_buckets):
        for j in range(int(int(num_instances)/int(num_buckets))):
            indices.append(buckets[i][j])
    data = read_data(data_filename)
    culled_data = cull_data(data, indices)
    write_scen(culled_data, scen_filename)
    print(f"successfully generated scenario file {scen_filename}")


def cull_scens_from_dir(base_loc, map_names):
    # generates and writes a culled scenarios
    # for all maps in the directory
    for i in range(len(map_names)):
        map_dir = base_loc + map_names[i] + "/"
        gen_culled_scen(data_filename=map_dir, 
                        bucket_filename=map_dir + map_names[i] + ".buck",
                        scen_filename=map_dir + map_names[i] + ".3dscen")

