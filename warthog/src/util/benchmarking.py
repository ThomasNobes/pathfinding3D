import pandas as pd
import matplotlib.pyplot as plt
import numpy as np


def get_quantiles(arr):
    import numpy as np
    Q1 = np.quantile(arr, .25)
    med = np.quantile(arr, .50)
    Q3 = np.quantile(arr, .75)
    mean = np.mean(arr)
    return Q1, med, Q3, mean


def calc_average(buckets):
    avg_buckets = [None] * len(buckets)
    for i in range(len(buckets)):
        if len(buckets[i]) > 10:
            avg_buckets[i] = np.mean(buckets[i])
    return avg_buckets


def calc_std_dev(buckets):
    std_buckets = [None] * len(buckets)
    for i in range(len(buckets)):
        if len(buckets[i]) > 10:
            std_buckets[i] = np.std(buckets[i])
    return std_buckets


def takeLog10(arr):
    for i in range(len(arr)):
        if arr[i] != None:
            arr[i] = np.log10(arr[i])
    return arr


def calc_speedup(astar, jps, log=False):
    if log:
        speedup = np.log10(astar["search_time"]/jps["search_time"])
    else:
        speedup = astar["search_time"]/jps["search_time"]
        # speedup = [0]*len(astar['search_time'])
        # for i in range(len(astar['search_time'])):
        #     if i < 5:
        #         print('speedup:', astar['search_time'][i]/jps['search_time'][i], 'astar:', astar['search_time'][i], 'jps:', jps['search_time'][i])
        #     speedup[i] = astar['search_time'][i]/jps['search_time'][i]
    jps["speedup"] = speedup
    return jps


def calc_speedup_exp(astar, jps, log=False):
    if log:
        speedup = np.log10(astar["nodes_expanded"]/jps["nodes_expanded"])
    else:
        speedup = astar["nodes_expanded"]/jps["nodes_expanded"]
    jps["speedup_exp"] = speedup
    return jps


def get_buckets(astar, data, bucket_size):
    max_exp = max(astar["nodes_expanded"])
#   max_exp = max(data["nodes_expanded"])
    print("max expanded:", max_exp)
    num_buckets = int(max_exp / bucket_size) + 1
    print("num buckets:", num_buckets)
    buckets = [[] for _ in range(num_buckets)]
    for i in range(len(astar["nodes_expanded"])):
        exp = astar["nodes_expanded"][i]
#         exp = data["nodes_expanded"][i]
        bucket_id = int(exp // bucket_size)
        if exp == max_exp:
            bucket_id -= 1
        buckets[bucket_id].append(data["speedup"][i])
    return buckets


def get_buckets_exp(astar, data, bucket_size):
    max_exp = max(astar["nodes_expanded"])
#   max_exp = max(data["nodes_expanded"])
    print("max expanded:", max_exp)
    num_buckets = int(max_exp / bucket_size) + 1
    print("num buckets:", num_buckets)
    buckets = [[] for _ in range(num_buckets)]
    for i in range(len(astar["nodes_expanded"])):
        exp = astar["nodes_expanded"][i]
#         exp = data["nodes_expanded"][i]
        bucket_id = int(exp // bucket_size)
        if exp == max_exp:
            bucket_id -= 1
        buckets[bucket_id].append(data["speedup_exp"][i])
    return buckets


def plot_speedup_boxplot(df_list, label_list, log=False):
    fig, ax = plt.subplots(1, len(df_list)-1, figsize=(6*(len(df_list)-1), 6))
    astar_data = df_list[0]
    for i in range(1, len(df_list)):
        df = df_list[i]
        df = calc_speedup(astar_data, df, log)
        ax[i-1].boxplot(df["speedup"])
        ax[i-1].set_title(f"Warframe Speedup: {label_list[i]}")
    return fig


def print_time_stats(data_list, name_list, max_time_list, max_map_list):
    for i in range(len(data_list)):
        total_time = data_list[i]["search_time"].sum()
        print(f"{name_list[i]} total time taken: ~", round(total_time / 1000000 / 60 ), "minutes =", round(total_time / 1000000 / 60 /60, 2), "hours")
        print(f"{name_list[i]} most time spent on one map:", round(max_time_list[i] / 1000000 / 60 , 2), f"minutes --- MAP: {max_map_list[i]}")
        print("-"*50)


def sanity_check(data_list):
    compare = data_list[0]
    count = 0
    precision = 2
    epsilon = (1.0 / pow(10, precision)) / 2
    for i in range(1, len(data_list)):
        data = data_list[i]
        for j in range(len(data)):
            if abs(data["pcost"][j] - compare["pcost"][j]) > epsilon:
                count += 1
                if count < 10:
                    print(f"difference in row {j}: difference: {abs(compare['pcost'][j] - data['pcost'][j])}")
                    print(f"{compare['pcost'][j]}, {data['pcost'][j]}")
    print("total differences:", count)


def plot_speedup_comparison(astar_data, jps_data, bucket_size, labelVals):
    plt.rcParams.update({'font.size': 22})
    jps_data = calc_speedup(astar_data, jps_data)
    buckets = get_buckets(astar_data, jps_data, bucket_size)
    averages = calc_average(buckets)
    averages = takeLog10(averages)
    print('averages:', [round(averages[i], 2) for i in range(len(averages))])
    stds = calc_std_dev(takeLog10(buckets))
    fig, ax = plt.subplots(figsize=(11, 6)) 
    ax.set_title("Search Time Speedup: Warframe")
    ax.set_xlabel("Nodes Expanded by A*")
    ax.set_ylabel("Average Speedup Factor")
    y = []
    x = []
    for i in range(len(averages)):
        if averages[i] is not None:
            x.append(i*bucket_size + int(bucket_size/2))
            y.append(averages[i])
    ax.errorbar(x, y,
            yerr=[stds[int(i/bucket_size)] for i in x],
            fmt='-o', color="black", ecolor="black")
    ax.axhline(linewidth=1, color="dimgray")
    # labelVals = np.array([1, 2, 5, 10, 17])  # may want to change these to [0.5,1,2,5,10] or [1,2,5,10] something else.
    labelPos = np.log10(labelVals)
    ax.set_yticks(labelPos)
    ax.set_yticklabels(labelVals)
    plt.tight_layout()
#     ax.set_ylim(0, 1)
    return fig
