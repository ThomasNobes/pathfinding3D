import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from typing import List


def calc_average(buckets: List[int], min_buck_num: int):
    avg_buckets = [None] * len(buckets)
    for i in range(len(buckets)):
        if len(buckets[i]) > min_buck_num:
            avg_buckets[i] = np.mean(buckets[i])
    return avg_buckets


def calc_std_dev(buckets: List[int], min_buck_num: int):
    std_buckets = [None] * len(buckets)
    for i in range(len(buckets)):
        if len(buckets[i]) > min_buck_num:
            std_buckets[i] = np.std(buckets[i])
    return std_buckets


def take_log10(arr: List[int]):
    for i in range(len(arr)):
        if arr[i] != None:
            arr[i] = np.log10(arr[i])
    return arr


def get_buckets(astar: pd.DataFrame, data: pd.DataFrame,
               bucket_size: int, speed_name: str):
    max_exp = max(astar["expanded"])
    num_buckets = int(max_exp / bucket_size) + 1
    print("num buckets:", num_buckets)
    buckets = [[] for _ in range(num_buckets)]
    for i in range(len(astar["expanded"])):
        exp = astar["expanded"][i]
        bucket_id = int(exp // bucket_size)
        if exp == max_exp:
            bucket_id -= 1
        buckets[bucket_id].append(data[speed_name][i])
    return buckets


def calc_speedup(astar: pd.DataFrame, jps: pd.DataFrame,
                field: str, speed_name: str, take_log: bool):
    if take_log:
        speedup = np.log10(astar[field]/jps[field])
    else:
        speedup = astar[field]/jps[field]
    jps[speed_name] = speedup
    return jps


def plot_speedup(astar: pd.DataFrame, jps: pd.DataFrame,
                field: str, speed_name: str, take_err_log: bool,
                bucket_size: int, min_buck_num: int, alg: str,
                bench: str, xlabel: str, ylabel: str):
    plt.rcParams.update({'font.size': 22})
    jps = calc_speedup(astar, jps, field, speed_name, take_log=False)
    buckets = get_buckets(astar, jps, bucket_size, speed_name)
    averages = calc_average(buckets, min_buck_num)
    if take_err_log:
        averages = take_log10(averages)
        stds = calc_std_dev(take_log10(buckets), min_buck_num)
    else:
        stds = calc_std_dev(buckets, min_buck_num)
    fig, ax = plt.subplots(figsize=(11, 6)) 
    ax.set_title(f"{speed_name}: {alg}, {bench}")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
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
    # NB: may change these to [0.5,1,2,5,10], [1,2,5,10], etc.
    labs = [1, 2, 5, 10, 17]
    labelVals = np.array(labs)  
    labelPos = np.log10(labelVals)
    ax.set_yticks(labelPos)
    ax.set_yticklabels(labelVals)
    # ax.set_ylim(0, np.log10(max(labs)))
    plt.tight_layout()
    return fig


def plot_speedup_comparison(astar: pd.DataFrame, 
                df_list: List[pd.DataFrame],
                label_list: List[str],
                field: str, speed_name: str, take_err_log: bool,
                bucket_size: int, min_buck_num: int, alg: str,
                bench: str, xlabel: str, ylabel: str):
    plt.rcParams.update({'font.size': 22})
    colours = ["red", "blue", "black"]
    fig, ax = plt.subplots(figsize=(11, 6)) 
    ax.set_title(f"{speed_name}: {alg}, {bench}")
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    for id in range(len(df_list)):
        jps = df_list[id]
        jps = calc_speedup(astar, jps, field, speed_name, take_log=False)
        buckets = get_buckets(astar, jps, bucket_size, speed_name)
        averages = calc_average(buckets, min_buck_num)
        if take_err_log:
            averages = take_log10(averages)
            stds = calc_std_dev(take_log10(buckets), min_buck_num)
        else:
            stds = calc_std_dev(buckets, min_buck_num)
        y = []
        x = []
        for i in range(len(averages)):
            if averages[i] is not None:
                x.append(i*bucket_size + int(bucket_size/2))
                y.append(averages[i])
        ax.errorbar(x, y,
                yerr=[stds[int(i/bucket_size)] for i in x],
                fmt='-o', color=colours[id], ecolor=colours[id],
                label=label_list[id])
    ax.axhline(linewidth=1, color="dimgray")
    # NB: may change these to [0.5,1,2,5,10], [1,2,5,10], etc.
    labs = [1, 2, 5, 10, 17]
    labelVals = np.array(labs)  
    labelPos = np.log10(labelVals)
    ax.set_yticks(labelPos)
    ax.set_yticklabels(labelVals)
    ax.legend(loc='best')
    # ax.set_ylim(0, np.log10(max(labs)))
    plt.tight_layout()
    return fig


def get_xyz(node_id, mapwidthx, mapwidthy):
    z = node_id // (mapwidthx * mapwidthy)
    a = node_id - (mapwidthx * mapwidthy * z)
    y = a // mapwidthx
    x = a % mapwidthx
    return x, y, z


def df_to_latex(df: pd.DataFrame, speed_name: str, field: str):
    res = createDataResults(df, names, field)
    return res.to_latex()


def get_quantiles(arr):
    import numpy as np
    Q1 = np.quantile(arr, .25)
    med = np.quantile(arr, .50)
    Q3 = np.quantile(arr, .75)
    mean = np.mean(arr)
    return Q1, med, Q3, mean


def createDataResults(allData: pd.DataFrame, alg_names: List[str],
                      field: str, speed_name: str, take_log: bool):
    minData = []
    Q1Data = []
    medData = []
    Q3Data = []
    maxData = []
    meanData = []
    for i in range(len(allData)):
        data = allData[i]
        data = calc_speedup(allData[0], data, field, speed_name, take_log)
        Q1, med, Q3, mean = get_quantiles(data[field])
        minData.append(np.min(data[field]))
        Q1Data.append(Q1)
        medData.append(med)
        Q3Data.append(Q3)
        maxData.append(np.max(data[field]))
        meanData.append(mean)
    combinedData = [minData, Q1Data, medData, Q3Data, maxData, meanData]
    columnNames = ["Min", "Q1", "Med", "Q3", "Max", "Avg"]
    df = pd.DataFrame({columnNames[i]: combinedData[i] for i in range(len(columnNames))})
    df.index = alg_names
    return df


def boxplot(df_list: List[pd.DataFrame], 
            label_list: List[str],
            field: str,
            miny: int=None,
            maxy: int=None):
    fig, ax = plt.subplots(1, len(df_list), 
                           figsize=(3*len(df_list), 5))
    assert len(df_list) == len(label_list)
    for i in range(len(label_list)):
        ax[i].set_title(label_list[i])
    for i in range(len(df_list)):
        ax[i].boxplot(df_list[i][field]/1000000)
        if miny is not None:
            assert maxy is not None
            if maxy is not None:
                ax[i].set_ylim(miny,maxy)
    return fig