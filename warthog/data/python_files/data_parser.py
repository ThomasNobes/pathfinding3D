import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import argparse
import os


def read_data(filename: str, delim='\t'):
    # loads data into pandas dataframe
    df = pd.read_csv(filename, delimiter=delim,
                       index_col=False, dtype=str)
    types_dict = {
        'id': int,
        'expanded': int,
        'generated': int,
        'reopen': int,
        'surplus': int,
        'heapops': int,
        'nanos': float,
        'pcost': float,
        'plen': int,
        'map': str,
        'scanned': int,
        'width': int,
        'height': int,
        'spath': str
        }
    for col, col_type in types_dict.items():
        if col in df.columns:
            df[col] = df[col].astype(col_type)
    return df


def read_data_from_dir(file_loc: str, filename: str, delim='\t'):
    # reads all data files from a dir into a pandas dataframe
    df = pd.DataFrame()
    filenames = [f for f in os.listdir(file_loc) if f[-4:] == '.out']
    filenames.sort()
    for filename in filenames:
        inn_df = pd.read_csv(filename, delimiter=delim,
                       index_col=False, dtype=str)
        types_dict = {
        'id': int,
        'expanded': int,
        'generated': int,
        'reopen': int,
        'surplus': int,
        'heapops': int,
        'nanos': float,
        'pcost': float,
        'plen': int,
        'map': str,
        'scanned': int,
        'width': int,
        'height': int,
        'spath': str
        }
        for col, col_type in types_dict.items():
            if col in inn_df.columns:
                inn_df[col] = inn_df[col].astype(col_type)
        df = df.append(inn_df, ignore_index=True)
    return df
    
    
    
    df = pd.read_csv(filename, delimiter=delim,
                       index_col=False, dtype=str)
    types_dict = {
        'id': int,
        'expanded': int,
        'generated': int,
        'reopen': int,
        'surplus': int,
        'heapops': int,
        'nanos': float,
        'pcost': float,
        'plen': int,
        'map': str,
        'scanned': int,
        'width': int,
        'height': int,
        'spath': str
        }
    for col, col_type in types_dict.items():
        if col in df.columns:
            df[col] = df[col].astype(col_type)
    return df


def read_and_clean_data(filename: str):
    # removes map: lines and all later occurences
    # of header column names from file
    with open(filename, "r") as f:
        lines = f.readlines()
    flag = False
    with open(filename, "w") as f:
        i = 0
        for line in lines:
            if line[:2] == 'id':
                if not flag:
                    f.write(line)
                flag = True
            elif line[:4] != "map:" and line != "reversing voxels in map\n":
                f.write(line)
            i += 1
    # loads data into pandas dataframe
    return pd.read_csv(filename, delimiter="\t")


def read_scen(scen_loc: str, scen: str):
    # reads all scenario files into a pandas dataframe
    data = []
    with open(scen_loc + scen, 'r') as f:
        lines = f.readlines()
    for line in lines[2:]:
        data.append(line.strip().split())
    mapname = scen_loc + lines[1]
    dict = {'id': [i for i in range(len(data))],
            'sx': [int(data[i][0]) for i in range(len(data))],
            'sy': [int(data[i][1]) for i in range(len(data))],
            'sz': [int(data[i][2]) for i in range(len(data))],
            'gx': [int(data[i][3]) for i in range(len(data))],
            'gy': [int(data[i][4]) for i in range(len(data))],
            'gz': [int(data[i][5]) for i in range(len(data))],
            'pcost': [float(data[i][6]) for i in range(len(data))],
            'hratio': [float(data[i][7]) for i in range(len(data))],
            'map': [mapname]*len(data)}
    df = pd.DataFrame(dict)
    return df


def read_scens_from_dir(scen_loc: str):
    # reads all scenario files from  a dir
    # into a pandas dataframe
    df = pd.DataFrame()
    filenames = [f for f in os.listdir(scen_loc) if f[-7:] == '.3dscen']
    filenames.sort()
    for filename in filenames:
        data = []
        with open(scen_loc + filename, 'r') as f:
            lines = f.readlines()
        for line in lines[2:]:
            data.append(line.strip().split())
        mapname = scen_loc + lines[1]
        dict = {'id': [i for i in range(len(data))],
                'sx': [int(data[i][0]) for i in range(len(data))],
                'sy': [int(data[i][1]) for i in range(len(data))],
                'sz': [int(data[i][2]) for i in range(len(data))],
                'gx': [int(data[i][3]) for i in range(len(data))],
                'gy': [int(data[i][4]) for i in range(len(data))],
                'gz': [int(data[i][5]) for i in range(len(data))],
                'pcost': [float(data[i][6]) for i in range(len(data))],
                'hratio': [float(data[i][7]) for i in range(len(data))],
                'map': [mapname]*len(data)}
        inn_df = pd.DataFrame(dict)
        df = df.append(inn_df, ignore_index=True)
    return df


def write_scen(df, scen_name):
    with open(scen_name, 'w') as f:
        f.write("version 1\n")
        f.write(df["mapname"][0] + "\n")
        for i in range(len(df["id"])):
            sx, sy, sz = df["sx"][i], df["sy"][i], df["sz"][i]
            gx, gy, gz = df["gx"][i], df["gy"][i], df["gz"][i]
            pcost = df["pcost"][i]
            hratio = df["hratio"][i]
            f.write (f"{sx} {sy} {sz} {gx} {gy} {gz} {pcost} {hratio}\n")
    print(f"successfully saved {scen_name}")
            


def read_map_obs(filename):
    data = []
    with open(filename, 'r') as f:
        lines = f.readlines()
    header = lines[0].stripe().split()
    wx, wy, wz = int(header[1]), int(header[2]), int(header[3])
    for line in lines[1:]:
        line = line.strip().split()
        data.append([int(line[0]), int(line[1]), int(line[2])])
    return data, wx, wy, wz
        

