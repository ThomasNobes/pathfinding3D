import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import argparse
import os


def clean_file(filename: str):
    # removes map: ... from file
    with open(filename, "r") as f:
        lines = f.readlines()
    with open(filename, "w") as f:
        for line in lines:
            if line.strip("\n")[:4] != "map:":
                f.write(line)


def read_data(filename: str, delim='\t', index=True):
    # loads data into pandas dataframe
    return pd.read_csv(filename, delimiter=delim, index_col=index)


def read_and_clean_data(filename: str):
    # removes map: ... from file
    with open(filename, "r") as f:
        lines = f.readlines()
    with open(filename, "w") as f:
        i = 0
        for line in lines:
            if line[:4] != "map:":
                if line[:6] != "id\talg" or i == 0:
                    f.write(line)
            i += 1
    # loads data into pandas dataframe
    return pd.read_csv(filename, delimiter="\t")


def read_warframe(scen_loc: str, filename: str):
    # reads a single warframe scenario file into a pandas dataframe
    data = []
    with open(scen_loc + filename + '.3dmap.3dscen', 'r') as f:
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
    return pd.DataFrame(dict)


def read_all_warframe(scen_loc: str):
    # reads all warframe scenario files into a pandas dataframe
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

                
def compare_field(df1: pd.DataFrame, 
                  df2: pd.DataFrame, 
                  field: str):
    # returns bool for if we pass check, 
    # and list of errors
    precision = 2
    epsilon = (1.0 / pow(10, precision)) / 2
    incorrect = []
    assert len(df1[field]) == len(df2[field])
    for i in range(len(df1)):
        if abs(df1[field][i] - df2[field][i]) > epsilon:
            incorrect.append(i)
    return len(incorrect) == 0, incorrect


def sanity_check_together(df_list, field_list):
    comp = df_list[0]
    assert len(df_list) > 1
    for i in range(1, len(df_list)):
        df = df_list[i]
        for j in range(len(field_list)):
            field = field_list[j]
            sanity, wrong = compare_field(comp, df, field)
            assert sanity, f'Found {len(wrong)} differences in {field}\nIncorrect indices: ' + str(wrong)
        

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("fname", help="data filename (path)")
    args = parser.parse_args()
    clean_file()
    data = open(args.fname)
    