#!/bin/bash
stamp=`date "+%d/%m/%y %H:%M:%S"`" $2"
echo "$stamp $0"
echo "$stamp $0" >> log

function help
{
    echo "Syntax: ./$0 \"[path to executable]\" \"[algorithm]\" \"[path to scenario files]\" \"[args to pass warthog]\" \"[outfile]\" "
    echo "Example: ./$0 \"./build/fast/bin/warthog\" \"jps26c\" \"../../benchmarks/voxel-maps/moving-ai/warframe/*\" \"./data/outfile.tsv\" "
    echo "NB:"
    echo "Quotation marks are important. Don't omit them!"
    echo "It may also be necessary to append the wildcard character * to the end of "
    echo "the path if every file in the target directory is a scenario"
}

if [ $# -le 1 ]
then
    echo "Error: Invalid syntax. $0 $1 $2 $3 $4 $5"
    help
    exit 1
fi

exe=$1
alg=$2
scen_path=$3
args=$4
out=$5

runs=
if [ -n "$3" ]
then
	runs=$3
else
	runs=1
fi

for ((x=1;x<=$runs;x++)) ; do
    for i in `ls $3/*.3dscen`;
    do
        sfile=$i
        echo $sfile
        ./$exe --alg $alg --scen $sfile $args >> $out

        if [ "$?" -ne "0" ]
        then
            err="Failed while executing: $0 --scen $sfile $args";
            echo $err >> log
            echo $err
            exit 1
        fi
    done
done