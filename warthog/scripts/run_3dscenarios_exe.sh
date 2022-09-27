#!/bin/bash
stamp=`date "+%d/%m/%y %H:%M:%S"`" $1"
echo "$stamp $0"

function help
{
	echo "Syntax: ./$0 \"[algorithm]\" \"[path to scenario files]\" \"[args to pass warthog]\" \"[outfile]\" \"[path to executable]\" "
	echo "Example: ./$0 \"jps26c\" \"../../benchmarks/voxel-maps/moving-ai/warframe/*\" \"data\outfile.out\" \"scripts\warthog\" "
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

for i in `ls $2/*.3dmap.3dscen`;
do
        sfile=$i
        echo $sfile
        ./$5 --alg $1 --scen $sfile $3 >> $4 

        if [ "$?" -ne "0" ]
        then
            err="Failed while executing: $0 --scen $sfile $3";
            echo $err
            exit 1
        fi
done
