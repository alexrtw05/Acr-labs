#!/bin/bash 

if [ "${1:0:3}" != "NUC" ]; then
    echo "Please provide the nuc name as the first argument, e.g. NUC5, NUC6, etc."
else
    SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
    source $SCRIPT_DIR/remote_car.sh "$1"
    rviz2 -d $SCRIPT_DIR/nuc.rviz
fi