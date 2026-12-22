#!/bin/bash
# mkcase.sh NAME SCALE V
set -e; N=$1; S=$2; V=$3; cd "$(dirname "$0")"
rm -rf $N; cp -r case_template $N
K=$(python3 -c "print(1.5*(0.01*$V)**2)"); OM=$(python3 -c "print(1.5*(0.01*$V)**2/(5e-6))")
printf 'Ux -%s;\nkIn %s;\nomIn %s;\n' $V $K $OM > $N/params
python3 -c "import mesh; mesh.PROFILE='${PROF:-base}'; mesh.KS=${KS:-3.0}; P,w,nw,nb=mesh.build($S); print('cells',mesh.write_polymesh(P,w,'$N/constant/polyMesh'))"
