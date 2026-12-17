set -eu
export PYTHONPATH=.:$PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
name=$1
if [ "$name" = baseline ]; then
 mkdir -p terrain7/reference
 sed "s|root=Path('terrain6')|root=Path('terrain7/reference')|;s|sorted(root.glob|sorted(Path('terrain6').glob|" terrain6/build.py >terrain7/reference/build.py
 file=terrain7/reference/build.py
else
 file=terrain7/build.py
fi
/usr/bin/time -f "$name %e %U %S %M" -a -o terrain7/timing.txt python3 "$file" >terrain7/$name.log
