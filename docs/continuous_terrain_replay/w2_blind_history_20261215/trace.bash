set -eo pipefail
export PYTHONPATH="$PWD/$E:$PYTHONPATH"
python3 "$O/fixture.py" "$J" "$J/build"
VETO_TRACE="$J/main.csv" ROS_DOMAIN_ID=191 python3 "$J/primary.py" "$J" > "$J/main.log" &
pid=$!
VETO_TRACE="$J/old.csv" ROS_DOMAIN_ID=196 python3 "$J/secondary.py" "$J/observer" \
  "$HOME/bags_tmp/w2_align_20261211_1608/w2_align_20261211_1608_0.db3" "$J/old" \
  --previous-motion "$J/build/build_cost_map" --full-history >"$J/old.log"
wait "$pid"
