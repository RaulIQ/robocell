set -e
source install/setup.bash
export PYTHONPATH="/ws:/ws/src/robocell_sim:${PYTHONPATH:-}"
git diff --exit-code HEAD
root=log/paired-285
mkdir "$root"
git rev-parse HEAD | tee "$root/revision"
for name in partitioned recessed_left recessed_right offset_hidden scan_return scan_absent scan_late \
            bends_1 bends_2 bends_3 bends_4 continuous tee_left tee_right tee_hidden screen_left \
            screen_right screen_hidden recessed_hidden partial covered_stop narrow operator_cancel
do
    for mode in search predictive
    do
        options=()
        if [[ $mode == predictive ]]; then
            options+=(--predictive)
        fi
        printf '%s %s\n' "$name" "$mode"
        status=0
        python -m docs.following.validate --domain "$ROS_DOMAIN_ID" --scenario "$name" \
            --seed 284 --output "$root/$name/$mode" "${options[@]}" || status=$?
        printf '%s,%s,%d\n' "$name" "$mode" "$status" >> "$root/status.csv"
    done
done
python -m docs.following.comparison "$root"
