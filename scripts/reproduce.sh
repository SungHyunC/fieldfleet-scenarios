#!/usr/bin/env bash
set -eo pipefail

# Run from the repository root, in the Jazzy base image or on Ubuntu with Jazzy installed.
seed=${1:-42}
output=${2:-$(mktemp -d "$PWD/results.XXXXXX")}
mkdir -p "$output"
output=$(realpath "$output")
if [[ -e "$output/bags" ]]; then
    echo 'Use a fresh output path for the bags.' >&2
    exit 1
fi
mkdir -p "$output/bags"

upstream_root=$PWD/vendor
if [[ -n ${FIELDFLEET_SIBLING_ROOT:-} ]]; then
    upstream_root=$(realpath "$FIELDFLEET_SIBLING_ROOT")
    python3 scripts/vendor_sources.py verify --upstream-root "$upstream_root"
else
    python3 scripts/vendor_sources.py verify
fi
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FIELDFLEET_SEED=$seed FIELDFLEET_TEST_OUTPUT=$output/bags
colcon build --merge-install --packages-select fieldfleet_scenarios --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "-DFIELDFLEET_SIBLING_ROOT=$upstream_root"
source install/setup.bash

analysis_source=$(mktemp -d)
trap 'rm -rf -- "$analysis_source"' EXIT
analysis_checkout=$upstream_root/fieldfleet-analysis
mkdir -p "$analysis_source/src/fieldfleet_analysis"
cp "$analysis_checkout/"{README.md,pyproject.toml} "$analysis_source/"
cp "$analysis_checkout/src/fieldfleet_analysis/"{__init__,__main__,bag,demo,metrics,output,plot}.py \
    "$analysis_source/src/fieldfleet_analysis/"
python3 -m venv .venv
.venv/bin/python -m pip install "$analysis_source"

test_status=0
colcon test --merge-install --packages-select fieldfleet_scenarios \
    --event-handlers console_direct+ --return-code-on-test-failure || test_status=$?
colcon test-result --verbose || test_status=$?

analysis_status=0
for scenario in baseline crash blocked proximity; do
    if [[ ! -f "$output/bags/$scenario/metadata.yaml" ]]; then
        echo "Missing closed bag for $scenario" >&2
        analysis_status=1
        continue
    fi
    report="$output/analysis/$scenario"
    .venv/bin/python -m fieldfleet_analysis "$output/bags/$scenario" --output "$report" || analysis_status=$?
    .venv/bin/python scripts/check_analysis.py "$output/bags/$scenario" "$report" "$scenario" "$seed" \
        | tee -a "$output/evidence.txt" || analysis_status=$?
done

# Exercise the installed reviewer command as well as the launch_testing entry point.
if [[ $test_status == 0 && $analysis_status == 0 ]]; then
    ros2 launch fieldfleet_scenarios survey.launch.py scenario:=crash "seed:=$seed" \
        "bag_dir:=$output/bags/crash_cli"
    ros2 bag info "$output/bags/crash_cli" | tee "$output/crash-bag-info.txt"
    .venv/bin/python -m fieldfleet_analysis "$output/bags/crash_cli" --output "$output/analysis/crash_cli"
    for artifact in summary.csv events.csv report.md; do
        cmp "$output/analysis/crash/$artifact" "$output/analysis/crash_cli/$artifact"
    done
fi

echo "Evidence directory $output"
(( test_status == 0 && analysis_status == 0 ))
