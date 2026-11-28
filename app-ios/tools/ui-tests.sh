#!/bin/zsh
# Runs the UI tests on one simulator against seven mock robots.
# Usage: tools/ui-tests.sh <simulator name or id> [base port] [xcodebuild options]
set -eu
cd "${0:A:h}/.."
sim=${1:?Usage: tools/ui-tests.sh <simulator name or id> [base port] [xcodebuild options]}
shift
base=18480
if [[ ${1-} == <-> ]]; then base=$1; shift; fi

# FlowTests expects these robots on the base port and the six after it, in this order.
mocks=("--speed 10" "--speed 10 --legacy" "--speed 10 --block 0" "--speed 2" "--speed 0.05"
    "--speed 0.2 --drop-after 15" "--speed 0.2 --drop-after 15")
tmp=$(mktemp -d)
pids=()
# Waits until the mocks and the test run are gone.
trap 'kill $pids 2>/dev/null || true; wait; rm -rf "$tmp"' EXIT
trap 'exit 130' INT TERM
for i in {1..$#mocks}; do
    python3 -I tools/mock_robot.py --port $((base + i - 1)) ${=mocks[i]} >"$tmp/$i.log" 2>&1 &
    pids+=($!)
done

xcrun simctl bootstatus "$sim" -b >/dev/null
# One id for both steps, so the photo and the tests use the same device.
udid=$(xcrun simctl getenv "$sim" SIMULATOR_UDID)
# The simulator service may not read Documents or Desktop, so the photo goes from a temporary folder.
cp tools/mat.jpg "$tmp"
xcrun simctl addmedia "$udid" "$tmp/mat.jpg"
rm "$tmp/mat.jpg"
for i in {1..$#pids}; do
    kill -0 $pids[i] 2>/dev/null || { echo "A mock robot did not start." >&2; cat "$tmp/$i.log" >&2; exit 1; }
done

TEST_RUNNER_DESKDOZER_ROBOT_PORT=$base xcodebuild test -project DeskDozer.xcodeproj -scheme DeskDozer \
    -destination "id=$udid" -only-testing:DeskDozerUITests -parallel-testing-enabled NO "$@" &
# In the background, so INT and TERM stop the run at once.
pids+=($!)
wait $!
