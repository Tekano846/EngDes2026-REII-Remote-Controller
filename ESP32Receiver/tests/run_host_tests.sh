#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
out=$(mktemp -d); trap 'rm -rf "$out"' EXIT
for t in test_motion test_hoist; do
 cc -std=c11 -Wall -Wextra -Werror -I main tests/$t.c main/motion_control.c main/receiver_state.c -o "$out/$t"
 "$out/$t"
done
cc -std=c11 -Wall -Wextra -Werror -DCRANE_TROLLEY_BENCH=0 -I tests/stubs -I main tests/test_motor_bench.c main/motion_port.c main/motion_bench.c -o "$out/bench"
"$out/bench"
cc -std=c11 -Wall -Wextra -Werror -DHOIST_ALLOW_ENABLED_IDLE=0 -DHOIST_DRIVER_READY_TIMEOUT_US=0 -DCRANE_TROLLEY_BENCH=0 -I tests/stubs -I main tests/test_motor_bench.c main/motion_port.c main/motion_bench.c -o "$out/bench_inhibited"
"$out/bench_inhibited"
cc -std=c11 -Wall -Wextra -Werror -I main tests/test_vfd_ramp.c -o "$out/ramp"
"$out/ramp"

cc -std=c11 -Wall -Wextra -Werror -I tests/stubs -I main tests/test_motor_bench.c main/motion_port.c main/motion_bench.c -o "$out/trolley"
"$out/trolley"
