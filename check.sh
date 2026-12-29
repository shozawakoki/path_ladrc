#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
python3 -m unittest discover -s test -v
g++ -std=c++17 -Wall -Wextra -Werror test/gate.cpp -o "$tmp/gate"
"$tmp/gate"
g++ -std=c++17 -Wall -Wextra -Werror test/port.cpp -o "$tmp/port"
"$tmp/port"
g++ -std=c++17 -Wall -Wextra -Werror -Iintegration -Iintegration/bench test/bench.cpp -o "$tmp/bench"
"$tmp/bench"
python3 simulate.py "$tmp/bridged" --stride 20
for trial in "$tmp"/bridged/synthetic/*/flat/auto_*; do
  python3 -c 'from path_ladrc.replay import main; main()' "$trial"
done
