#!/usr/bin/env bash
set -eu
dest=${1:-build/euroc}
mkdir -p "$dest"
root=https://raw.githubusercontent.com/HKUST-Aerial-Robotics/VINS-Mono/90dabb5ec79946ae42fd2e1e91d4e69aabe1e25d/benchmark_publisher/config
for name in MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult V1_01_easy V1_02_medium V1_03_difficult V2_01_easy V2_02_medium V2_03_difficult; do
  file="$dest/$name.csv"
  if [ ! -s "$file" ]; then
    curl -fsSL --retry 2 "$root/$name/data.csv" -o "$file.part"
    grep -q '^#timestamp' "$file.part"
    mv "$file.part" "$file"
  fi
done
