#!/usr/bin/env bash
# NVIDIA's free models for the forest and the bright sky, into ~/nvidia-assets (SIM-F44).
# About 2.2 GB. Their licence bars hosting them again: never commit these files.
# https://docs.isaacsim.omniverse.nvidia.com/6.3.0/common/license-isaac-sim-asset.html
set -euo pipefail

bucket=https://omniverse-content-production.s3.us-west-2.amazonaws.com
root="$HOME/nvidia-assets"
get() { # URL, file
  [[ -s "$2" ]] && return
  mkdir -p -- "$(dirname -- "$2")"
  curl -sSf --retry 3 -o "$2.part" "$1" && mv -- "$2.part" "$2"
}
export -f get

# The whole tree folder: the models share their materials and textures.
curl -sSf "$bucket/?list-type=2&prefix=Assets/Vegetation/Trees/" |
  grep -oE '<Key>[^<]+</Key>' | sed -E 's#</?Key>##g' | grep -vE '/$|/\.thumbs/' |
  xargs -P 8 -I{} bash -c 'get "$1/$2" "$3/$2"' _ "$bucket" {} "$root"
get "$bucket/Assets/Isaac/6.3/Isaac/Environments/Skies/Cloudy/kloofendal_48d_partly_cloudy_4k.hdr" \
  "$root/Skies/kloofendal_48d_partly_cloudy_4k.hdr"
for f in Leaves.mdl Leaves/Leaves_BaseColor.png Leaves/Leaves_N.png Leaves/Leaves_ORM.png; do
  get "$bucket/Materials/2023_2_1/Base/Natural/$f" "$root/Natural/$f"
done
du -sh "$root"
