#!/usr/bin/env bash
# Update the COSMOS project files in this folder to another release of
# https://github.com/OpenC3/cosmos-project (e.g. ./update-cosmos.sh v7.7.0).
#
# Use this instead of `openc3.sh upgrade`, which expects the cosmos-project
# repository itself rather than a folder inside another repository.
# Files we own (compose.override.yaml, .gitignore, openc3-cosmos-usagi/, the
# scripts and README of this folder) are left alone.

set -euo pipefail

tag=${1:?usage: $0 vX.Y.Z}
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$tag" https://github.com/OpenC3/cosmos-project.git "$tmp"

# Same set of files as upstream's scripts/linux/sync_openc3.sh, plus licenses
# and the Windows/zsh entry points.
files=(
  .env
  .gitattributes
  LICENSE.md
  LICENSE.txt
  _openc3
  cacert.pem
  compose.yaml
  compose.override.example.yaml
  openc3.sh
  openc3.bat
  openc3-redis/users.acl
  openc3-traefik/traefik.yaml
  openc3-traefik/traefik-ssl.yaml
  openc3-traefik/traefik-letsencrypt.yaml
  plugins/README.md
  plugins/DEFAULT/README.md
  scripts/linux/openc3_util.sh
  scripts/linux/openc3_upgrade.sh
  scripts/windows/openc3_util.bat
  scripts/windows/openc3_upgrade.bat
)

for f in "${files[@]}"; do
  if [[ -e "$tmp/$f" ]]; then
    mkdir -p "$here/$(dirname "$f")"
    cp -p "$tmp/$f" "$here/$f"
  else
    echo "warning: $f no longer exists upstream" >&2
  fi
done

echo "Updated to $tag (OPENC3_TAG=$(grep '^OPENC3_TAG=' "$here/.env" | cut -d= -f2))."
echo "Review with 'git diff -- $here', and compare compose.override.example.yaml"
echo "with compose.override.yaml for new options."
