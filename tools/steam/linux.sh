#!/usr/bin/env bash
# Build against Valve's SDK, then test only the extracted files in the player runtime.
set -euo pipefail
cd "$(dirname "$0")/../.."
version=${1:?Usage: tools/steam/linux.sh VERSION}
[[ "$version" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "Expected major.minor.patch" >&2; exit 2; }
[[ $# -eq 1 || ($# -eq 2 && "${2:-}" = workshop) ]] || { echo "Only the Vulkan workshop is supported" >&2; exit 2; }
runtime=4.0.20261110.268882
build="build/steam-linux-workshop"
mkdir -p "$build"
work=$(mktemp -d "$build/check.XXXXXXXX")

import_runtime() {
    local component=$1 sha=$2 file="$work/$1.tar.gz"
    local url="https://repo.steampowered.com/steamrt4/images/$runtime/com.valvesoftware.SteamRuntime.$component-amd64%2Ci386-steamrt4-sysroot.tar.gz"
    curl --fail --location --retry 3 "$url" --output "$file"
    echo "$sha  $file" | sha256sum -c -
    docker image import "$file" "simulator-sandbox-steamrt4-${component,,}:$runtime"
    unlink "$file"
}

import_runtime Sdk fe641e0281df1e7187c7b256a367f932fd9f8a2a99ca162211ed0f67dddadb57
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
    --mount "type=bind,src=$PWD,dst=/src" --workdir /src \
    -e VERSION="$version" -e BUILD="$build" \
    "simulator-sandbox-steamrt4-sdk:$runtime" /bin/bash -ec '
        cmake -S . -B "$BUILD" -G Ninja -DCMAKE_BUILD_TYPE=Release -DENGINE_VERSION="$VERSION" \
            -DENGINE_STEAM_LINUX=ON
        targets=(steam_depot release_data_tests fbx_model_tests rml_ui_tests)
        cmake --build "$BUILD" --target "${targets[@]}" --parallel 2
        ctest --test-dir "$BUILD" -R "^(release_install|release_upgrade|import_player_data|steam_scripts|fbx_models|rml_ui)$" --no-tests=error --output-on-failure
    '

import_runtime Platform 804c5ad95b0f4da35d6a7b6f316d727c270dc994f07032af6aff0ee3a778bda9
kit="PassingThrough-$version-workshop-SteamPipe"
archive="$kit-linux-x86_64.tar.gz"
(cd "$build/steam" && sha256sum -c "$archive.sha256")
tar -xzf "$build/steam/$archive" -C "$work"
python3 "$work/$kit/steampipe.py"
docker run --rm --network none --read-only --user "$(id -u):$(id -g)" -e HOME=/tmp/player \
    --mount "type=bind,src=$PWD/$work/$kit/content/linux,dst=/game,readonly" \
    "simulator-sandbox-steamrt4-platform:$runtime" "/game/bin/PassingThrough" --check-install
