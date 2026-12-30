#!/usr/bin/env bash
# Run only on a fresh GitHub-hosted Mac. productbuild installs into /Applications.
set -euo pipefail
[[ ${RUNNER_ENVIRONMENT:-} = github-hosted && $(uname -m) = arm64 ]]
shasum -a 256 -c *.sha256
bundle=CombustionEngineModel.app
test ! -e "/Applications/$bundle"

verify_bundle() {
    local app=$1 binary="$1/Contents/MacOS/CombustionEngineModel"
    codesign --verify --deep --strict "$app"
    lipo -verify_arch arm64 "$binary"
    otool -L "$binary"
    "$binary" --check-install
}

temp=$(mktemp -d)
ditto -x -k ./*.zip "$temp"
verify_bundle "$temp"/CombustionEngineModel-*/"$bundle"
mount="$temp/volume"
hdiutil attach -readonly -nobrowse -mountpoint "$mount" ./*.dmg
trap 'hdiutil detach "$mount"' EXIT
verify_bundle "$mount/$bundle"
hdiutil detach "$mount"
trap - EXIT
sudo installer -pkg ./*.pkg -target /
verify_bundle "/Applications/$bundle"
