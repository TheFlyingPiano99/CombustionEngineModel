#!/usr/bin/env bash
# Run only inside a disposable distribution container. Arguments are native packages.
set -euo pipefail
[[ $# -gt 0 && $EUID -eq 0 && -f /.dockerenv ]] || {
    echo 'Expected a disposable Docker container and one or more DEB or RPM files' >&2
    exit 2
}
app=/usr/bin/CombustionEngineModel
resources=/usr/share/CombustionEngineModel
export DEBIAN_FRONTEND=noninteractive
if command -v apt-get >/dev/null; then apt-get update; fi
for package in "$@"; do
    test ! -e "$app"
    test ! -e "$resources"
    (cd "$(dirname "$package")" && sha256sum -c "$(basename "$package").sha256")
    case "$package" in
        *.deb)
            name=$(dpkg-deb -f "$package" Package)
            if dpkg-query -W -f='${Status}' "$name" 2>/dev/null | grep -q 'ok installed'; then exit 1; fi
            apt-get install -y --no-install-recommends "$(realpath "$package")"
            remove=(apt-get remove -y "$name")
            ;;
        *.rpm)
            name=$(rpm -qp --qf '%{NAME}' "$package")
            if rpm -q "$name" >/dev/null; then exit 1; fi
            dnf install -y "$(realpath "$package")"
            remove=(dnf remove -y "$name")
            ;;
        *) echo "Unsupported package $package" >&2; exit 2 ;;
    esac
    libraries=$(ldd "$app")
    echo "$libraries"
    if grep -Fq 'not found' <<< "$libraries"; then exit 1; fi
    case "$package" in
        *-workshop-*) test -s "$resources/assets/models/hangar.fbx" ;;
        *-dashboard-*)
            test ! -e "$resources/assets"
            if grep -q libvulkan <<< "$libraries"; then exit 1; fi
            ;;
        *) exit 2 ;;
    esac
    (cd /tmp && "$app" --check-install)
    "${remove[@]}"
    test ! -e "$app"
    test ! -e "$resources"
    echo "Installed, checked and removed $package"
done
