#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Ubuntu 24.04, amd64. Private OpenFOAM v2412 prefix; no root or apt changes.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
prefix=$here/.wsl-openfoam/2412
if [[ ! -d $prefix && ${1:-} != install ]]; then
    for parent in "$here/.." "$here/../.." "$here/../../.."; do
        if [[ -x $parent/.wsl-openfoam/2412/usr/bin/mpirun.openmpi ]]; then
            prefix=$(cd "$parent/.wsl-openfoam/2412" && pwd -P)
            break
        fi
    done
fi
export HOME=$here/.runtime/home TMPDIR=$here/.runtime/tmp
export XDG_CACHE_HOME=$HOME/.cache XDG_CONFIG_HOME=$HOME/.config
export MPLCONFIGDIR=$XDG_CACHE_HOME/mpl PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1 LC_ALL=C LANG=C
mkdir -p "$HOME" "$TMPDIR" "$XDG_CACHE_HOME" "$XDG_CONFIG_HOME"
if [[ ${1:-} == install ]]; then
    [[ $(dpkg --print-architecture) == amd64 ]]
    grep -q '^VERSION_CODENAME=noble$' /etc/os-release
    echo 'Checking the base system (no changes to dpkg or apt)...'
    for pkg in libc6 libgmp10 libmpfr6 libgomp1 libfftw3-double3 libopenmpi3t64 libboost-system1.83.0 libstdc++6 libreadline8t64 zlib1g libgcc-s1; do
        dpkg-query -W -f='${Status}\n' "$pkg" | grep -q 'install ok installed' || {
            echo "Missing system prerequisite: $pkg; see README" >&2
            exit 1
        }
    done
    while read -r sha rel; do
        pkgfile=$TMPDIR/${rel##*/}
        echo "Installing ${rel##*/} under $prefix"
        if ! echo "$sha  $pkgfile" | sha256sum -c --status 2>/dev/null; then
            curl -q -fsSL --limit-rate 4M --retry 2 --connect-timeout 30 \
                --max-time 300 "$rel" -o "$pkgfile"
        fi
        echo "$sha  $pkgfile" | sha256sum -c -
        DPKG_DEB_THREADS_MAX=1 dpkg-deb -x "$pkgfile" "$prefix"
        rm -- "$pkgfile"
    done <<'PACKAGES'
62e612c5aaa5de5e2d8ecac038e26ad07c0b8c130db2985a958c5c3baae77c64  https://archive.ubuntu.com/ubuntu/pool/universe/s/scotch/libptscotch-7.0_7.0.4-1ubuntu2_amd64.deb
aea6cb51c92c259751c065ec061908ed3beba62d54185e4dfae5d8eb3230160a  https://archive.ubuntu.com/ubuntu/pool/universe/s/scotch/libscotch-7.0_7.0.4-1ubuntu2_amd64.deb
1224761a93a9273969cb25bce0ad2ed435187cf6c5e689502bd7816358faf2af  https://archive.ubuntu.com/ubuntu/pool/universe/m/mpi-defaults/mpi-default-bin_1.15build1_amd64.deb
1246554675cd86baa4e7e2e4195bed0f7a16d6538d484c347e2379f82791f821  https://archive.ubuntu.com/ubuntu/pool/universe/o/openmpi/openmpi-common_4.1.6-7ubuntu2_all.deb
b99dc4516afc262ad59b52128784565bda9ef16bbe8de4500699d87ec67b1f34  https://archive.ubuntu.com/ubuntu/pool/universe/o/openmpi/openmpi-bin_4.1.6-7ubuntu2_amd64.deb
8d734715802a207de0875ecfc2a2b44399c28cbd4a3f59471a682c56ddaf0310  https://dl.openfoam.com/repos/deb/dists/noble/main/pool/2412_260127/binary-all/openfoam2412-common_2412.260127-1_all.deb
7022b3d4d20fbda9198e7e85510785ce094d91424713233f7571e97cb0d1c80c  https://dl.openfoam.com/repos/deb/dists/noble/main/pool/2412_260127/binary-amd64/openfoam2412_2412.260127-1_amd64.deb
PACKAGES
    echo "Runtime packages installed. No solver invoked."
    exit 0
fi
export WM_PROJECT=OpenFOAM WM_PROJECT_VERSION=v2412
export WM_PROJECT_DIR=$prefix/usr/lib/openfoam/openfoam2412
export FOAM_ETC=$WM_PROJECT_DIR/etc WM_OPTIONS=linux64GccDPInt32Opt
export FOAM_APPBIN=$WM_PROJECT_DIR/platforms/$WM_OPTIONS/bin
export FOAM_LIBBIN=$WM_PROJECT_DIR/platforms/$WM_OPTIONS/lib
export PATH=$FOAM_APPBIN:$prefix/usr/bin:$PATH
export OPAL_PKGDATADIR=$prefix/usr/share/openmpi OPAL_SYSCONFDIR=$prefix/etc/openmpi
export OPAL_BINDIR=$prefix/usr/bin OMPI_MCA_btl=self,vader
export OMPI_MCA_orte_tmpdir_base=$here/.ipc
export OMPI_MCA_mpi_yield_when_idle=1
mkdir -p "$here/.ipc"
export LD_LIBRARY_PATH=$here/.local:$FOAM_LIBBIN:$FOAM_LIBBIN/sys-openmpi:$FOAM_LIBBIN/dummy:$prefix/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
[[ -x $FOAM_APPBIN/pimpleFoam ]] || { echo 'Install with: bash foam.sh install' >&2; exit 2; }
if [[ $# == 0 ]]; then
    echo "A command is required" >&2
    exit 2
fi
exec nice -n 15 ionice -c3 "$@"
