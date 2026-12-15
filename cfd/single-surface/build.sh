#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Native shared library only. Never invokes OpenFOAM or a reference model.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
cd "$here"
: "${FOAM_LIBBIN:?Use the private launcher to set the v2412 environment}"
mkdir -p .local
sdk=$here/.local/headers.deb
if [[ -s "$here/.assembly/headers.deb" ]]; then
    sdk=$here/.assembly/headers.deb
elif [[ -s "$here/../headers.deb" ]]; then
    sdk=$here/../headers.deb
fi
if [[ ! -s $sdk ]]; then
    curl -q -fsSL --max-time 300 --connect-timeout 40 --retry 2 \
        https://dl.openfoam.com/repos/deb/dists/noble/main/pool/2412_260127/binary-all/openfoam2412-source_2412.260127-1_all.deb \
        -o "$sdk"
fi
python3 -B sdk.py "$sdk"
g++ -std=c++17 -fPIC -shared -O1 -pthread -fno-strict-aliasing -fmax-errors=5 \
    -DOPENFOAM=2412 -DWM_DP -DWM_LABEL_SIZE=32 -DNoRepository -Dlinux64 -DWM_ARCH_OPTION=64 \
    -iquote .local/include .local/include/library.C -L"$FOAM_LIBBIN" \
    -Wl,-z,defs -Wl,-rpath-link,"$FOAM_LIBBIN" -Wl,-rpath-link,"$FOAM_LIBBIN/sys-openmpi" \
    -ldynamicFvMesh -ldynamicMesh -lfiniteVolume -lmeshTools -lOpenFOAM -L"$FOAM_LIBBIN/sys-openmpi" -lPstream \
    -o .local/libsingleSail.building
mv -f .local/libsingleSail.building .local/libsingleSail.so
sha256sum singleSail.C sdk.py build.sh > .local/build-id
