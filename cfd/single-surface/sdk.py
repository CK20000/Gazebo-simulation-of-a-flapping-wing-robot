#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Produce case-distinct quoted C++ includes from verified v2412 package bytes.

DrvFS folds file names. A normal lnInclude symlink layout can shadow C system
headers (in particular time.h) or resolve distinct .H names to the same file.
Only the transitive include closure of the extension is materialized here.
"""
import hashlib
from pathlib import Path
import posixpath
import re
import subprocess
import sys
import tarfile

PACKAGE_HASH = '48fe314aa58984506e082c76ade986ac4b5e95f7472c177903cda72be25a41e0'
UNIT = Path('singleSail.C')
OUT = Path('.local/include')
FOLDERS = ('OpenFOAM', 'OSspecific/POSIX', 'dynamicMesh', 'dynamicFvMesh',
           'finiteVolume', 'meshTools', 'fileFormats', 'sampling')
INCLUDE = re.compile(rb'(?m)^([ \t]*#[ \t]*include[ \t]*)([<"])([^>"\n]+)[>"]')


def extract(deb):
    if hashlib.sha256(deb.read_bytes()).hexdigest()!=PACKAGE_HASH:
        raise ValueError('Incorrect header package digest')
    aliases = {}
    files = {}
    cmd = ['dpkg-deb', '--fsys-tarfile', str(deb)]
    with subprocess.Popen(cmd,stdout=subprocess.PIPE) as source:
        with tarfile.open(fileobj=source.stdout,mode='r|') as archive:
            for entry in archive:
                if '/src/' not in entry.name:
                    continue
                path = entry.name.split('/src/',1)[1]
                if not any(path.startswith(key+'/') for key in FOLDERS):
                    continue
                if '/lnInclude/' in path:
                    folder, leaf = path.split('/lnInclude/',1)
                    if folder in FOLDERS and leaf:
                        target = posixpath.normpath(posixpath.join(folder, 'lnInclude',entry.linkname))
                        aliases[(folder,leaf)] = target
                elif entry.isfile():
                    files[path] = archive.extractfile(entry).read()
        if source.wait():
            raise ValueError('dpkg-deb could not read source package')
    lookup = {}
    for folder in FOLDERS:
        for (key,leaf),target in aliases.items():
            if key==folder:
                lookup.setdefault(leaf,target)
    return files,lookup


def main():
    files,lookup = extract(Path(sys.argv[1]))
    OUT.mkdir(exist_ok=True,parents=True)
    files[str(UNIT)] = UNIT.read_bytes()
    pending = [str(UNIT)]
    emitted = set()

    def encode(name):
        return 'h'+hashlib.sha256(name.encode()).hexdigest()[:24]+'.inc'

    while pending:
        name = pending.pop()
        if name in emitted:
            continue
        emitted.add(name)
        def rewrite(match):
            header = match[3].decode()
            target = posixpath.normpath(posixpath.join(posixpath.dirname(name),header))
            if target not in files:
                target = lookup.get(header)
            if not target or target not in files:
                return match[0]
            pending.append(target)
            return match[1]+b'"'+encode(target).encode()+b'"'
        body = INCLUDE.sub(rewrite, files[name])
        path = OUT / ('library.C' if name==str(UNIT) else encode(name))
        if not path.exists() or path.read_bytes()!=body:
            path.write_bytes(body)
    print('Prepared',len(emitted)-1,'distinct SDK includes',flush=True)


if __name__=='__main__':
    main()
