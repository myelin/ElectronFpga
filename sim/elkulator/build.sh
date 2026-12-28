#!/bin/sh
# Fetch Elkulator and build it with the RTL linked in.  Run "make elkulator" in
# the sim directory, which builds the RTL library first.
#
# Needs: apt install autoconf automake liballegro4-dev libopenal-dev libalut-dev zlib1g-dev
set -e
here=$(cd "$(dirname "$0")" && pwd)
sim=$(dirname "$here")
dest=$sim/build/elkulator
commit=6cab45a

if [ ! -d "$dest" ]; then
    git clone -q https://github.com/stardot/elkulator "$dest.tmp"
    git -C "$dest.tmp" checkout -q $commit
    git -C "$dest.tmp" apply "$here/elkulator.patch"
    mv "$dest.tmp" "$dest"
fi
cp "$here/rtl.cpp" "$here/rtl.h" "$dest/src/"
cd "$dest"
if [ ! -f Makefile ]; then
    autoreconf -i
    ./configure CFLAGS="-O2 -fcommon -w"
fi
# The library isn't a dependency that automake knows about, so always relink.
rm -f src/elkulator elkulator
make ELECTRON_SIM="$sim"
