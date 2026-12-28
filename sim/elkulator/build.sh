#!/bin/sh
# Fetch Elkulator and build it with the RTL linked in.  Run "make elkulator" in
# the sim directory, which builds the RTL library first and passes its path.
#
# Linux needs: apt install autoconf automake liballegro4-dev libopenal-dev libalut-dev zlib1g-dev
# macOS needs: brew install allegro freealut
#
# Elkulator is written for Allegro 4, which doesn't support current versions of
# macOS, so there it is built against allegro5/, a small Allegro 4 lookalike.
set -e
here=$(cd "$(dirname "$0")" && pwd)
sim=$(dirname "$here")
lib=${1:-$sim/build/libelectron_sim.a}
dest=$sim/build/elkulator
commit=6cab45a

if [ ! -d "$dest" ]; then
    rm -rf "$dest.tmp"
    git clone -q https://github.com/stardot/elkulator "$dest.tmp"
    git -C "$dest.tmp" checkout -q $commit
    mv "$dest.tmp" "$dest"
fi
if ! cmp -s "$here/elkulator.patch" "$dest/applied.patch"; then
    git -C "$dest" checkout -q -- src
    git -C "$dest" apply "$here/elkulator.patch"
    cp "$here/elkulator.patch" "$dest/applied.patch"
fi
cp "$here/rtl.cpp" "$here/rtl.h" "$dest/src/"

# Elkulator won't start unless it finds all of these.  Blank ROMs stand in for the
# ones that aren't in this repository; replace them to use the expansions.
mkdir -p "$dest/roms"
[ -f "$dest/roms/os" ] || cp "$sim/build/roms/os.rom" "$dest/roms/os"
[ -f "$dest/roms/basic.rom" ] || cp "$sim/build/roms/basic.rom" "$dest/roms/"
for rom in os300.rom adfs.rom dfs.rom sndrom plus1.rom; do
    [ -f "$dest/roms/$rom" ] || dd if=/dev/zero of="$dest/roms/$rom" bs=16384 count=1 2>/dev/null
done
cd "$dest"

if [ "$(uname)" = Darwin ]; then
    brew=$(brew --prefix)
    flags="-O2 -w -DGL_SILENCE_DEPRECATION -I$here/allegro5 -I$brew/include"
    rm -rf obj
    mkdir obj
    for f in $(sed -n '/^elkulator_SOURCES/,/^$/p' src/Makefile.am | tr ' ' '\n' | grep '\.c$'); do
        [ $f = allegro_icon.c ] && continue # sets the X11 icon
        cc $flags -std=gnu17 -fcommon -c src/$f -o obj/$f.o
    done
    cc $flags -std=gnu17 -c "$here/allegro5/compat.c" -o obj/compat.c.o
    c++ $flags -std=c++17 -I"$sim" -c src/rtl.cpp -o obj/rtl.cpp.o
    # allegro_main looks up a symbol in the program, which link-time optimization
    # would otherwise remove.
    c++ obj/*.o "$lib" -o elkulator -Wl,-export_dynamic \
        -L"$brew/lib" -lallegro -lallegro_main -lallegro_font -lallegro_dialog \
        -lalut -framework OpenAL -framework CoreGraphics -lz
    exit
fi

if [ ! -f Makefile ]; then
    autoreconf -i
    ./configure CFLAGS="-O2 -fcommon -w"
fi
# The library isn't a dependency that automake knows about, so always relink.
rm -f src/elkulator elkulator
make ELECTRON_SIM="$sim" ELECTRON_LIB="$lib"
