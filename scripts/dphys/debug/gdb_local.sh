#!/usr/bin/env sh
# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
# Run a user-local gdb unpacked from the distribution's .deb files (no root,
# nothing installed system-wide):
#   cd ~/dphys/gdb && apt-get download gdb libbabeltrace1 libipt2 \
#     libsource-highlight4t64 libboost-regex1.83.0 && for d in *.deb; do dpkg -x $d root; done
# Point NM_DPHYS_GDB at this script.
d="${NM_DPHYS_GDB_ROOT:-$HOME/dphys/gdb/root}"
LD_PRELOAD= LD_LIBRARY_PATH="$d/usr/lib/x86_64-linux-gnu" exec "$d/usr/bin/gdb" --data-directory="$d/usr/share/gdb" "$@"
