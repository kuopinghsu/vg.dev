#!/bin/sh
# cts_setup.sh – get the Khronos conformance tests into sw/OpenVG-CTS, in the revision this project links to.
#
# "git submodule update --init" does it as well, but fetches more than 1 GB.  This leaves out what is not
# needed here: the zip packages (840 MB) and the tests for OpenVG 1.0 and OpenVG Lite.
set -eu
cd "$(dirname "$0")/../.."
d=sw/OpenVG-CTS
if [ -e $d/1.1_CTS/generation/source/driver.c ]; then
  echo "$d is there already: $(git -C $d log -1 --format='%h, %ad' --date=short)"
  exit 0
fi
url=$(git config -f .gitmodules submodule.$d.url)
rev=$(git rev-parse ":$d")
echo "getting $url, revision $rev, folder 1.1_CTS (about 30 MB, 450 MB on the disk)"
[ -e $d/.git ] || { git init -q $d; git -C $d remote add origin "$url"; }
git -C $d sparse-checkout set 1.1_CTS/generation 1.1_CTS/report 1.1_CTS/data
git -C $d fetch -q --depth 1 --filter=blob:none origin "$rev"
git -C $d checkout -q --detach "$rev"
git submodule -q init $d
git submodule -q absorbgitdirs $d
echo "$d is ready"
