#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
temp=$(mktemp -d)
trap 'rm -rf "$temp"' EXIT
cxx=${CXX:-g++}
"$cxx" -std=c++20 -Iinclude tests/routes.cpp -o "$temp/routes"
"$temp/routes"
"$cxx" -std=c++20 -Itests/mocks -Isrc -Iinclude tests/screen.cpp -o "$temp/screen"
"$temp/screen"
"$temp/routes" dump > "$temp/frames.tsv"
node tests/browser.cjs "$temp"
cp include/brain_view.hpp include/routes.hpp "$temp/"
"$cxx" -std=c++20 -I"$temp" -Iinclude tests/routes.cpp -o "$temp/edited"
"$temp/edited" edit
