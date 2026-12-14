#!/bin/bash
# FileBoxCAD 独立静态构建。发布的复编包直接使用已展开且包含修改的 deps。
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
output="${1:-$root/build}"
export MACOSX_DEPLOYMENT_TARGET=14.0
work="$(mktemp -d "${TMPDIR:-/tmp}/filebox-cad.XXXXXXXX")"
trap 'rm -rf "$work"' EXIT
deps="$root/deps"
if [[ ! -d "$deps" ]]; then
    deps="$work/deps"
    /usr/bin/python3 "$root/prepare.py" "$deps"
fi
src="$deps/occt-import-js/src"
(cd "$work" && /usr/bin/python3 "$root/build_kernel.py" "$deps/OCCT-7_9_1")
flags=(-Os -fvisibility=hidden -fvisibility-inlines-hidden -DOCCT_STATIC_BUILD -DOCCT_NO_PLUGINS
       -DNDEBUG -std=c++17 -isystem "$work/include")
libs=("$work/libFileBoxCAD.a" -framework CoreFoundation -Wl,-dead_strip,-dead_strip_dylibs,-x)
if [[ -n "${OCCT_TEST_SOURCE:-}" ]]; then
    xcrun clang++ "${flags[@]}" "$OCCT_TEST_SOURCE" "${libs[@]}" -o "$work/check-kernel"
    "$work/check-kernel"
    echo '原生 STEP 与 BREP 读取、曲面和拓扑测试通过'
fi
xcrun clang++ "${flags[@]}" -I "$src" \
    "$root"/{main,step-preview,step-mesh}.cpp \
    "$src"/{importer,importer-step,importer-brep,importer-utils,importer-xcaf}.cpp \
    "${libs[@]}" -o "$work/FileBoxCAD"
mkdir -p "$output"
cp "$root/studio-r187.bin" "$output/FileBoxCADStudio.bin"
mv "$work/FileBoxCAD" "$output/FileBoxCAD"
echo "已构建 $output/FileBoxCAD"
