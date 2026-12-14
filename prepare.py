"""按锁定版本展开 FileBoxCAD 所用的库源码，供编译和离线重新链接。"""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
from tempfile import TemporaryDirectory

sys.dont_write_bytecode = True
from build_kernel import PACKAGES

HERE = Path(__file__).resolve().parent
IMPORT_REV = "c2148e54b456b571238d35cac037d304053d64b2"
NOTICE = b"// Modified by FileBoxCAD, 2026-12-12 to 2026-12-14. See FILEBOXCAD-NOTICES.txt and the accompanying patches.\n"
HEADERS = {".h", ".hxx", ".lxx", ".gxx", ".pxx", ".inc"}


def extract(target, variable, url, digest, include):
    with TemporaryDirectory() as tmp:
        source = os.environ.get(variable)
        archive = Path(source) if source else Path(tmp) / "archive.tar.gz"
        if not source:
            subprocess.run(["curl", "-fsSL", "--retry", "2", "--max-time", "240", url, "-o", archive], check=True)
        if hashlib.sha256(archive.read_bytes()).hexdigest() != digest:
            raise SystemExit(f"{variable} 归档校验失败")
        with tarfile.open(archive, "r:gz") as bundle:
            for entry in bundle:
                path = Path(*Path(entry.name).parts[1:])
                if not entry.isfile() or ".." in path.parts or not include(path):
                    continue
                out = target / path
                out.parent.mkdir(parents=True, exist_ok=True)
                with bundle.extractfile(entry) as src, out.open("wb") as dst:
                    shutil.copyfileobj(src, dst)


def occt_source(path):
    if str(path) in ("LICENSE_LGPL_21.txt", "OCCT_LGPL_EXCEPTION.txt", "adm/templates/Standard_Version.hxx.in"):
        return True
    return (len(path.parts) == 3 and path.parts[0] == "src" and
            (path.suffix in HEADERS or (path.parts[1] in PACKAGES and path.suffix in {".cpp", ".cxx", ".c"})))


def patch(root, names):
    changed = set()
    for name in names:
        data = (HERE / (name + ".patch")).read_bytes()
        subprocess.run(["patch", "-s", "-f", "-p1"], input=data, cwd=root, check=True)
        for line in data.splitlines():
            if line.startswith(b"+++ b/"):
                changed.add(root / line.split()[1][2:].decode())
    for path in changed:
        data = path.read_bytes()
        # 保留源文件的字节顺序标记及原版权声明。
        bom = b"\xef\xbb\xbf" if data.startswith(b"\xef\xbb\xbf") else b""
        path.write_bytes(bom + NOTICE + data[len(bom):])


def prepare(out):
    out.mkdir()
    occt = out / "OCCT-7_9_1"
    importer = out / "occt-import-js"
    extract(out, "OCCT_IMPORT_ARCHIVE", "https://codeload.github.com/kovacsv/occt-import-js/tar.gz/" + IMPORT_REV,
            "2bd3799b2ac56cbf3f0df6300a51c8890e137bd001462702b356f621e33ff192",
            lambda p: str(p) == "LICENSE.md" or p.parts[:2] == ("occt-import-js", "src"))
    (out / "LICENSE.md").rename(importer / "LICENSE.md")
    extract(occt, "OCCT_SOURCE_ARCHIVE", "https://codeload.github.com/Open-Cascade-SAS/OCCT/tar.gz/refs/tags/V7_9_1",
            "de442298cd8860f5580b01007f67f0ecd0b8900cfa4da467fa3c823c2d1a45df", occt_source)
    patch(importer / "src", ["importer", "large-importer"])
    patch(occt, ["import-only", "large-step", "naming", "brep-read", "step-read", "repair", "surface", "mesh-storage"])
    additions = {
        "GeomTools": ["brep-buffer"],
        "StepFile": ["step-tokens", "step-storage", "step-coordinates", "step-links"],
        "StepData": ["step-text"],
        "BSplSLib": ["step-coefficients"],
        "Extrema": ["step-projection"],
        "BRepMesh": ["step-normals", "step-circles"],
        "Intf": ["step-intersections"],
        "STEPControl": ["step-batch", "step-preview"],
    }
    for package, names in additions.items():
        for name in names:
            header = HERE / (name + ".hxx")
            (occt / "src" / package / header.name).write_bytes(NOTICE + header.read_bytes())


if __name__ == "__main__":
    prepare(Path(sys.argv[1]).resolve())
