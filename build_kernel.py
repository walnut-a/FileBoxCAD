"""用已校验的 OCCT 源码构建原生或 Web 预览所需的静态库。"""
import concurrent.futures
import os
from pathlib import Path
import shlex
import subprocess
import sys

# 依据 7.9.1 的 arm64 链接映射按包选择源码。保留 XCAF 名称、颜色及物理单位。
PACKAGES = """
STEPCAFControl StepAP214 RWStepAP214 StepAP203 RWStepAP203 STEPConstruct STEPEdit GeomToStep StepToGeom
StepToTopoDS TopoDSToStep STEPControl STEPSelections RWStepAP242 StepAP242 StepElement StepFEA
RWStepElement RWStepFEA StepVisual RWStepVisual StepDimTol RWStepDimTol StepKinematics RWStepKinematics
StepBasic RWStepBasic StepRepr RWStepRepr StepGeom RWStepGeom StepShape RWStepShape StepSelect StepData
StepFile RWHeaderSection APIHeaderSection HeaderSection DESTEP
Interface Transfer IFGraph IFSelect TransferBRep XSControl XSAlgo MoniTool
XCAFDimTolObjects XCAFNoteObjects XCAFDoc XCAFPrs XCAFView
TDataXtd TNaming
TDF TDataStd TDocStd
CDM PCDM CDF UTL LDOM
IMeshData IMeshTools BRepMeshData BRepMesh
ShapeBuild ShapeExtend ShapeConstruct ShapeCustom ShapeAnalysis ShapeFix ShapeUpgrade ShapeAlgo
ShapeProcess
GeomInt IntImp IntCurveSurface IntSurf IntPatch Geom2dInt IntImpParGen IntRes2d IntCurve TopTrans Intf
ApproxInt GeomAPI Geom2dAPI
IntCurvesFace BRepCheck BRepBndLib BRepExtrema BRepClass BRepClass3d BRepLib BRepGProp BRepTopAdaptor
BRepBuilderAPI
TopoDS TopExp TopTools BRep BRepAdaptor BRepTools
ProjLib GeomProjLib GCPnts CPnts Approx AppParCurves FEmTool AppCont Extrema IntAna IntAna2d GeomConvert
AdvApp2Var GeomLib Geom2dConvert Hermit BndLib AppDef GeomTools GCE2d gce
Geom2d Adaptor2d Geom2dLProp Geom2dAdaptor Geom2dEvaluator
Geom GeomAdaptor AdvApprox GeomLProp Adaptor3d LProp3d TopAbs GeomEvaluator GProp
math ElCLib ElSLib BSplCLib BSplSLib PLib Poly CSLib Convert Bnd gp TopLoc
FSD OSD Plugin Quantity Resource Standard Storage TColStd TCollection UnitsMethods NCollection Message
IntTools
Graphic3d Image
""".split()

# 实测首开耗时集中在导入、曲面和网格计算。原生版只对这几组包优先优化速度。
NATIVE_HOT_PACKAGES = set("""
StepFile StepData Interface STEPControl StepToGeom StepToTopoDS XSControl XSAlgo Transfer TransferBRep
ShapeAnalysis ShapeBuild ShapeExtend ShapeProcess ShapeAlgo
IMeshData IMeshTools BRepMeshData BRepMesh Poly
BRep BRepLib BRepAdaptor BRepTools BRepBuilderAPI TopoDS TopExp TopTools TopLoc
Geom Geom2d GeomAdaptor Geom2dAdaptor ElCLib ElSLib BSplCLib BSplSLib GCPnts Bnd
TCollection NCollection gp Standard TColStd
""".split())

# 点与轮廓的位置判定、等参线投影、相交检查与 BREP 数值读取。只优化这些热点，避免放大整个几何库。
NATIVE_HOT_SOURCES = set("""
CSLib_Class2d Intf_InterferencePolygon2d GeomTools
Extrema_ExtPC_0 Extrema_EPCOfExtPC_0 Extrema_PCFOfEPCOfExtPC_0 Extrema_LocEPCOfLocateExtPC_0
math_FunctionRoots math_FunctionRoot
Geom2dInt_ThePolygon2dOfTheIntPCurvePCurveOfGInter_0 Geom2dInt_TheIntPCurvePCurveOfGInter_0 Geom2dInt_GInter_0
""".split())

# 只对 STEP 读取、拓扑遍历、样条求值与投影中彼此频繁调用的源文件做跨文件优化。
# 保留其余包的体积优化，也不改变 WebAssembly 的编译选项。
NATIVE_LTO_SOURCES = set("""
lex.step step.tab StepFile_Read StepFile_ReadData StepData_StepReaderData StepData_StepReaderTool
Interface_ParamSet Interface_ParamList Interface_FileReaderData Interface_FileParameter Interface_FileReaderTool
TCollection_AsciiString NCollection_IncAllocator Interface_Graph Interface_EntityIterator
Interface_InterfaceModel Interface_CheckTool Standard Standard_Real
TopLoc_Location TopLoc_SListOfItemLocation TopLoc_ItemLocation TopLoc_Datum3D TopoDS_Iterator
BSplSLib BSplSLib_Cache PLib BSplCLib BSplCLib_Cache GeomAdaptor_Surface GeomAdaptor_Curve
Geom_BSplineSurface Geom_BSplineCurve Geom2dAdaptor_Curve Geom2d_BSplineCurve
Extrema_GenExtPS Extrema_FuncPSNorm Extrema_ExtPS math_FunctionSetRoot math_Gauss math_Matrix
math_BrentMinimum
""".split())

FLAGS = ['-DNDEBUG', '-DOCCT_STATIC_BUILD', '-DOCCT_NO_PLUGINS',
         '-fvisibility=hidden', '-fvisibility-inlines-hidden', '-w', '-Iinclude']


def headers(root):
    include = Path('include')
    include.mkdir()
    for folder in (root / 'src').iterdir():
        if not folder.is_dir():
            continue
        for path in folder.iterdir():
            if path.suffix in ('.h', '.hxx', '.lxx', '.gxx', '.pxx', '.inc'):
                target = include / path.name
                target.symlink_to(path)
    # OCCT 7.6.1 已随源码提供版本头文件。
    if (include / 'Standard_Version.hxx').is_file():
        return
    template = (root / 'adm/templates/Standard_Version.hxx.in').read_text()
    for key, value in [('MAJOR', '7'), ('MINOR', '9'), ('MAINTENANCE', '1')]:
        template = template.replace(f'@OCC_VERSION_{key}@', value)
    (include / 'Standard_Version.hxx').write_text(template.replace('@SET_OCC_VERSION_DEVELOPMENT@', ''))


def sources(root, packages, wasm):
    # 只合并没有同名文件内符号的 STEP 实体读写器。
    separate = {'StepData', 'StepFile', 'StepToGeom', 'StepToTopoDS', 'StepElement', 'StepFEA', 'RWStepGeom', 'StepSelect'}
    if wasm:
        separate.add('StepVisual')  # 7.6.1 中两个实体文件定义了同名静态变量
    for package in packages:
        folder = root / 'src' / package
        paths = sorted(file for file in folder.iterdir() if file.suffix in ('.cxx', '.cpp', '.c'))
        if package.startswith(('RWStep', 'Step')) and package not in separate:
            for offset in range(0, len(paths), 32):
                group = Path(f'objects/{package}_{offset}.cpp')
                group.write_text(''.join(f'#include "{path}"\n' for path in paths[offset:offset + 32]))
                yield package, group
        else:
            for path in paths:
                yield package, path


def main():
    root = Path(sys.argv[1]).resolve()
    wasm = sys.argv[2:] == ['--wasm']
    packages = PACKAGES.copy()
    flags = FLAGS
    env = os.environ.copy()
    if wasm:
        # 沿用 Web 版 7.6.1 的 STEP 布局，并保留 IGES 导入。
        packages.remove('DESTEP')
        packages.extend((root / 'src/TKIGES/PACKAGES').read_text().split())
        packages.extend('BRepPrimAPI BRepSweep Sweep BRepFill BRepLProp GeomFill Units UnitsAPI Geom2dHatch HatchGen IGESCAFControl'.split())
        llvm = Path(subprocess.check_output(['em-config', 'LLVM_ROOT'], text=True).strip())
        compiler = str(llvm / 'clang++')
        # 只查询一次交叉编译选项，避免每个单元都启动 em++ 的 Python 驱动。
        cflags = subprocess.check_output(['em++', '--cflags', '-fwasm-exceptions'], text=True)
        # OCCT 断言保留 __FILE__。固定路径，避免打入构建机用户名和随机临时目录。
        flags = shlex.split(cflags) + [f'-ffile-prefix-map={root}=OCCT'] + flags
    else:
        flags = ['-DFILEBOX_CAD_IMPORT_ONLY', *flags]
        compiler = subprocess.check_output(['xcrun', '--find', 'clang++'], text=True).strip()
        env.setdefault('SDKROOT', subprocess.check_output(['xcrun', '--show-sdk-path'], text=True).strip())
    Path('objects').mkdir()
    headers(root)
    files = list(sources(root, packages, wasm))
    print(f'编译 {len(packages)} 个 OCCT 包，共 {len(files)} 个编译单元', flush=True)
    pch = Path('core.hxx')
    pch.write_text('#include <Standard.hxx>\n#include <Standard_Type.hxx>\n#include <NCollection_List.hxx>\n#include <gp_Trsf.hxx>\n')
    # 预编译头与使用它的编译单元保持相同优化选项。
    for opt in (['-Oz'] if wasm else ['-Oz', '-O2']):
        subprocess.run([compiler, *flags, opt, '-std=c++17', '-x', 'c++-header', str(pch),
                        '-o', f'core{opt}.pch'], env=env, check=True)

    def build(item):
        package, file = item
        lto = not wasm and file.stem in NATIVE_LTO_SOURCES
        speed = package in NATIVE_HOT_PACKAGES or lto or file.stem in NATIVE_HOT_SOURCES
        opt = '-O2' if not wasm and speed else '-Oz'
        obj = Path('objects', file.name + '.o')
        lang = ['-x', 'c'] if file.suffix == '.c' else ['-std=c++17', '-include-pch', f'core{opt}.pch']
        if lto:
            lang.append('-flto')
        subprocess.run([compiler, *flags, opt, *lang, '-c', str(file), '-o', str(obj)], env=env, check=True)
        return obj

    jobs = int(os.getenv('OCCT_JOBS', '6'))
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        objects = []
        for i, obj in enumerate(pool.map(build, files), 1):
            if i % 200 == 0:
                print(f'{i}/{len(files)}', flush=True)
            objects.append(obj)
    Path('objects.txt').write_text(''.join(f'{p}\n' for p in objects))
    if wasm:
        subprocess.run([str(llvm / 'llvm-ar'), 'rcs', 'libFileBoxCAD.a', '@objects.txt'], check=True)
        return
    subprocess.run(['xcrun', 'libtool', '-static', '-no_warning_for_no_symbols', '-filelist', 'objects.txt',
                    '-o', 'libFileBoxCAD.a'], check=True)


if __name__ == '__main__':
    main()
