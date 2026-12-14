# FileBoxCAD

FileBoxCAD 是 macOS 上独立运行的 STEP 和 BREP 预览解析器。它从标准输入读取单个模型，向标准输出写入 FBM2 网格。程序静态链接修改过的 Open CASCADE Technology 7.9.1 和 occt-import-js 0.0.23。显示、交互和 WebKit 查看器在主应用中。

## 构建和重新链接

需要 Apple Silicon Mac、macOS 14 或更高版本及 Xcode 命令行工具。OCCT 和导入器静态链接，旧版 STEP 字符串使用系统 CoreFoundation 转码。安装包与对应的离线源码包放在[同一版本的发布页](https://github.com/walnut-a/FileBox-Public/releases)。下载对应的 `FileBoxCAD_*_source.tar.gz`，解压后进入 `FileBoxCAD` 目录执行下列命令。

```sh
./build-static.sh ./build
otool -L ./build/FileBoxCAD
./build/FileBoxCAD step < model.step > model.fbm2
./build/FileBoxCAD brep < model.brep > model-brep.fbm2
```

复编包的 `deps` 已包含本版实际使用的库源码和修改。可以直接编辑 `deps/OCCT-7_9_1` 和 `deps/occt-import-js`，重新执行同一命令会重新编译和静态链接，不会下载文件或重置修改。新生成的程序可以单独运行。替换已签名应用内部的程序会使原签名失效，请在独立目录验证修改。

从 Git 仓库构建时，若没有 `deps`，构建脚本会在临时目录下载并核对固定的上游归档，应用补丁后编译。也可以先运行 `/usr/bin/python3 prepare.py deps`，保留可修改的库源码。可用 `OCCT_IMPORT_ARCHIVE` 和 `OCCT_SOURCE_ARCHIVE` 指定已下载的原始归档。用 `OCCT_JOBS` 设置编译并发数，默认 6。光照数据 `studio-r187.bin` 随程序输出为 `FileBoxCADStudio.bin`，用于应用显示。

## 许可

本组件及其库修改按 [GNU LGPL 2.1](LICENSE) 发布。保留 [OCCT 例外](OCCT_LGPL_EXCEPTION.txt) 和各文件的上游声明。依赖版本、著作权、变更范围和日期见 [FILEBOXCAD-NOTICES.txt](FILEBOXCAD-NOTICES.txt)。本项目只包含独立的解析组件。文件名、颜色和曲面三角划分以预览为目的，精确测量请核对原始 CAD 几何。

## Rebuilding offline

Download the matching FileBoxCAD source archive from the [FileBox release](https://github.com/walnut-a/FileBox-Public/releases). On Apple Silicon macOS 14 or later with Xcode Command Line Tools, run `./build-static.sh ./build` in the extracted folder. The archive contains the modified sources in `deps`. Edit them and rerun the command to recompile and relink the executable without network access. The example commands above read a model from standard input. For licensing, copyright and modification notices see [FILEBOXCAD-NOTICES.txt](FILEBOXCAD-NOTICES.txt) and [LICENSE](LICENSE).
