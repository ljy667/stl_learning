#!/bin/bash
# GDB 包装脚本：自动加载 Eigen pretty-printer
exec "D:/2026/robotcontrolAlgorithm/cpp_tools/mingw64/bin/gdb.exe" --init-command="D:/2026/robotcontrolAlgorithm/stl_learning/.vscode/eigen_printers.gdb" "$@"
