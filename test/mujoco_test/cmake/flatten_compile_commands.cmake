# =============================================================================
#  flatten_compile_commands.cmake
#
#  作用：把 compile_commands.json 里的 `@xxx.rsp` 响应文件展开成真实参数。
#
#  ── 为什么需要这一步 ──────────────────────────────────────────────────
#  MinGW Makefiles 生成器（CMake 4.x 下即使设了
#  CMAKE_CXX_USE_RESPONSE_FILE_FOR_INCLUDES=OFF 也无效）会把所有 include 路径
#  塞进响应文件，于是 compile_commands.json 里记的 command 长这样：
#
#      c++.exe @CMakeFiles/gp_prior_test.dir/includes_CXX.rsp -std=gnu++17 ...
#
#  而 **clangd 和 VS Code C/C++ 扩展都不解析 @rsp**，它们只认命令行上直接写的
#  -I / -isystem。结果 IDE 认为该文件一个 include 路径都没有，
#  F12（转到定义）对 <gpmp2/gp/...> 这类头文件就完全失效。
#
#  展开后 command 变成：
#      c++.exe -I"D:/.../gpmp2_port" -I"D:/.../robot" ... -std=gnu++17 ...
#
#  ── 实现方式 ──────────────────────────────────────────────────────────
#  刻意**不做 JSON 解析再序列化**：CMake 的 string(JSON ... SET) 在回写含大量
#  反斜杠（Windows 路径）的字符串时会把 JSON 弄坏。
#  这里改成纯文本替换：先枚举 build/CMakeFiles/**.rsp，把每个 rsp 的内容按 JSON
#  规则转义，再在原始 JSON 文本里把 "@<相对路径>" 整体替换掉。
#
#  ── 调用方式 ──────────────────────────────────────────────────────────
#      cmake -DBUILD_DIR=<build> -DINPUT=<in.json> -DOUTPUT=<out.json>
#            -P flatten_compile_commands.cmake
# =============================================================================

foreach(v INPUT OUTPUT BUILD_DIR)
    if(NOT DEFINED ${v})
        message(FATAL_ERROR "需要 -D${v}=<path>")
    endif()
endforeach()

if(NOT EXISTS "${INPUT}")
    message(WARNING "找不到 ${INPUT}，跳过展开")
    return()
endif()

file(READ "${INPUT}" raw)

# 收集所有响应文件
file(GLOB_RECURSE rsp_files "${BUILD_DIR}/CMakeFiles/*.rsp")

set(n_expanded 0)
foreach(rsp_path ${rsp_files})
    # compile_commands.json 里引用的是相对 build 目录的路径（正斜杠）
    file(RELATIVE_PATH rel "${BUILD_DIR}" "${rsp_path}")
    string(REPLACE "\\" "/" rel "${rel}")

    # 没被引用就跳过，省点时间
    string(FIND "${raw}" "@${rel}" hit)
    if(hit EQUAL -1)
        continue()
    endif()

    file(READ "${rsp_path}" rsp_content)
    # 压成一行
    string(REPLACE "\r\n" " " rsp_content "${rsp_content}")
    string(REPLACE "\n" " " rsp_content "${rsp_content}")
    string(REPLACE "\r" " " rsp_content "${rsp_content}")
    string(STRIP "${rsp_content}" rsp_content)

    # 按 JSON 字符串规则转义：先 \ -> \\，再 " -> \"
    string(REPLACE "\\" "\\\\" esc "${rsp_content}")
    string(REPLACE "\"" "\\\"" esc "${esc}")

    string(REPLACE "@${rel}" "${esc}" raw "${raw}")
    math(EXPR n_expanded "${n_expanded} + 1")
endforeach()

file(WRITE "${OUTPUT}" "${raw}")
message(STATUS "flatten_compile_commands: 展开 ${n_expanded} 个响应文件 -> ${OUTPUT}")
