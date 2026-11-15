/**
 *  @file  config.h
 *  @brief 手写的 GPMP2 配置替身（替代上游 CMake configure_file 产物）
 *
 *  上游 gpmp2 的所有头文件都 #include <gpmp2/config.h>，它由 CMake 生成，
 *  只包含导出符号宏。我们把 GPMP2 当源码编进本项目，不需要 dllexport，
 *  所以把 GPMP2_EXPORT 定义成空即可。
 *
 *  注意：不要把这个目录和上游 src/extend/gpmp2 同时加进 include 路径，
 *  否则 <gpmp2/gp/GPutils.h> 会解析到两份不同的实现。
 **/

#pragma once

#ifndef GPMP2_EXPORT
#define GPMP2_EXPORT
#endif
