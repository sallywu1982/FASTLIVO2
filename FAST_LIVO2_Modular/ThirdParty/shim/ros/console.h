// 垫片: 替代 ROS1 日志宏 —— printf 实现
#pragma once
#include <cstdio>
#include <cassert>
#define ROS_DEBUG(...) do { fprintf(stderr, "[debug] " __VA_ARGS__); fprintf(stderr, "\n"); } while(0)
#define ROS_INFO(...)  do { fprintf(stderr, "[info ] " __VA_ARGS__); fprintf(stderr, "\n"); } while(0)
#define ROS_WARN(...)  do { fprintf(stderr, "[warn ] " __VA_ARGS__); fprintf(stderr, "\n"); } while(0)
#define ROS_ERROR(...) do { fprintf(stderr, "[error] " __VA_ARGS__); fprintf(stderr, "\n"); } while(0)
#define ROS_ASSERT(cond) assert(cond)
// 流式日志宏(拼 << 链)
#include <iostream>
#define ROS_DEBUG_STREAM(args) do { std::cerr << "[debug] " << args << "\n"; } while(0)
#define ROS_INFO_STREAM(args)  do { std::cerr << "[info ] " << args << "\n"; } while(0)
#define ROS_WARN_STREAM(args)  do { std::cerr << "[warn ] " << args << "\n"; } while(0)
#define ROS_ERROR_STREAM(args) do { std::cerr << "[error] " << args << "\n"; } while(0)
#define ROS_FATAL(args)        ROS_ERROR(args)
#define ROS_FATAL_STREAM(args) ROS_ERROR_STREAM(args)
