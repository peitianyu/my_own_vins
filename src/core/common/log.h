#ifndef __COMMON_LOG_H__
#define __COMMON_LOG_H__

#include <iostream>
#include <fstream>
#include <iomanip>
#include <unistd.h>
#include <filesystem>
#include <chrono>
#include <mutex>

// backup_count: 轮转保留的历史文件数(.0 最老 … .<backup_count-1> 最新), 1 = 只留 .0
void set_file_path(const std::string& type, const std::string& file_path, uint max_file_size = 10 * 1024 * 1024, bool append = true, uint backup_count = 1);
void close_file(const std::string& type);
bool is_file_open(const std::string& type);
std::mutex& data_mutex();
std::string get_file_path(const std::string& type);
void set_file_size(const std::string& type, uint max_file_size);
bool get_file_filled(const std::string& type);
void set_file_filled(const std::string& type, bool filled);
uint64_t get_file_offset(const std::string& type);
void reset_file(const std::string& type);
std::ofstream& get_file_ofs(const std::string& type);

std::string get_curr_time_str();

template <typename... Args, typename O>
O &print_base(O &out, Args&&... args) {
    auto a = {(out << std::forward<Args>(args), 0)...};
    (void)a;
    return out;
}

#define FILE(type, ...) do {                                                                    \
    if(get_file_ofs(type).is_open()) print_base(get_file_ofs(type), __VA_ARGS__) << std::endl;  \
    else                             print_base(std::cout, __VA_ARGS__) << std::endl;           \
}while(0)

#define SLAM_BAG_DATA(...) do {                                             \
    std::lock_guard<std::mutex> lock(data_mutex());                         \
    FILE("bag_data", "[", get_curr_time_str(), "] ", __VA_ARGS__);          \
}while(0);
#define LOG_INFO(info, ...) FILE("log", "[", get_curr_time_str(), "] [", info, "] ", std::fixed, std::setprecision(3), __VA_ARGS__);
// 重定位轨迹并进 slam.log: 独立的 relocate.log 已删除(整图/点云 dump 由 bag.data 覆盖)
#define RELOCATE_LOG_INFO(info, ...) LOG_INFO(info, __VA_ARGS__);
#define LOG_FUNCTION_LINE() LOG_INFO(__FUNCTION__, " ", __LINE__);
#define KEY_FRAME_DATA(...) FILE("key_frame", std::fixed, std::setprecision(3), __VA_ARGS__);
#define GET_KEY_FRAME_OFFSET() get_file_offset("key_frame")
#define RESET_KEY_FRAME_FILE() reset_file("key_frame")

#define SAVE_STR_TO_FILE(file_path, str) do {       \
    std::ofstream file(file_path);                  \
    if (!file.is_open()) {                          \
        LOG_INFO("CANNOT OPEN FILE: ", file_path);  \
        return;                                     \
    }                                               \
    file << str;                                    \
    file.close();                                   \
} while (0)

#endif // __COMMON_LOG_H__