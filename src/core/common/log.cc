#include "log.h"
#include <system_error>
#include <unordered_map>


struct FileInfo{
    bool filled;
    std::string file_path;
    std::ofstream ofs;
    uint max_file_size;
    uint backup_count;   // 轮转保留的历史文件个数: .0(最老) ... .<backup_count-1>(最新)
    uint rotate_index;   // 已生成的历史文件序号计数; 到 backup_count 表示已经写满
};
std::unordered_map<std::string, FileInfo> g_file_infos;

static std::mutex g_data_mutex;
std::mutex& data_mutex() { return g_data_mutex; }

// 满 max_file_size 就轮转, 保留 backup_count 个历史文件(.0 最老 … .<n-1> 最新):
//   - 还没写满: 当前文件依次存成 .0, .1, .2 …
//   - 写满之后: 丢掉最老的 .0, 其余逐个前移(.1→.0, .2→.1 …), 当前文件存到 .<n-1>
template<typename Stream>
Stream& manage_file_size(Stream& stream, const std::string& type) {
    FileInfo &info = g_file_infos[type];
    if (stream.tellp() > info.max_file_size) {
        stream.close();
        std::error_code ec;
        const uint n = info.backup_count;
        if (n == 0) {
            stream.open(info.file_path, std::ios::trunc);
        } else if (info.rotate_index < n) {
            const std::string dst = info.file_path + "." + std::to_string(info.rotate_index);
            std::filesystem::remove(dst, ec);
            std::filesystem::rename(info.file_path, dst, ec);
            ++info.rotate_index;
            stream.open(info.file_path);
        } else {
            std::filesystem::remove(info.file_path + ".0", ec);
            for (uint i = 0; i + 1 < n; ++i) {
                const std::string from = info.file_path + "." + std::to_string(i + 1);
                const std::string to   = info.file_path + "." + std::to_string(i);
                if (std::filesystem::exists(from)) std::filesystem::rename(from, to, ec);
            }
            std::filesystem::rename(info.file_path, info.file_path + "." + std::to_string(n - 1), ec);
            stream.open(info.file_path);
        }
        info.filled = true;
    }
    return stream;
}

void set_file_path(const std::string& type, const std::string& file_path, uint max_file_size,
                   bool append, uint backup_count) {
    auto it = g_file_infos.find(type);
    if (it != g_file_infos.end()) {
        if (it->second.ofs.is_open()) it->second.ofs.close();
        it->second.ofs.clear();
    }
    FileInfo &info = g_file_infos[type];
    info.filled = false;
    info.max_file_size = max_file_size;
    info.backup_count = backup_count;
    info.file_path = file_path;
    info.ofs.open(file_path, (append) ? std::ios::app : std::ios::trunc);
    if (!info.ofs.is_open()) std::cout << "open file failed: " << file_path << std::endl;
}

void close_file(const std::string& type) {
    auto it = g_file_infos.find(type);
    if (it == g_file_infos.end()) return;
    if (it->second.ofs.is_open()) it->second.ofs.close();
    g_file_infos.erase(it);
}

bool is_file_open(const std::string& type) {
    auto it = g_file_infos.find(type);
    return it != g_file_infos.end() && it->second.ofs.is_open();
}

void set_file_size(const std::string& type, uint max_file_size) {
    if(g_file_infos.find(type) == g_file_infos.end()) return;
    g_file_infos[type].max_file_size = max_file_size;
}

std::string get_file_path(const std::string& type) {
    auto it = g_file_infos.find(type);
    if(it == g_file_infos.end()) return std::string();
    return it->second.file_path;
}

bool get_file_filled(const std::string& type) {
    if(g_file_infos.find(type) == g_file_infos.end()) return false;
    return g_file_infos[type].filled;
}

void set_file_filled(const std::string& type, bool filled) {
    if(g_file_infos.find(type) == g_file_infos.end()) return;
    g_file_infos[type].filled = filled;
}

void reset_file(const std::string& type) {
    auto it = g_file_infos.find(type);
    if (it == g_file_infos.end()) return;
    if (it->second.ofs.is_open()) it->second.ofs.close();
    // 连带删除轮转产生的所有历史文件, 否则 .N 里仍是上一轮的数据
    std::error_code ec;
    for (uint i = 0; i < it->second.backup_count; ++i) {
        const std::string backup = it->second.file_path + "." + std::to_string(i);
        ec.clear();
        std::filesystem::remove(backup, ec);
        if (ec) std::cout << "remove file failed: " << backup << ": " << ec.message() << std::endl;
    }
    it->second.ofs.open(it->second.file_path, std::ios::trunc);
    it->second.filled = false;
    if (!it->second.ofs.is_open()) std::cout << "open file failed: " << it->second.file_path << std::endl;
}

uint64_t get_file_offset(const std::string& type) {
    auto it = g_file_infos.find(type);
    if(it == g_file_infos.end() || !it->second.ofs.is_open()) return 0;
    // 偏移是"当前文件内"的: manage_file_size 轮转(rename 到 .0)后归零
    const std::streampos pos = it->second.ofs.tellp();
    return (pos < 0) ? 0 : static_cast<uint64_t>(pos);
}

std::ofstream& get_file_ofs(const std::string& type) {
    return manage_file_size(g_file_infos[type].ofs, type);
}

std::string get_curr_time_str() {
    auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);
    auto now_tm = *std::localtime(&now_time_t);
    auto now_us = std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()) % 1000000;
    std::ostringstream oss;
    oss << std::put_time(&now_tm, "%Y-%m-%d %H-%M-%S") << ":" << std::setw(6) << std::setfill('0') << now_us.count();
    return oss.str();
}