#include "file_utils.h"
#include "common/log.h"
#include <fcntl.h>
#include <unistd.h>
#include <cstdio>



namespace file {

bool SaveFile(const std::string& path, const std::string& content) {
    bool all_nul_nonempty = !content.empty() &&
                        (content.find_first_not_of('\0') == std::string::npos);
    if(all_nul_nonempty) {
        LOG_INFO("SAVEFILE: CONTENT IS ALL NULL, PATH: ", path, ", SIZE: ", content.size());
        return false;
    }
    std::filesystem::path dir_path = std::filesystem::path(path).parent_path();
    if (!std::filesystem::exists(dir_path)) {
        std::filesystem::create_directories(dir_path);
    }

    // 先写临时文件并 fsync, 再原子 rename:
    // 避免掉电/异常重启时产生"长度正确但内容全 0"的坏文件 (page cache 未落盘)
    std::string tmp_path = path + ".tmp";
    std::ofstream ofs(tmp_path, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!ofs) return false;
    ofs.write(content.data(), content.size());
    ofs.flush();
    ofs.close();
    if (!ofs.good()) {
        std::remove(tmp_path.c_str());
        return false;
    }

    int fd = open(tmp_path.c_str(), O_RDONLY);
    if (fd >= 0) {
        fsync(fd);
        close(fd);
    }

    if (std::rename(tmp_path.c_str(), path.c_str()) != 0) {
        std::remove(tmp_path.c_str());
        LOG_INFO("SAVE FILE PATH: ", path, " FAILED");
        return false;
    }
    LOG_INFO("SAVE FILE PATH: ", path, " SUCCESS");

    return true;
}

bool LoadFile(const std::string& path, std::string& content) {
    std::filesystem::path file_path = std::filesystem::path(path);
    if (!std::filesystem::exists(file_path)) {
        return false;
    }
    std::ifstream ifs(path, std::ios::in | std::ios::binary);
    if (!ifs) return false;
    ifs.seekg(0, std::ios::end);
    int file_size = ifs.tellg();
    ifs.seekg(0, std::ios::beg);
    content.resize(file_size);
    ifs.read(content.data(), file_size);
    ifs.close();
    return true;
}

bool DeleteFile(const std::string& path) {
    std::filesystem::path file_path = std::filesystem::path(path);
    if (!std::filesystem::exists(file_path)) {
        return false;
    }
    std::filesystem::remove(file_path);
    return true;
}

bool DeleteDir(const std::string& path) {
    std::filesystem::path dir_path = std::filesystem::path(path);
    if (!std::filesystem::exists(dir_path)) {
        return false;
    }
    std::filesystem::remove_all(dir_path);
    return true;
}

bool CreateDir(const std::string& path) {
    std::filesystem::path dir_path = std::filesystem::path(path);
    if (!std::filesystem::exists(dir_path)) {
        std::filesystem::create_directories(dir_path);
        return true;
    }
    return true;
}

bool GetFilesInDir(const std::string& path, std::vector<std::string>& files){
    std::filesystem::path dir_path = std::filesystem::path(path);
    if (!std::filesystem::exists(dir_path)) return false; 
       
    for (const auto& entry : std::filesystem::directory_iterator(dir_path)) {
        if (!entry.is_regular_file()) continue;
        
        files.push_back(entry.path().string());
    }
    return true;
}

bool GetDirsInDir(const std::string& path, std::vector<std::string>& dirs) {
    std::filesystem::path dir_path = std::filesystem::path(path);
    if (!std::filesystem::exists(dir_path)) return false; 
        
    for (const auto& entry : std::filesystem::directory_iterator(dir_path)) {
        if (!entry.is_directory()) continue;

        dirs.push_back(entry.path().string());
    }
    return true;
}

bool MakeTarGz(const std::string& src, const std::string& dst) {
    size_t last_slash = src.find_last_of('/');
    if (last_slash == std::string::npos) return false;

    std::string parent   = src.substr(0, last_slash);
    std::string basename = src.substr(last_slash + 1);

    std::string cmd = "tar -czf \"" + dst + "\" -C \"" + parent + "\" \"" + basename + "\"";

    return std::system(cmd.c_str()) == 0;
}

bool IsExist(const std::string& path) {
    return std::filesystem::exists(path);
}

} // namespace file

