#ifndef __FILE_UTILS_H__
#define __FILE_UTILS_H__

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace file {

bool SaveFile(const std::string& path, const std::string& content);

bool LoadFile(const std::string& path, std::string& content);

bool DeleteFile(const std::string& path);

bool DeleteDir(const std::string& path);

bool CreateDir(const std::string& path);

bool GetFilesInDir(const std::string& path, std::vector<std::string>& files);

bool GetDirsInDir(const std::string& path, std::vector<std::string>& dirs);

bool MakeTarGz(const std::string& src, const std::string& dst);

bool IsExist(const std::string& path);

} // namespace file

#endif // __FILE_UTILS_H__