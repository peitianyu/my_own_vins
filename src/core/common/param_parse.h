#ifndef __PARAM_YAML_PARSE_H__
#define __PARAM_YAML_PARSE_H__

#include <memory>
#include "common/nano_yaml.h"
#include "file_utils.h"
#include<algorithm>
#include<sstream>
#include<sys/stat.h>

class ParamYamlSingleton
{
public:
    static ParamYamlSingleton &GetInstance()
    {
        static ParamYamlSingleton instance;
        return instance;
    }

    ParamYamlSingleton(const ParamYamlSingleton &) = delete;
    ParamYamlSingleton &operator=(const ParamYamlSingleton &) = delete;

    void SetParamFile(const std::string& file) {
        std::string str;
        file::LoadFile(file, str);
        m_filename = file;
        yaml_parse_ = std::make_unique<nano_yaml::Doc>(nano_yaml::parse(str));
    }

    bool UpdateParam() {
        static time_t last_modified = 0;
        struct stat file_status;
        if (stat(m_filename.c_str(), &file_status) == -1) {
            return false;
        }
        if (file_status.st_mtime == last_modified) return false;
        last_modified = file_status.st_mtime;

        std::string str;
        file::LoadFile(m_filename, str);
        yaml_parse_ = std::make_unique<nano_yaml::Doc>(nano_yaml::parse(str));
        return true;
    }

    nano_yaml::Doc* GetIniParse() { return yaml_parse_.get(); }
private:
    std::unique_ptr<nano_yaml::Doc> yaml_parse_;
    std::string m_filename;

    ParamYamlSingleton() = default;
    ~ParamYamlSingleton() = default;
};

template<typename DataType>
void GET_PARAM(const std::string& section, const DataType& def, DataType& value)
{
    auto v = nano_yaml::get_str(*ParamYamlSingleton::GetInstance().GetIniParse(), section);
    std::istringstream iss(v);
    if((iss >> value).fail()) value = def;
}

template<typename DataType>
void GET_VECTOR_PARAM(const std::string& section, const std::vector<DataType>& def, std::vector<DataType>& value) {
    value.clear();
    auto str = nano_yaml::get_str(*ParamYamlSingleton::GetInstance().GetIniParse(), section);
    str.erase(std::remove(str.begin(), str.end(), '['), str.end());
    str.erase(std::remove(str.begin(), str.end(), ']'), str.end());
    std::istringstream iss(str);
    std::string val;
    while (std::getline(iss, val, ',')) {
        std::istringstream iss(val);
        DataType data;
        if((iss >> data).fail()) {value = def; break;}
        value.push_back(data);
    } 
}
#endif // __PARAM_YAML_PARSE_H__