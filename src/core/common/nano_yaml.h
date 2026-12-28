#ifndef __NANO_YAML_H__
#define __NANO_YAML_H__

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace nano_yaml {

struct Node {
    std::string val;                                // 标量
    std::vector<std::unique_ptr<Node>> kids;        // 子节点
    std::vector<std::pair<std::string, std::size_t>> keys; // 映射 key→idx

    /* ---------- 映射接口 ---------- */
    Node* get(const std::string& k);
    const Node* get(const std::string& k) const;
    Node& operator[](const std::string& k);
    const Node& operator[](const std::string& k) const;

    /* ---------- 数组接口 ---------- */
    Node& push_back();              // 变成数组并返回新元素
    Node& operator[](std::size_t i);
    const Node& operator[](std::size_t i) const;
    std::size_t size() const;
    bool is_array() const;
    
    // 辅助方法：安全访问
    const std::string& val_or(const std::string& def = "") const { return !val.empty() ? val : def; }
};

using Doc = std::unordered_map<std::string, std::unique_ptr<Node>>;

/* ---------- 解析 ---------- */
Doc parse(const std::string& in);

/* ---------- 便捷查询 ---------- */
const Node* find(const Doc& doc, const std::string& path);
std::string get_str(const Doc& doc, const std::string& path,
                    const std::string& def = "");
int         get_int(const Doc& doc, const std::string& path, int def = 0);
double      get_dbl(const Doc& doc, const std::string& path, double def = 0.0);
bool        get_bool(const Doc& doc, const std::string& path, bool def = false);

/* ---------- 序列化 ---------- */
std::string to_string(const Doc& doc);

} // namespace nano_yaml
#endif