#ifndef __VINS_LAB_TRACE_H__
#define __VINS_LAB_TRACE_H__

// 帧级 trace（CSV）：每帧一行，覆盖 DiagFrame + DiagDerived + 位姿/速度/偏置 + GT 误差。
//   - Session 每帧写一行（可选），用于回放（--replay）与 baseline 对照（--baseline）
//   - 头部以 # 开头，写数据集路径 / 版本 / 列定义

#include <fstream>
#include <string>
#include <vector>

#include "snapshot.h"

namespace vinslab {

class TraceWriter {
  public:
    bool open(const std::string &path, const std::string &seq_dir, const std::string &note);
    void close();
    bool isOpen() const { return m_ofs.is_open(); }
    void writeFrame(const FrameInfo &fi);
    void flush();

  private:
    std::ofstream m_ofs;
};

// 读 trace（回放/baseline）
struct TraceData {
    std::vector<FrameInfo> frames;
    std::string seq_dir;
    bool valid() const { return !frames.empty(); }
};

bool ReadTrace(const std::string &path, TraceData *out, std::string *err);

}  // namespace vinslab

#endif  // __VINS_LAB_TRACE_H__
