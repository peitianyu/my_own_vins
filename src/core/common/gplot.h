#ifndef  __COMMON_GPLOT_H__
#define  __COMMON_GPLOT_H__

#include <iostream>
#include <sstream>
#include <string_view>
#include <fstream>
#include <vector>
#include <tuple>
#include <memory>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cmath>
#include <sys/stat.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

namespace gplot {

/* ---------- 0. 图形环境探测 ----------
 * WSL / 无 X server 时 DISPLAY 常常仍被设成一个连不上的值（如 localhost:0），
 * 此时 gnuplot 的默认终端 qt 会在启动时打印
 *     qt.qpa.xcb: could not connect to display localhost:0
 * 并直接 abort —— popen 出来的子进程一死，父进程后续往管道里写的东西就全没了。
 * 所以这里先真连一次，连不上就改用 pngcairo 把图渲染到文件。 */
inline bool DisplayAvailable() {
    static const bool alive = [] {
        const char* d = std::getenv("DISPLAY");
        if(!d || !*d) return false;
        std::string s(d);
        auto colon = s.rfind(':');
        if(colon == std::string::npos) return false;
        std::string host = s.substr(0, colon);      // 形如 [host]:N[.S]
        std::string num  = s.substr(colon + 1);
        if(auto dot = num.find('.'); dot != std::string::npos) num = num.substr(0, dot);
        if(num.empty()) return false;

        if(host.empty() || host == "unix") {        // unix socket: /tmp/.X11-unix/X<N>
            struct stat st;
            return ::stat(("/tmp/.X11-unix/X" + num).c_str(), &st) == 0;
        }
        const std::string ip = (host == "localhost") ? "127.0.0.1" : host;
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if(fd < 0) return false;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port   = htons(static_cast<uint16_t>(6000 + ::atoi(num.c_str())));
        bool ok = ::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) == 1
               && ::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
        ::close(fd);
        return ok;
    }();
    return alive;
}

/* 无图形环境时的图片落盘目录（可用环境变量 GPLOT_OUT_DIR 覆盖） */
inline std::string OutputDir() {
    const char* dir = std::getenv("GPLOT_OUT_DIR");
    std::string d = (dir && *dir) ? dir : "/tmp/gplot";
    ::mkdir(d.c_str(), 0755);     // 已存在(EEXIST)无所谓
    return d;
}

/* ---------- 1. 底层管道 ---------- */
struct GnuPipe {
    void open() {
        if(fp) return;
        if(DisplayAvailable()){ fp = ::popen("gnuplot -persist","w"); return; }
        // 无显示：开 pngcairo 会话，每次 plot 覆写同一张 PNG，避免 qt 终端初始化失败
        const char* d = std::getenv("DISPLAY");
        png_path = OutputDir() + "/gplot_" + std::to_string(::getpid()) + ".png";
        std::string cmd = "gnuplot -e \"set term pngcairo size 1200,900; set output '" + png_path + "'\" -";
        fp = ::popen(cmd.c_str(),"w");
        std::fprintf(stderr, "[gplot] no display (DISPLAY=%s) -> render to %s\n",
                     (d && *d) ? d : "<unset>", png_path.c_str());
    }
    void close(){ if(fp){ ::pclose(fp); fp=nullptr; } }
    FILE* get() const { return fp; }
    const std::string& pngPath() const { return png_path; }
private:
    FILE* fp = nullptr;
    std::string png_path;
};

/* ---------- 2. Session ---------- */
class Session {
public:
    Session() {
        cmd("set palette rgbformulae 33,13,10");
        cmd("set key left");
        // set mouse / bind 只有交互式(qt/x11)终端才支持；pngcairo 下会刷警告，故按需下发
        if(DisplayAvailable()) cmd("set mouse\nbind 'q' 'exit gnuplot'");
        // Poses 图层用 with vectors arrowstyle 1；必须先定义该 arrowstyle，
        // 否则每次 plot 都会报 "arrowstyle 1 not found"（实时高频刷新时警告会很多）
        cmd("set style arrow 1 head filled size screen 0.025,30,45 lw 1.5");
    }
    Session(const Session&)            = delete;
    Session& operator=(const Session&) = delete;
    Session(Session&&)                 = default;
    Session& operator=(Session&&)      = default;

    template<class... L>
    void show(L&&... lay){
        if(!DisplayAvailable())
            cmd("set output '"+OutputDir()+"/gplot_"+std::to_string(::getpid())+".png'");
        nextWindow();
        cmd(m_xrev ? "set xrange [*:*] reverse" : "set xrange [*:*] noreverse");
        script<<"plot ";
        ((script<<lay.GpCmd()<<','),...);
        script.seekp(-1,std::ios_base::cur);
        script<<'\n';
        (lay.WriteData(script),...);
        flush();
    }

    template<class... L>
    void show3d(L&&... lay){
        if(!DisplayAvailable())
            cmd("set output '"+OutputDir()+"/gplot_"+std::to_string(::getpid())+".png'");
        nextWindow();
        script<<"splot ";
        ((script<<lay.GpCmd3D()<<','),...);
        script.seekp(-1,std::ios_base::cur);
        script<<'\n';
        (lay.WriteData(script),...);
        flush();
    }

    Session& multiplot(int r,int c){
        return cmd("set multiplot layout "+std::to_string(r)+','+std::to_string(c));
    }
    // 等待 gnuplot 处理完已写入的脚本并退出(无显示 pngcairo 模式用于确保最后一张图已落盘)
    void close() { pipe_.close(); }
    /* 多窗口：不用 multiplot 布局，改用 qt 终端的编号窗口（set term qt N），每个 show() 一幅
       独立窗口。原因：multiplot 下鼠标缩放会触发 replot 而不重建布局 → 只剩最后一幅被放大。
       用法：multiWindow(3) 后连续 show() 三次。 */
    Session& multiWindow(int n) { m_nwin = n; m_win = 0; return *this; }
    Session& endMulti(){ return cmd("unset multiplot"), flush(), *this; }
    Session& figure(int index) {
        if(DisplayAvailable())
            return cmd("set term qt "+std::to_string(index));
        return cmd("set output '"+OutputDir()+"/gplot_"+std::to_string(::getpid())+
                   "_figure_"+std::to_string(index)+".png'");
    }
    Session& title(std::string t)   { return cmd("set title '"+t+'\''); }
    Session& xlabel(std::string s)  { return cmd("set xlabel '"+s+'\''); }
    Session& ylabel(std::string s)  { return cmd("set ylabel '"+s+'\''); }
    Session& zlabel(std::string s)  { return cmd("set zlabel '"+s+'\''); }
    Session& gridOn()               { return cmd("set grid"); }
    Session& ratioFixed()           { return cmd("set size ratio -1"); }
    /* ratioFixed() 的 -1 会一直粘着（multiplot 第二个子图会一起变等比例），用这个恢复 */
    Session& ratioNone()            { return cmd("set size noratio"); }
    /* show() 每次都设 xrange（默认 reverse = 项目左右镜像）；multiplot 里 r-θ 这类轴要正向时关掉 */
    Session& xReverse(bool on)      { m_xrev = on; return *this; }
    Session& viewEqual()            { return cmd("set view equal xyz"); }
    Session& view3d(std::string v="60,30") { return cmd("set view "+v); }
    /* 渐变调色板（低=蓝 → 高=红），配合 cbrange + colorbox；着色轴由图层 ColorByAxis 指定 */
    Session& paletteGradient() {
        return cmd("set palette defined (0 '#0000ff', 0.25 '#00ffff', 0.5 '#00ff00', 0.75 '#ffff00', 1 '#ff0000')");
    }
    Session& cbrange(double lo, double hi) {
        return cmd("set cbrange ["+std::to_string(lo)+":"+std::to_string(hi)+"]");
    }
    Session& colorbox(bool on=true) { return cmd(on ? "set colorbox" : "unset colorbox"); }
    /* 关图例：叠加多图层(matrix + lines + labels)时不显示 "矩阵/线/标签" 的图例条目 */
    Session& keyOff()               { return cmd("unset key"); }

private:
    std::ostringstream script;
    inline static GnuPipe pipe_;
    int m_nwin = 0, m_win = 0;
    bool m_xrev = true;   // show() 是否把 x 轴设成 reverse（项目默认左右镜像）

    void nextWindow() {
        if (m_nwin > 0) cmd("set terminal qt " + std::to_string((m_win++ % m_nwin) + 1));
    }

    Session& cmd(std::string s){ script<<s<<'\n'; return *this; }
    void flush(){
        pipe_.open();
        fwrite(script.str().data(),1,script.str().size(),pipe_.get());
        fflush(pipe_.get());
        // NOTE: 必须清空缓冲区！否则同一 Session 多次 show() 时 script 会无限累积，
        // 每次都把之前所有 plot 命令和数据重发一遍（实时刷新场景会越画越多）。
        script.str("");
        script.clear();
    }
};

struct Matrix{
    Matrix(const std::vector<std::vector<double>>& m)
        : M(m), strMode(false) {}
    Matrix(std::string raw)                 
        : M(dummy), strMode(true), str(raw) {}

    const std::vector<std::vector<double>>& M;
    bool        strMode;  
    std::string str;       

    std::string GpCmd() const {
        return "'-' matrix with image";   
    }

    void WriteData(std::ostringstream& os) const {
        if (strMode) {            
            os << str;
            if (str.empty() || str.back() != '\n') os << '\n';
            os << "e\n";
            return;
        }
        for (auto& row : M) {
            for (auto v : row) os << v << ' ';
            os << '\n';
        }
        os << "e\n";
    }

private:
    static inline std::vector<std::vector<double>> dummy{};
};

// 矩阵从文件读取（避免实时刷新时每帧内联重发整幅地图；文件由外部按需更新）
struct MatrixFile {
    std::string path;
    explicit MatrixFile(std::string p) : path(std::move(p)) {}
    std::string GpCmd() const { return "'" + path + "' matrix with image"; }
    void WriteData(std::ostringstream& os) const {}   // 无内联数据，gnuplot 直接从文件读
};

struct PointCloud2D{
    struct Pt{ double x,y; };
    const std::vector<Pt>& cloud;
    std::string color="red"; double ptSize=0.5; int pointType=7;
    std::string GpCmd() const {
        return "'-' with points pt "+std::to_string(pointType)+
               " ps "+std::to_string(ptSize)+" lc rgb '"+color+'\'';
    }
    void WriteData(std::ostringstream& os) const {
        for(auto& p:cloud) os<<p.x<<' '<<p.y<<'\n';
        os<<"e\n";
    }
    PointCloud2D& SetColor(std::string c){ color=std::move(c); return *this; }
    PointCloud2D& SetSize(double s){ ptSize=s; return *this; }
    PointCloud2D& SetType(int t){ pointType=t; return *this; }
};

struct PointCloud3D{
    struct Pt{ double x,y,z; };
    const std::vector<Pt>& cloud;
    std::string color="red"; double ptSize=0.5; int pointType=7; bool palette=false;
    int colorCol=3;   // palette 时按哪列着色: 1=x 2=y 3=z（默认 z=高度）
    std::string GpCmd3D() const {
        std::string use = palette ? (" using 1:2:3:"+std::to_string(colorCol)) : "";
        std::string lc = palette ? "palette" : "lc rgb '"+color+'\'';
        return "'-'" + use + " with points pt "+std::to_string(pointType)+
               " ps "+std::to_string(ptSize)+" "+lc;
    }
    void WriteData(std::ostringstream& os) const {
        for(auto& p:cloud) os<<p.x<<' '<<p.y<<' '<<p.z<<'\n';
        os<<"e\n";
    }
    PointCloud3D& SetColor(std::string c){ color=std::move(c); return *this; }
    PointCloud3D& SetSize(double s){ ptSize=s; return *this; }
    PointCloud3D& SetType(int t){ pointType=t; return *this; }
    PointCloud3D& UsePalette(){ palette=true; return *this; }
    /* 按哪根轴着色: 1=x 2=y 3=z（仅 palette 模式生效） */
    PointCloud3D& ColorByAxis(int col){ colorCol=col; return *this; }
};

struct Poses{
    struct Pose{ double x,y,yaw; };
    const std::vector<Pose>& V; double len=0.4;
    std::string GpCmd() const { return "'-' with vectors arrowstyle 1"; }

    Poses& SetLen(double l){ len=l; return *this; }
    void WriteData(std::ostringstream& os) const {
        for(auto& p:V){
            double dx=len*cos(p.yaw), dy=len*sin(p.yaw);
            os<<p.x<<' '<<p.y<<' '<<dx<<' '<<dy<<'\n';
        }
        os<<"e\n";
    }
};

struct LineStrip{
    const std::vector<std::pair<double,double>>& P;
    std::string color="blue"; double width=1.0;
    std::string GpCmd() const {
        return "'-' with lines lw "+std::to_string(width)+" lc rgb '"+color+'\'';
    }
    void WriteData(std::ostringstream& os) const {
        for(auto& p:P) os<<p.first<<' '<<p.second<<'\n';
        os<<"e\n";
    }
    LineStrip& SetColor(std::string c){ color=std::move(c); return *this; }
    LineStrip& SetWidth(double w){ width=w; return *this; }
};

// 文本标签图层（gnuplot `with labels`）：格式 x y "text"，用于标注关键位置（如世界系原点）
struct Labels{
    struct Label{ double x,y; std::string text; };
    const std::vector<Label>& L;
    std::string color="red"; double fontsize=12;
    std::string GpCmd() const {
        return "'-' with labels font ',"+std::to_string((int)fontsize)+
               "' textcolor rgb '"+color+"' offset char 1.2,1.2";
    }
    void WriteData(std::ostringstream& os) const {
        for(auto& l:L) os<<l.x<<' '<<l.y<<' '<<'"'<<l.text<<'"'<<'\n';
        os<<"e\n";
    }
    Labels& SetColor(std::string c){ color=std::move(c); return *this; }
    Labels& SetFontSize(double s){ fontsize=s; return *this; }
};

/* ---------- 4. 工厂 ---------- */
inline auto session(){ return std::make_unique<Session>(); }
inline auto matrix(const std::vector<std::vector<double>>& m){ return Matrix(m); }
inline auto matrix(std::string s){ return Matrix(s); }
inline auto matrixFile(std::string path){ return MatrixFile(std::move(path)); }
inline auto pointCloud2D(const std::vector<PointCloud2D::Pt>& c){ return PointCloud2D{c}; }
inline auto pointCloud3D(const std::vector<PointCloud3D::Pt>& c){ return PointCloud3D{c}; }
inline auto poses(const std::vector<Poses::Pose>& v){ return Poses{v}; }
inline auto lineStrip(const std::vector<std::pair<double,double>>& p){ return LineStrip{p}; }
inline auto labels(const std::vector<Labels::Label>& v){ return Labels{v}; }
inline void wait(){ std::cin.get(); }

} // namespace gplot

#endif // __COMMON_GPLOT_H__