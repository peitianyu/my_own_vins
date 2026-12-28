#include <cstdio>
#include <cstring>
#include <string>

#include "app/test/core/gtest.h"
#include "app/test/tests/vio/vio_offline_eval.h"

namespace {

void PrintUsage(const char *argv0)
{
    std::printf(
        "Usage:\n"
        "  %s --all              运行全部用例（失败返回非 0）\n"
        "  %s --list             列出全部用例\n"
        "  %s --test=<index>     运行指定用例\n"
        "  %s --filter=<substr>  运行名字包含 substr 的用例\n"
        "  %s --mav0=<mav0 dir> --out=<tum> [--verbose]   离线跑 VIO（EuRoC mav0 数据）\n",
        argv0, argv0, argv0, argv0, argv0);
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc <= 1)
    {
        PrintUsage(argv[0]);
        return 0;
    }

    vins::VioOfflineOptions offline;
    bool run_offline = false;
    bool ok = true;
    bool ran = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        auto starts = [&](const char *p) { return arg.rfind(p, 0) == 0; };
        if (arg == "--all")
        {
            ok = RegisterTest::GetInstance()->RunAll() && ok;
            ran = true;
        }
        else if (arg == "--list")
        {
            auto names = RegisterTest::GetInstance()->Names();
            for (size_t i = 0; i < names.size(); ++i)
            {
                std::printf("  [%zu] %s\n", i, names[i].c_str());
            }
            ran = true;
        }
        else if (starts("--test="))
        {
            const size_t idx = static_cast<size_t>(std::stoi(arg.substr(strlen("--test="))));
            ok = RegisterTest::GetInstance()->RunByIndex(idx) && ok;
            ran = true;
        }
        else if (starts("--filter="))
        {
            ok = RegisterTest::GetInstance()->RunFilter(arg.substr(strlen("--filter="))) && ok;
            ran = true;
        }
        else if (starts("--mav0="))
        {
            offline.mav0_dir = arg.substr(strlen("--mav0="));
            run_offline = true;
        }
        else if (starts("--max_frames="))
        {
            offline.max_frames = std::stoi(arg.substr(strlen("--max_frames=")));
        }
        else if (starts("--out="))
        {
            offline.out_tum = arg.substr(strlen("--out="));
        }
        else if (arg == "--verbose")
        {
            offline.verbose = true;
        }
        else if (arg == "--help" || arg == "-h")
        {
            PrintUsage(argv[0]);
            return 0;
        }
        else
        {
            std::printf("unknown arg: %s\n", arg.c_str());
            PrintUsage(argv[0]);
            return 1;
        }
    }

    if (run_offline)
    {
        return vins::RunVioOffline(offline);
    }
    if (!ran)
    {
        PrintUsage(argv[0]);
        return 1;
    }
    return ok ? 0 : 1;
}
