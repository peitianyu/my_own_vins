#ifndef __COMMON_TEST_H__
#define __COMMON_TEST_H__

// 简易单元测试框架（参考 pet_slam app/test/core/gtest.h）：
//   TEST(Module, Name) { ASSERT_*; ... }
// 用法：
//   vins_test --all             运行全部用例（非交互，失败时返回非 0）
//   vins_test --list            列出全部用例
//   vins_test --test=<index>    运行指定用例
//   vins_test --filter=<substr> 运行名字包含 substr 的用例

#include <cmath>
#include <cstring>
#include <chrono>
#include <iostream>
#include <string>
#include <vector>

struct Tester {
    std::string m_name;
    unsigned m_line;
    Tester(const std::string &name, unsigned line) : m_name(name), m_line(line) {}
    Tester &Is(bool x, const std::string &msg = "") {
        if (!x) {
            std::cout << "\033[31m" << "[      !OK ] " << m_name << ":" << m_line
                      << " " << msg << "\033[0m" << std::endl;
            ++Failures();
        }
        return *this;
    }
    static int &Failures() {
        static int n = 0;
        return n;
    }
};

#define ASSERT_TRUE(x) Tester(__FILE__, __LINE__).Is(static_cast<bool>(x), #x)
#define ASSERT_FALSE(x) Tester(__FILE__, __LINE__).Is(!static_cast<bool>(x), #x)
#define ASSERT_EQ(a, b) Tester(__FILE__, __LINE__).Is((a) == (b), #a " == " #b)
#define ASSERT_NE(a, b) Tester(__FILE__, __LINE__).Is((a) != (b), #a " != " #b)
#define ASSERT_LT(a, b) Tester(__FILE__, __LINE__).Is((a) < (b), #a " < " #b)
#define ASSERT_LE(a, b) Tester(__FILE__, __LINE__).Is((a) <= (b), #a " <= " #b)
#define ASSERT_GT(a, b) Tester(__FILE__, __LINE__).Is((a) > (b), #a " > " #b)
#define ASSERT_GE(a, b) Tester(__FILE__, __LINE__).Is((a) >= (b), #a " >= " #b)
#define ASSERT_NEAR(a, b, c) Tester(__FILE__, __LINE__).Is(std::abs((a) - (b)) <= (c), #a " ~= " #b)

class RegisterTest {
public:
    static RegisterTest *GetInstance() {
        static RegisterTest instance;
        return &instance;
    }

    void Register(const std::string &name, void (*test)()) {
        m_tests.push_back(ContextTest{name, test});
    }

    // 列出所有用例名
    std::vector<std::string> Names() const {
        std::vector<std::string> v;
        for (const auto &t : m_tests) v.push_back(t.name);
        return v;
    }

    // 非交互运行全部用例；全部通过返回 true
    bool RunAll() {
        if (m_tests.empty()) {
            std::cout << "[ INFO  ] no tests registered" << std::endl;
            return true;
        }
        const int before = Tester::Failures();
        for (const auto &t : m_tests) RunTest(t);
        return Finish(before);
    }

    // 运行名字包含 substr 的用例
    bool RunFilter(const std::string &substr) {
        const int before = Tester::Failures();
        int ran = 0;
        for (const auto &t : m_tests) {
            if (t.name.find(substr) != std::string::npos) {
                RunTest(t);
                ++ran;
            }
        }
        if (ran == 0) {
            std::cout << "[ ERROR ] no test matches: " << substr << std::endl;
            return false;
        }
        return Finish(before);
    }

    bool RunByIndex(size_t idx) {
        if (idx >= m_tests.size()) {
            std::cout << "[ ERROR ] invalid test index: " << idx << std::endl;
            return false;
        }
        const int before = Tester::Failures();
        RunTest(m_tests[idx]);
        return Finish(before);
    }

    // 兼容旧接口：交互式菜单
    bool RunAllTests() {
        if (m_tests.empty()) return false;

        std::cout << "\033[34m" << "[ INFO     ] Available tests:" << "\033[0m" << std::endl;
        for (size_t i = 0; i < m_tests.size(); ++i)
            std::cout << "\033[32m" << "  [" << i << "] " << m_tests[i].name << "\033[0m" << std::endl;
        std::cout << "\033[32m" << "  [q] exit" << "\033[0m" << std::endl;
        std::cout << "\033[34m" << "=> Please enter a number or press [q] to exit: " << "\033[0m";

        std::string input;
        std::getline(std::cin, input);
        if (!input.empty()) {
            if (input == "q") return true;
            return RunByIndex(static_cast<size_t>(std::stoi(input)));
        }
        return true;
    }

private:
    struct ContextTest {
        std::string name;
        void (*test)();
    };

    static uint64_t GetTime() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::system_clock::now().time_since_epoch()).count();
    }

    static bool Finish(int failures_before) {
        const int failed = Tester::Failures() - failures_before;
        if (failed == 0) {
            std::cout << "\033[32m" << "[  PASSED  ] all tests passed" << "\033[0m" << std::endl;
            return true;
        }
        std::cout << "\033[31m" << "[  FAILED  ] " << failed << " assertion(s) failed" << "\033[0m" << std::endl;
        return false;
    }

    void RunTest(const ContextTest &test) {
        std::cout << "\033[32m" << "[ RUN      ] " << test.name << "\033[0m" << std::endl;
        const int before = Tester::Failures();
        const uint64_t start_time = GetTime();
        test.test();
        const bool ok = (Tester::Failures() == before);
        if (ok)
            std::cout << "\033[32m" << "[       OK ] " << test.name << " (" << (GetTime() - start_time) << " ms)" << "\033[0m" << std::endl;
        else
            std::cout << "\033[31m" << "[   FAILED ] " << test.name << " (" << (GetTime() - start_time) << " ms)" << "\033[0m" << std::endl;
    }

    std::vector<ContextTest> m_tests;
};

#define TEST(base, name)                                                        \
    struct base##name##_Test {                                                  \
        base##name##_Test() {                                                   \
            RegisterTest::GetInstance()->Register(#base "." #name, &base##name##_Test::Run); \
        }                                                                       \
        static void Run();                                                      \
    };                                                                          \
    base##name##_Test g_##base##name##_Test;                                    \
    void base##name##_Test::Run()

#define RunAllTests() RegisterTest::GetInstance()->RunAllTests()

#endif // __COMMON_TEST_H__
