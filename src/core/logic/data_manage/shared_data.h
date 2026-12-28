#ifndef __SHARED_DATA_H__
#define __SHARED_DATA_H__

#include <shared_mutex>
#include <utility>

// 单值共享容器（读并发版）。
//
// 与 `ThreadSafeData<T>` 的区别：用 `shared_mutex` 而不是 `mutex` —— 多个读者可同时进。
// 与 `ThreadSafePtr<T>` 的区别：值成员而不是 `shared_ptr` ——
//   没有引用计数的原子开销，也没有 `get_ptr()` 这个逃逸口
//   （全仓从不替换内部指针，见 doc/slam_并发架构设计.md §3.2）。
//
// 规则：
//   - `WithWrite` / `Update` 的 lambda 里**不能**再拿别的锁（会引入新锁序），
//     需要的数据先在锁外取好；
//   - `T` 必须可默认构造（成员是值，`SharedData()` 需要它）。
template<typename T>
class SharedData {
public:
    SharedData() = default;
    explicit SharedData(T value) : m_value(std::move(value)) {}

    SharedData(const SharedData&) = delete;
    SharedData& operator=(const SharedData&) = delete;

    // 值拷贝（小对象用它，代码简洁）
    T get() const {
        std::shared_lock<std::shared_mutex> lk(m_mtx);
        return m_value;
    }

    void set(const T& value) {
        std::unique_lock<std::shared_mutex> lk(m_mtx);
        m_value = value;
    }

    // 零拷贝读（大对象用它，避免整块拷贝）
    template<typename F>
    auto WithRead(F&& fn) const -> decltype(fn(std::declval<const T&>())) {
        std::shared_lock<std::shared_mutex> lk(m_mtx);
        return fn(m_value);
    }

    template<typename F>
    auto WithWrite(F&& fn) -> decltype(fn(std::declval<T&>())) {
        std::unique_lock<std::shared_mutex> lk(m_mtx);
        return fn(m_value);
    }

    // 原子「读-改-写」：fn 在锁内执行，返回值透传（fn 可返回 void）。
    // 与 ThreadSafeData::Update 对齐；⚠️ fn 里不能拿别的锁。
    template<typename F>
    auto Update(F&& fn) -> decltype(fn(std::declval<T&>())) {
        std::unique_lock<std::shared_mutex> lk(m_mtx);
        return fn(m_value);
    }

private:
    mutable std::shared_mutex m_mtx;
    T m_value;
};

#endif  // __SHARED_DATA_H__
