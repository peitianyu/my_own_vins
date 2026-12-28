#ifndef __SAFE_THREAD_PTR_H__
#define __SAFE_THREAD_PTR_H__ 

#include <memory>
#include <mutex>
#include <shared_mutex>

template<typename T>
class ThreadSafePtr {
public:
    // -----------------------------------------------------------------------
    // RAII 只读访问句柄：持有 shared_lock 直到句柄析构，保证读取期间全程有锁。
    // -----------------------------------------------------------------------
    class ReadGuard {
    public:
        ReadGuard(std::shared_ptr<const T> ptr, std::shared_mutex& mtx)
            : ptr_(std::move(ptr)), lock_(mtx) {}

        const T* operator->() const { return ptr_.get(); }
        const T& operator*()  const { return *ptr_; }
        explicit operator bool() const { return ptr_ != nullptr; }

        // 允许将底层 shared_ptr 传给需要 shared_ptr<const T> 参数的接口
        // (只读场景用它替代 get_write(), 避免长时间独占写锁把手写线程挡住)
        std::shared_ptr<const T> get_ptr() const { return ptr_; }
    private:
        std::shared_ptr<const T> ptr_;
        std::shared_lock<std::shared_mutex> lock_;
    };

    // -----------------------------------------------------------------------
    // RAII 读写访问句柄：持有 unique_lock 直到句柄析构，保证写入期间全程有锁。
    // -----------------------------------------------------------------------
    class WriteGuard {
    public:
        WriteGuard(std::shared_ptr<T> ptr, std::shared_mutex& mtx)
            : ptr_(std::move(ptr)), lock_(mtx) {}

        T* operator->() { return ptr_.get(); }
        T& operator*()  { return *ptr_; }
        explicit operator bool() const { return ptr_ != nullptr; }

        // 允许将底层 shared_ptr 传给需要 shared_ptr<T> 参数的接口
        std::shared_ptr<T> get_ptr() const { return ptr_; }
    private:
        std::shared_ptr<T> ptr_;
        std::unique_lock<std::shared_mutex> lock_;
    };

    // -----------------------------------------------------------------------

    explicit ThreadSafePtr(std::shared_ptr<T> shared_ptr = nullptr) : ptr_(shared_ptr) {}
    
    void reset(std::shared_ptr<T> new_ptr) {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        ptr_ = new_ptr;
    }

    void set(const T& new_value) {  
        std::unique_lock<std::shared_mutex> lock(mutex_);
        if (ptr_) { *ptr_ = new_value; }
    }

    // // operator-> 短暂加锁后返回裸指针（锁立即释放，链式调用无锁保护）
    // // 警告：请改用 get_read() 或 get_write() 以保证整个操作期间持锁
    // [[deprecated("Use get_read() or get_write() instead; operator-> releases the lock before the call executes")]]
    // const T* operator->() const {
    //     std::shared_lock<std::shared_mutex> lock(mutex_);
    //     return ptr_.get();
    // }

    // [[deprecated("Use get_read() or get_write() instead; operator-> releases the lock before the call executes")]]
    // T* operator->() {
    //     std::unique_lock<std::shared_mutex> lock(mutex_);
    //     return ptr_.get();
    // }

    // 返回持锁 Guard，调用方通过 guard-> 或 *guard 访问对象时全程持有锁
    ReadGuard  get_read()  const { return ReadGuard(ptr_, mutex_); }
    WriteGuard get_write()       { return WriteGuard(ptr_, mutex_); }

private:
    std::shared_ptr<T> ptr_;
    mutable std::shared_mutex mutex_;
};

#endif // __SAFE_THREAD_PTR_H__