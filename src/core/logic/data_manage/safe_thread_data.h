#ifndef __SAFE_THREAD_DATA_H__
#define __SAFE_THREAD_DATA_H__ 

#include <memory>
#include <mutex>

template<typename T>
class ThreadSafeData {
public:
    explicit ThreadSafeData(T value) : value_(value) {}
    
    void set(const T& new_value) {  
        std::lock_guard<std::mutex> lock(mutex_);
        value_ = new_value;
    }

    T get() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return value_;
    }

    T get() {
        std::lock_guard<std::mutex> lock(mutex_);
        return value_;
    }
private:
    T value_;
    mutable std::mutex mutex_;
};

#endif // __SAFE_THREAD_DATA_H__