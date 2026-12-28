#ifndef __SAFE_DATA_QUE_H__
#define __SAFE_DATA_QUE_H__ 

#include <memory>
#include <mutex>
#include <vector>  

template<class DataType, std::size_t N>
class ThreadSafeDataQue
{
public:
    ThreadSafeDataQue() { m_data.reserve(N); }

    ThreadSafeDataQue(const ThreadSafeDataQue& other) {
        std::lock_guard<std::mutex> lock(other.m_mutex);
        m_data = other.m_data;
    }

    void push_back(const DataType& data) {
        std::lock_guard<std::mutex> lock(m_mutex);
        if(m_data.size() == N) {
            m_data.erase(m_data.begin());
        }
        m_data.push_back(data);
    }

    DataType pop_front() {
        std::lock_guard<std::mutex> lock(m_mutex);
        DataType data = m_data.front();
        m_data.erase(m_data.begin());
        return data;
    }
    
    // NOTE: 必须【按值返回】。返回内部元素的引用会在解锁后立即失效:
    //   push_back 在队列满时会 erase(begin()) 平移并析构元素, reset() 会 clear() 析构全部元素。
    // 调用方若在锁外从这个引用里拷贝含 vector 的成员(如 TimedLaserScan/MsgScan::m_points),
    // 会读到被平移/已析构元素的撕裂指针(begin/end/cap 不一致) → 超大尺寸分配或越界拷贝
    // → 堆内存被破坏, 之后在任意 malloc 处 abort(见 GetScanMatchPoints 崩溃栈)。
    DataType front() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_data.front();
    }

    DataType back() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_data.back();
    }

    // 带空检查的取尾副本: 避免 empty() 与 back() 之间的 TOCTOU(另一线程可能已清空队列)
    bool try_back(DataType& out) const {
        std::lock_guard<std::mutex> lock(m_mutex);
        if(m_data.empty()) return false;
        out = m_data.back();
        return true;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_data.size();
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_data.empty();
    }

    bool full() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return (m_data.size() == N);
    }

    void reset() {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_data.clear();
    }

    std::vector<DataType> data() const {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_data;
    }

protected:
    // 添加受保护的内部数据访问方法，供派生类使用
    const std::vector<DataType>& get_data_internal() const {
        return m_data;
    }

    std::mutex& get_mutex() const {
        return m_mutex;
    }

private:
    mutable std::vector<DataType> m_data;
    mutable std::mutex m_mutex;
};

enum class TimedDataState {
    NORMAL,
    FRONT_ERROR,
    END_ERROR,
    NO_DATA_ERROR
};

template<class DataType, std::size_t N>
class ThreadSafeTimedDataQue : public ThreadSafeDataQue<DataType, N>
{ 
public:
    ThreadSafeTimedDataQue() : ThreadSafeDataQue<DataType, N>() {}

    // 查找最近的时间数据
    TimedDataState FindNearestData(const double time, DataType& start_data, DataType& end_data)  {
        std::lock_guard<std::mutex> lock(this->get_mutex());
        const auto& data = this->get_data_internal();
        
        if(data.size() < 2)                    { return TimedDataState::NO_DATA_ERROR; }
        if(data.front().m_time_stamp > time)   { return TimedDataState::FRONT_ERROR; }

        // 重置end_data，确保在未找到时状态正确
        end_data = DataType();
        bool found = false;
        
        for(size_t i = 1; i < data.size(); i++) {
            if(data[i].m_time_stamp < time)  continue;
            end_data = data[i];
            start_data = data[i-1];
            found = true;
            break;
        }
        
        if(!found) { return TimedDataState::END_ERROR; }
        return TimedDataState::NORMAL;
    }

    std::vector<DataType> GetDataInTimeRange(const double start_time, const double end_time) {
        std::lock_guard<std::mutex> lock(this->get_mutex());
        const auto& data = this->get_data_internal();
        if(data.empty()) return {};
        std::vector<DataType> result;
        for(size_t i = 0; i < data.size(); i++) {
            if(data[i].m_time_stamp >= start_time && data[i].m_time_stamp <= end_time) {
                result.push_back(data[i]);
            }
        }
        return result;
    }

    bool IsContinuousTime() {
        std::lock_guard<std::mutex> lock(this->get_mutex());
        const auto& data = this->get_data_internal();
        if(data.empty()) return true;
        
        for(size_t i = 0; i < data.size() - 1; i++) {
            if(data[i].m_time_stamp > data[i+1].m_time_stamp) return false;
        }
        return true;
    }
};

#endif // __SAFE_DATA_QUE_H__