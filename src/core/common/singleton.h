#ifndef __COMMON_SINGLETON_H__
#define __COMMON_SINGLETON_H__


template <typename T>
class Singleton
{
public:
	Singleton(const Singleton&) = delete;
	const Singleton& operator=(const Singleton&) = delete;

	Singleton():m_pointer(nullptr) 
	{}

	virtual ~Singleton() { delete m_pointer; }

	T* Get()
	{
		if(m_pointer == nullptr)
			m_pointer = new T;

		return m_pointer;
	}

private:
	T* m_pointer;
};

#include <memory>
#include <mutex>

template <typename T>
class SmartSingleton
{
public:
    SmartSingleton(const SmartSingleton&) = delete;
    const SmartSingleton& operator=(const SmartSingleton&) = delete;

    static std::shared_ptr<T> GetInstance()
    {
        static std::shared_ptr<T> instance = std::make_shared<T>();
        return instance;
    }

protected:
    SmartSingleton() = default;
    virtual ~SmartSingleton() = default;
};


#endif // __COMMON_SINGLETON_H__