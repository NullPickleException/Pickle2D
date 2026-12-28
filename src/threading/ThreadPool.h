
//*****************************************************************************
// ThreadPool.h
//*****************************************************************************

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

class ThreadPool
{
public:
    explicit ThreadPool(uint32_t threadCount);
    ~ThreadPool();

    void Execute(uint32_t taskCount, const std::function<void(uint32_t)> &task);
    void Stop();

private:
    //===================================================================
    // Worker Threads
    //===================================================================
    std::vector<std::thread> workers;

    std::mutex workerMutex{};
    std::condition_variable workerCondition{};
    std::condition_variable completionCondition{};

    bool stopping = false;
    uint64_t taskGeneration = 0;
    uint32_t completedWorkers = 0;

    //===================================================================
    // Active Task
    //===================================================================
    std::function<void(uint32_t)> activeTask{};
    uint32_t activeTaskCount = 0;
    std::atomic<uint32_t> nextTaskIndex{ 0 };

    //===================================================================
    // Internal Functions
    //===================================================================
    void WorkerLoop();
    void RunTasks(uint32_t taskCount, const std::function<void(uint32_t)> &task);
};
