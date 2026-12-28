
//*****************************************************************************
// ThreadPool.cpp
//*****************************************************************************

#include "ThreadPool.h"

#include <algorithm>

//===================================================================
// Constructor / Destructor
//===================================================================

ThreadPool::ThreadPool(uint32_t threadCount)
{
    threadCount = std::max(1u, threadCount);

    workers.reserve(threadCount - 1);

    for (uint32_t i = 1; i < threadCount; ++i)
    {
        workers.emplace_back(&ThreadPool::WorkerLoop, this);
    }
}

ThreadPool::~ThreadPool()
{
    Stop();
}

//===================================================================
// Execute
//===================================================================

void ThreadPool::Execute(uint32_t taskCount, const std::function<void(uint32_t)> &task)
{
    if (taskCount == 0)
        return;

    if (taskCount == 1 || workers.empty())
    {
        task(0);
        return;
    }

    {
        std::lock_guard<std::mutex> lock(workerMutex);

        activeTask = task;
        activeTaskCount = taskCount;

        nextTaskIndex.store(0, std::memory_order_relaxed);
        completedWorkers = 0;

        ++taskGeneration;
    }

    workerCondition.notify_all();

    // The calling thread participates in the work.
    RunTasks(taskCount, task);

    // Wait until every background worker finishes.
    {
        std::unique_lock<std::mutex> lock(workerMutex);

        completionCondition.wait(lock, [this]()
        {
            return completedWorkers == workers.size();
        });

        activeTask = nullptr;
        activeTaskCount = 0;
    }
}

//===================================================================
// Run Tasks
//===================================================================

void ThreadPool::RunTasks(uint32_t taskCount, const std::function<void(uint32_t)> &task)
{
    while (true)
    {
        uint32_t taskIndex = nextTaskIndex.fetch_add(1, std::memory_order_relaxed);

        if (taskIndex >= taskCount)
            break;

        task(taskIndex);
    }
}

//===================================================================
// Worker Loop
//===================================================================

void ThreadPool::WorkerLoop()
{
    uint64_t lastGeneration = 0;

    while (true)
    {
        std::unique_lock<std::mutex> lock(workerMutex);

        workerCondition.wait(lock, [this, &lastGeneration]()
        {
            return stopping || taskGeneration != lastGeneration;
        });

        if (stopping)
            return;

        lastGeneration = taskGeneration;

        std::function<void(uint32_t)> task = activeTask;
        uint32_t taskCount = activeTaskCount;

        lock.unlock();

        RunTasks(taskCount, task);

        lock.lock();

        ++completedWorkers;

        if (completedWorkers == workers.size())
            completionCondition.notify_one();
    }
}

//===================================================================
// Stop
//===================================================================

void ThreadPool::Stop()
{
    {
        std::lock_guard<std::mutex> lock(workerMutex);

        if (stopping)
            return;

        stopping = true;
    }

    workerCondition.notify_all();

    for (std::thread &worker : workers)
    {
        if (worker.joinable())
            worker.join();
    }

    workers.clear();
}
