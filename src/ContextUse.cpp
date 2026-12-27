/**
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

This file is part of mujoco_stage, a C++ toolkit for MuJoCo: https://github.com/juanjqo/mujoco_stage
*/

#include "ContextUse.h"

#ifdef __APPLE__
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <dispatch/dispatch.h>
#include <objc/message.h>
#include <objc/runtime.h>

// Of GLFW/glfw3native.h, which includes the headers of Cocoa. It is an NSOpenGLContext.
extern "C" void* glfwGetNSGLContext(GLFWwindow* window);

namespace mujoco_stage
{

namespace
{
/**
 * @brief Guard is the state of the context of a window: either a thread draws with it, or it is updated.
 */
class Guard
{
public:
    void begin_use()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        // An update that waits is first. Otherwise, the next frame could always start before it.
        condition_.wait(lock, [this]() { return !updating_ && waiting_ == 0; });
        in_use_ = true;
        user_ = std::this_thread::get_id();
    }

    void end_use()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            in_use_ = false;
        }
        condition_.notify_all();
    }

    /**
     * @brief update calls a function when no other thread uses the context.
     * @return false if it was not called, since the thread that uses it did not end in time. It could be waiting for a
     *         lock of the thread that updates.
     */
    template<typename F>
    bool update(const F& function)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (in_use_ && user_ == std::this_thread::get_id())
        {
            lock.unlock();
            function();
            return true;
        }
        waiting_++;
        const bool is_free = condition_.wait_for(lock, std::chrono::milliseconds(100),
                                                 [this]() { return !in_use_ && !updating_; });
        waiting_--;
        updating_ = updating_ || is_free;
        lock.unlock();
        if (is_free)
        {
            function();
            lock.lock();
            updating_ = false;
            lock.unlock();
        }
        condition_.notify_all();
        return is_free;
    }

private:
    std::mutex mutex_;
    std::condition_variable condition_;
    std::thread::id user_;
    bool in_use_ = false;
    bool updating_ = false;
    int waiting_ = 0;
};

struct Guards
{
    std::mutex mutex;
    std::map<void*, std::shared_ptr<Guard>> of_context;
};

Guards& guards()
{
    static Guards* guards = new Guards();  // never destroyed: an update can come while the program ends
    return *guards;
}

std::shared_ptr<Guard> find_guard(void* context)
{
    std::lock_guard<std::mutex> lock(guards().mutex);
    const auto it = guards().of_context.find(context);
    return it == guards().of_context.end() ? nullptr : it->second;
}

void update_later(void* context)
{
    const id object = static_cast<id>(context);
    reinterpret_cast<void (*)(id, SEL)>(objc_msgSend)(object, sel_registerName("update"));
    reinterpret_cast<void (*)(id, SEL)>(objc_msgSend)(object, sel_registerName("release"));
}

/**
 * @brief guarded_update replaces the method update of the contexts of protect_context().
 */
void guarded_update(id self, SEL selector)
{
    auto update = [&]() {
        objc_super parent = {self, class_getSuperclass(object_getClass(self))};
        reinterpret_cast<void (*)(objc_super*, SEL)>(objc_msgSendSuper)(&parent, selector);
    };
    const std::shared_ptr<Guard> guard = find_guard(self);
    if (!guard)
        update();
    else if (!guard->update(update))
    {
        // Again when the main thread processes its events, which lets it free the lock that the other thread needs
        reinterpret_cast<id (*)(id, SEL)>(objc_msgSend)(self, sel_registerName("retain"));
        dispatch_after_f(dispatch_time(DISPATCH_TIME_NOW, 20 * NSEC_PER_MSEC), dispatch_get_main_queue(), self, update_later);
    }
}
}  // namespace

void protect_context(GLFWwindow* window)
{
    const id context = static_cast<id>(glfwGetNSGLContext(window));
    if (!context)
        return;
    {
        std::lock_guard<std::mutex> lock(guards().mutex);
        guards().of_context[context] = std::make_shared<Guard>();
    }
    // Only the class of this object changes, so the other contexts of the program are not affected. The address is in the
    // name since a program can load two copies of this library.
    static const Class guarded_class = [&]() {
        const std::string name = "MujocoStageOpenGLContext_" + std::to_string(reinterpret_cast<std::uintptr_t>(&guarded_update));
        const Class result = objc_allocateClassPair(object_getClass(context), name.c_str(), 0);
        if (result)
        {
            class_addMethod(result, sel_registerName("update"), reinterpret_cast<IMP>(guarded_update), "v@:");
            objc_registerClassPair(result);
        }
        return result;
    }();
    if (guarded_class && class_getSuperclass(guarded_class) == object_getClass(context))
        object_setClass(context, guarded_class);
}

void forget_context(GLFWwindow* window)
{
    std::lock_guard<std::mutex> lock(guards().mutex);
    guards().of_context.erase(glfwGetNSGLContext(window));
}

ContextUse::ContextUse(GLFWwindow* window)
{
    // forget_context() is only called when no thread draws, so the guard exists until the destructor
    const std::shared_ptr<Guard> guard = window ? find_guard(glfwGetNSGLContext(window)) : nullptr;
    if (!guard)
        return;
    guard->begin_use();
    guard_ = guard.get();
}

ContextUse::~ContextUse()
{
    if (guard_)
        static_cast<Guard*>(guard_)->end_use();
}

}  // namespace mujoco_stage

#else

namespace mujoco_stage
{

void protect_context(GLFWwindow*) {}
void forget_context(GLFWwindow*) {}
ContextUse::ContextUse(GLFWwindow*) {}
ContextUse::~ContextUse() = default;

}  // namespace mujoco_stage

#endif
