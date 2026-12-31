#pragma once

#include <clay_ext/clay_ext.hpp>

#include <atomic>
#include <cstdint>
#include <string>

namespace clay::volume_boolean {

class SchemaRegistration {
public:
    bool Register(const clay::ext::HostContext& host, std::string& error);
    void Unregister() noexcept;

    uint64_t CommandsExecuted() const noexcept {
        return commandsExecuted_.load(std::memory_order_relaxed);
    }
    void SetCommandsExecuted(uint64_t count) noexcept {
        commandsExecuted_.store(count, std::memory_order_relaxed);
    }

private:
    clay::ext::SchemaRegistry schema_;
    clay::ext::CommandRegistry commands_;
    clay::ext::UiRegistry ui_;
    std::atomic<uint64_t> commandsExecuted_{0u};
};

class OperationRegistration {
public:
    bool Register(const clay::ext::HostContext& host, std::string& error);
    void Unregister() noexcept;

    uint64_t EvaluationsCount() const noexcept {
        return evaluationsCount_.load(std::memory_order_relaxed);
    }
    void SetEvaluationsCount(uint64_t count) noexcept {
        evaluationsCount_.store(count, std::memory_order_relaxed);
    }

private:
    clay::ext::MeshOpRegistry meshOps_;
    std::atomic<uint64_t> evaluationsCount_{0u};
};

} // namespace clay::volume_boolean
