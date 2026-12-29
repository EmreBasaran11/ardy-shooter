#pragma once

#include <messaging/packed/MessageBusPacked.h>
#include <messaging/packed/StreamValue.h>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

namespace ardy::shooter {

class ArdyMover {
public:
    explicit ArdyMover(n8ro::sim::MessageBusPacked& bus) : bus_(bus) {
        subscription_ = bus_.subscribeByTopic(
            "sim/ardy/directive_result",
            [this](const auto&, const auto&, const n8ro::sim::StreamValueMap& values) {
                const auto outcomeIt = values.find("outcome");
                if (outcomeIt == values.end()) {
                    return;
                }
                const auto* outcome = outcomeIt->second.tryGet<std::string>();
                if (!outcome) {
                    return;
                }
                if (*outcome == "arrived") {
                    arrived_.store(true, std::memory_order_relaxed);
                } else if (*outcome == "failed" || *outcome == "refused") {
                    if (const auto reasonIt = values.find("reason"); reasonIt != values.end()) {
                        if (const auto* reason = reasonIt->second.tryGet<std::string>()) {
                            std::lock_guard<std::mutex> lock(reasonMutex_);
                            lastReason_ = *reason;
                        }
                    }
                    failed_.store(true, std::memory_order_relaxed);
                }
            });
    }

    ~ArdyMover() {
        if (subscription_ != 0) {
            static_cast<void>(bus_.unsubscribe(subscription_));
            subscription_ = 0;
        }
    }

    ArdyMover(const ArdyMover&) = delete;
    ArdyMover& operator=(const ArdyMover&) = delete;

    bool goTo(const std::string& ardyName, double latDeg, double lonDeg, double altM) {
        arrived_.store(false, std::memory_order_relaxed);
        failed_.store(false, std::memory_order_relaxed);
        return bus_.publishByTopic(
            "sim/entity/directive",
            n8ro::sim::StreamValueMap{
                {"requestId", n8ro::sim::StreamValue(std::string("goto-") + std::to_string(++count_))},
                {"scenarioEntityName", n8ro::sim::StreamValue(ardyName)},
                {"directive", n8ro::sim::StreamValue(std::string("go_to"))},
                {"latitudeDeg", n8ro::sim::StreamValue(latDeg)},
                {"longitudeDeg", n8ro::sim::StreamValue(lonDeg)},
                {"altitudeM", n8ro::sim::StreamValue(altM)},
            });
    }

    bool holdPosition(const std::string& ardyName, double latDeg, double lonDeg, double altM) {
        arrived_.store(false, std::memory_order_relaxed);
        failed_.store(false, std::memory_order_relaxed);
        return bus_.publishByTopic(
            "sim/entity/directive",
            n8ro::sim::StreamValueMap{
                {"requestId", n8ro::sim::StreamValue(std::string("hold-") + std::to_string(++count_))},
                {"scenarioEntityName", n8ro::sim::StreamValue(ardyName)},
                {"directive", n8ro::sim::StreamValue(std::string("hold_position"))},
                {"latitudeDeg", n8ro::sim::StreamValue(latDeg)},
                {"longitudeDeg", n8ro::sim::StreamValue(lonDeg)},
                {"altitudeM", n8ro::sim::StreamValue(altM)},
            });
    }

    [[nodiscard]] bool arrived() const noexcept { return arrived_.load(std::memory_order_relaxed); }
    [[nodiscard]] bool failed() const noexcept { return failed_.load(std::memory_order_relaxed); }

    void clearFlags() noexcept {
        arrived_.store(false, std::memory_order_relaxed);
        failed_.store(false, std::memory_order_relaxed);
    }

    [[nodiscard]] std::string lastReason() const {
        std::lock_guard<std::mutex> lock(reasonMutex_);
        return lastReason_;
    }

private:
    n8ro::sim::MessageBusPacked& bus_;
    std::uint64_t subscription_ = 0;
    std::uint64_t count_ = 0;
    std::atomic<bool> arrived_{false};
    std::atomic<bool> failed_{false};
    mutable std::mutex reasonMutex_;
    std::string lastReason_;
};

} // namespace ardy::shooter