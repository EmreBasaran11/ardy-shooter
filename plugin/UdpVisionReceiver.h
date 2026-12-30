#pragma once

#include <core/comm/CommChannelFactory.h>
#include <core/comm/CommChannelTypes.h>
#include <core/comm/ICommChannel.h>

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace ardy::shooter {

struct VisionDetection {
    bool valid = false;
    bool seen = false;
    double bearingDeg = 0.0;
    double rangeM = 0.0;
    double confidence = 0.0;
    double timestamp = 0.0;
};

class UdpVisionReceiver {
public:
    bool open(std::string_view bindHost, std::uint16_t port) {
        close();
        channel_ = n8ro::core::createUdpCommChannel();
        if (!channel_) {
            return false;
        }
        n8ro::core::CommChannelConfig cfg;
        cfg.type = n8ro::core::CommConnectionType::Unicast;
        cfg.bindEndpoint = {std::string(bindHost), port};
        cfg.remoteEndpoint = {"127.0.0.1", 0};
        cfg.exclusivePort = false;
        if (!channel_->open(cfg)) {
            channel_.reset();
            return false;
        }
        return true;
    }

    void close() {
        if (channel_) {
            channel_->close();
            channel_.reset();
        }
    }

    [[nodiscard]] bool isOpen() const {
        return channel_ && channel_->isOpen();
    }

    bool pollLatest(VisionDetection& out, std::string* outCommand = nullptr);

private:
    std::unique_ptr<n8ro::core::ICommChannel> channel_;
};

} // namespace ardy::shooter