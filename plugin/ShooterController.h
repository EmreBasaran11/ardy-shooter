#pragma once

#include "ArdyMover.h"
#include "UdpVisionReceiver.h"

#include <core/messaging/IMessageBus.h>
#include <entity/IEntityManager.h>
#include <messaging/packed/MessageBusPacked.h>
#include <plugin/PluginContext.h>

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace ardy::shooter {

enum class ShooterState {
    Search,
    Chase,
    LastSeen,
    Fire,
    Hit,
    Timeout
};

struct GeoPoint {
    double latDeg = 0.0;
    double lonDeg = 0.0;
    double altM = 0.0;
};

struct EntityPose {
    bool valid = false;
    double latDeg = 0.0;
    double lonDeg = 0.0;
    double altM = 0.0;
    double headingDeg = 0.0;
    double speedMps = 0.0;
};

class ShooterController {
public:
    void initialize(n8ro::core::PluginContext& context);
    void onTickFrame(double dt);
    void shutdown();

private:
    void setupMotorSubscriptions();
    void setupPeerBus();
    bool readOwnArdyPose(EntityPose& out);
    void updateOpponentProxy();
    void publishOwnState(const EntityPose& pose);
    void publishShot(const VisionDetection& det, bool hit);
    void handleGameControlPayload(const std::string& payload);
    void handleEscaperStatePayload(const std::string& payload);
    void startNewRound(double roundSeconds);
    void finishRound(const char* outcome);
    void appendLogLine(const std::string& line) const;

    bool issueGoToIfNeeded(const GeoPoint& target, bool force = false);
    GeoPoint computeTargetPoint(const EntityPose& own, double bearingDeg, double rangeM) const;
    GeoPoint clampToArena(GeoPoint pt) const;
    void buildPatrolPoints(const GeoPoint& origin);

    n8ro::sim::MessageBusPacked* simBus_ = nullptr;
    n8ro::sim::IEntityManager* entityManager_ = nullptr;
    std::unique_ptr<ArdyMover> mover_;
    std::uint64_t entityStateSubId_ = 0;

    UdpVisionReceiver visionRx_;
    VisionDetection latestVision_{};
    double secondsSinceVision_ = 999.0;

    std::unique_ptr<n8ro::core::IMessageBus> peerBus_;
    std::uint64_t escaperSubId_ = 0;
    std::uint64_t gameCtrlSubId_ = 0;

    mutable std::mutex sharedMutex_;
    std::string ardyEntityName_ = "ARDY Human";
    bool ardyDiscovered_ = false;
    double cachedArdyHeadingDeg_ = 0.0;

    EntityPose pendingEscaperPose_{};
    bool hasPendingEscaperPose_ = false;

    ShooterState state_ = ShooterState::Search;
    bool roundActive_ = true;
    int roundNumber_ = 1;
    double roundElapsedS_ = 0.0;
    double roundLimitS_ = 300.0;
    double statePublishAccumS_ = 0.0;
    double secondsSinceGoTo_ = 999.0;
    double secondsSinceShot_ = 999.0;
    int shotCount_ = 0;

    bool hasLastGoTo_ = false;
    GeoPoint lastGoTo_{};
    bool hasLastSeen_ = false;
    GeoPoint lastSeen_{};

    bool patrolBuilt_ = false;
    std::array<GeoPoint, 4> patrolPoints_{};
    std::size_t patrolIndex_ = 0;
};

} // namespace ardy::shooter