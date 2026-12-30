#include "ShooterController.h"
#include "Config.h"

#include <component/ComponentFieldAccess.h>
#include <component/ComponentTypeNames.h>
#include <core/logging/GlobalLogger.h>
#include <core/messaging/MessageBusFactory.h>
#include <plugin/IMessagingPluginService.h>
#include <plugin/IPluginServices.h>
#include <plugin/IScriptingPluginService.h>
#include <scripting/ScriptingApiContext.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string_view>

namespace ardy::shooter {
namespace {

constexpr std::string_view kLogCat = "ardy.shooter";
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kEarthRadiusM = 6371000.0;

double nowEpochSeconds() {
    using namespace std::chrono;
    return duration<double>(system_clock::now().time_since_epoch()).count();
}

double groundDistanceM(double lat1Deg, double lon1Deg, double lat2Deg, double lon2Deg) {
    const double phi1 = lat1Deg * kDegToRad;
    const double phi2 = lat2Deg * kDegToRad;
    const double dPhi = (lat2Deg - lat1Deg) * kDegToRad;
    const double dLon = (lon2Deg - lon1Deg) * kDegToRad;
    const double a = std::sin(dPhi * 0.5) * std::sin(dPhi * 0.5)
        + std::cos(phi1) * std::cos(phi2) * std::sin(dLon * 0.5) * std::sin(dLon * 0.5);
    return 2.0 * kEarthRadiusM * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
}

bool findJsonValueStart(std::string_view json, std::string_view key, std::size_t& pos) {
    const std::string needle = "\"" + std::string(key) + "\"";
    std::size_t idx = json.find(needle);
    if (idx == std::string_view::npos) {
        return false;
    }
    idx = json.find(':', idx + needle.size());
    if (idx == std::string_view::npos) {
        return false;
    }
    ++idx;
    while (idx < json.size() && (json[idx] == ' ' || json[idx] == '\t' || json[idx] == '\r' || json[idx] == '\n')) {
        ++idx;
    }
    if (idx >= json.size()) {
        return false;
    }
    pos = idx;
    return true;
}

bool jsonGetDouble(std::string_view json, std::string_view key, double& out) {
    std::size_t pos = 0;
    if (!findJsonValueStart(json, key, pos)) {
        return false;
    }
    const std::string tail(json.substr(pos));
    char* endPtr = nullptr;
    const double val = std::strtod(tail.c_str(), &endPtr);
    if (endPtr == tail.c_str() || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

bool jsonGetBool(std::string_view json, std::string_view key, bool& out) {
    std::size_t pos = 0;
    if (!findJsonValueStart(json, key, pos)) {
        return false;
    }
    if (json.substr(pos, 4) == "true") {
        out = true;
        return true;
    }
    if (json.substr(pos, 5) == "false") {
        out = false;
        return true;
    }
    return false;
}

bool jsonGetString(std::string_view json, std::string_view key, std::string& out) {
    std::size_t pos = 0;
    if (!findJsonValueStart(json, key, pos) || json[pos] != '"') {
        return false;
    }
    const std::size_t end = json.find('"', pos + 1);
    if (end == std::string_view::npos) {
        return false;
    }
    out = std::string(json.substr(pos + 1, end - (pos + 1)));
    return true;
}

} // namespace

bool UdpVisionReceiver::pollLatest(VisionDetection& out, std::string* outCommand) {
    if (!isOpen()) {
        return false;
    }
    bool receivedAny = false;
    n8ro::core::CommDatagram datagram;
    while (channel_->receive(datagram)) {
        if (datagram.bytes.empty()) {
            continue;
        }
        const std::string payload(
            reinterpret_cast<const char*>(datagram.bytes.data()),
            datagram.bytes.size());

        std::string ctrlCmd;
        if (jsonGetString(payload, "command", ctrlCmd)) {
            if (outCommand) *outCommand = ctrlCmd;
            continue;
        }
        VisionDetection parsed;
        if (!jsonGetBool(payload, "seen", parsed.seen)) {
            continue;
        }
        parsed.valid = true;
        (void)jsonGetDouble(payload, "bearingDeg", parsed.bearingDeg);
        (void)jsonGetDouble(payload, "rangeM", parsed.rangeM);
        (void)jsonGetDouble(payload, "confidence", parsed.confidence);
        (void)jsonGetDouble(payload, "timestamp", parsed.timestamp);
        out = parsed;
        receivedAny = true;
    }
    return receivedAny;
}

void ShooterController::initialize(n8ro::core::PluginContext& context) {
    if (!context.services) {
        N8RO_LOG_WARNING("ardy-shooter: PluginContext.services is null.", kLogCat);
        return;
    }

    if (auto* msgSvc = static_cast<n8ro::sim::IMessagingPluginService*>(
            context.services->getService(n8ro::sim::IMessagingPluginService::kPluginServiceId))) {
        simBus_ = &msgSvc->messageBus();
    }
    if (auto* scriptSvc = static_cast<n8ro::sim::IScriptingPluginService*>(
            context.services->getService(n8ro::sim::IScriptingPluginService::kPluginServiceId))) {
        entityManager_ = scriptSvc->scriptingContext().entityManager;
        if (!simBus_) {
            simBus_ = scriptSvc->scriptingContext().messageBusPacked;
        }
    }

    if (simBus_) {
        mover_ = std::make_unique<ArdyMover>(*simBus_);
        setupMotorSubscriptions();
    } else {
        N8RO_LOG_WARNING("ardy-shooter: MessageBusPacked unavailable.", kLogCat);
    }

    if (visionRx_.open(kVisionBindHost, kVisionUdpPort)) {
        N8RO_LOG_INFO("ardy-shooter: listening for OpenCV UDP on 127.0.0.1:47010.", kLogCat);
    } else {
        N8RO_LOG_WARNING("ardy-shooter: failed to open UDP 47010.", kLogCat);
    }

    setupPeerBus();
    roundLimitS_ = kDefaultRoundDurationS;
    roundActive_ = true;
    state_ = ShooterState::Search;
}

void ShooterController::setupMotorSubscriptions() {
    entityStateSubId_ = simBus_->subscribeByTopic(
        "sim/entity/state",
        [this](const auto&, const auto&, const n8ro::sim::StreamValueMap& values) {
            const auto ownerIt = values.find("owner");
            if (ownerIt == values.end()) {
                return;
            }
            const auto* owner = ownerIt->second.tryGet<std::string>();
            if (!owner || owner->rfind("external/ardy/", 0) != 0) {
                return;
            }

            std::string foundName;
            for (const char* key : {"scenarioEntityName", "entityName", "name"}) {
                if (const auto it = values.find(key); it != values.end()) {
                    if (const auto* s = it->second.tryGet<std::string>(); s && !s->empty()) {
                        foundName = *s;
                        break;
                    }
                }
            }

            std::lock_guard<std::mutex> lock(sharedMutex_);
            if (!foundName.empty()) {
                ardyEntityName_ = foundName;
            }
            ardyDiscovered_ = true;

            if (const auto hIt = values.find("headingDeg"); hIt != values.end()) {
                if (const auto* h = hIt->second.tryGet<double>()) {
                    cachedArdyHeadingDeg_ = *h;
                }
            }
        });
}

void ShooterController::setupPeerBus() {
    auto factory = n8ro::core::MessageBusFactory::create();
    if (!factory) {
        N8RO_LOG_WARNING("ardy-shooter: MessageBusFactory::create returned null.", kLogCat);
        return;
    }

    n8ro::core::TransportConfig cfg;
    cfg.autoReconnect = true;
    cfg.reconnectDelayMs = 1000;

    peerBus_ = factory->createTcpBus(kPeerSenderId, kPeerBindAddress, kPeerConnectAddress, cfg);
    if (!peerBus_) {
        N8RO_LOG_WARNING("ardy-shooter: createTcpBus returned null (check bind/connect address format).", kLogCat);
        return;
    }

    escaperSubId_ = peerBus_->subscribe(
        kTopicEscaperState,
        [this](const n8ro::core::Message& msg) {
            handleEscaperStatePayload(msg.payload);
        });

    gameCtrlSubId_ = peerBus_->subscribe(
        kTopicGameControl,
        [this](const n8ro::core::Message& msg) {
            handleGameControlPayload(msg.payload);
        });

    N8RO_LOG_INFO("ardy-shooter: TCP peer bus initialized on port 47000.", kLogCat);
}

void ShooterController::handleEscaperStatePayload(const std::string& payload) {
    EntityPose pose;
    if (!jsonGetDouble(payload, "lat", pose.latDeg) || !jsonGetDouble(payload, "lon", pose.lonDeg)) {
        return;
    }
    (void)jsonGetDouble(payload, "altM", pose.altM);
    (void)jsonGetDouble(payload, "headingDeg", pose.headingDeg);
    (void)jsonGetDouble(payload, "speedMps", pose.speedMps);
    pose.valid = true;

    std::lock_guard<std::mutex> lock(sharedMutex_);
    pendingEscaperPose_ = pose;
    hasPendingEscaperPose_ = true;
}

void ShooterController::handleGameControlPayload(const std::string& payload) {
    std::string cmd;
    if (!jsonGetString(payload, "command", cmd)) {
        return;
    }
    double roundSec = kDefaultRoundDurationS;
    (void)jsonGetDouble(payload, "roundSeconds", roundSec);

    if ((cmd == "start" || cmd == "reset") && !(roundActive_ && roundElapsedS_ < 0.5)) {
        startNewRound(roundSec);
    } else if (cmd == "stop") {
        roundActive_ = false;
        N8RO_LOG_INFO("ardy-shooter: round stopped by game/control.", kLogCat);
    }
}

void ShooterController::startNewRound(double roundSeconds) {
    ++roundNumber_;
    roundLimitS_ = roundSeconds > 10.0 ? roundSeconds : kDefaultRoundDurationS;
    roundElapsedS_ = 0.0;
    roundActive_ = true;
    state_ = ShooterState::Search;
    shotCount_ = 0;
    hasLastSeen_ = false;
    hasLastGoTo_ = false;
    patrolIndex_ = 0;
    if (mover_) {
        mover_->clearFlags();
    }
    N8RO_LOG_INFO("ardy-shooter: new round started.", kLogCat);
}

void ShooterController::finishRound(const char* outcome) {
    roundActive_ = false;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << roundNumber_ << "," << nowEpochSeconds() << ","
        << roundElapsedS_ << "," << shotCount_ << "," << outcome;
    appendLogLine(oss.str());
    N8RO_LOG_INFO(std::string("ardy-shooter: round finished -> ") + outcome, kLogCat);
}

void ShooterController::appendLogLine(const std::string& line) const {
    std::ofstream file(std::string(kN8roRoot) + kRunLogRelPath, std::ios::app);
    if (file.is_open()) {
        file << line << "\n";
    }
}

bool ShooterController::readOwnArdyPose(EntityPose& out) {
    if (!entityManager_) {
        return false;
    }

    std::string entityName;
    double fallbackHeading = 0.0;
    {
        std::lock_guard<std::mutex> lock(sharedMutex_);
        entityName = ardyEntityName_;
        fallbackHeading = cachedArdyHeadingDeg_;
    }

    const auto lat = n8ro::sim::readComponentFieldReal(
        *entityManager_, entityName, n8ro::sim::kComponentTransform, "positionGeodetic/latitudeDeg");
    const auto lon = n8ro::sim::readComponentFieldReal(
        *entityManager_, entityName, n8ro::sim::kComponentTransform, "positionGeodetic/longitudeDeg");
    const auto alt = n8ro::sim::readComponentFieldReal(
        *entityManager_, entityName, n8ro::sim::kComponentTransform, "positionGeodetic/altitudeM");
    if (!lat.has_value() || !lon.has_value() || !alt.has_value()) {
        return false;
    }

    const auto heading = n8ro::sim::readComponentFieldReal(
        *entityManager_, entityName, n8ro::sim::kComponentTransform, "headingDeg");
    const auto speed = n8ro::sim::readComponentFieldReal(
        *entityManager_, entityName, n8ro::sim::kComponentTransform, "speedMps");

    out.valid = true;
    out.latDeg = *lat;
    out.lonDeg = *lon;
    out.altM = *alt;
    out.headingDeg = heading.value_or(fallbackHeading);
    out.speedMps = speed.value_or(0.0);
    return true;
}

void ShooterController::updateOpponentProxy() {
    if (!entityManager_) {
        return;
    }

    EntityPose pose;
    {
        std::lock_guard<std::mutex> lock(sharedMutex_);
        if (!hasPendingEscaperPose_) {
            return;
        }
        pose = pendingEscaperPose_;
        hasPendingEscaperPose_ = false;
    }

    if (!pose.valid || !entityManager_->getEntity(kOpponentProxyEntityName)) {
        return;
    }

    static_cast<void>(n8ro::sim::writeComponentFieldReal(
        *entityManager_, kOpponentProxyEntityName, n8ro::sim::kComponentTransform,
        "positionGeodetic/latitudeDeg", pose.latDeg));
    static_cast<void>(n8ro::sim::writeComponentFieldReal(
        *entityManager_, kOpponentProxyEntityName, n8ro::sim::kComponentTransform,
        "positionGeodetic/longitudeDeg", pose.lonDeg));
    static_cast<void>(n8ro::sim::writeComponentFieldReal(
        *entityManager_, kOpponentProxyEntityName, n8ro::sim::kComponentTransform,
        "positionGeodetic/altitudeM", pose.altM));
    static_cast<void>(n8ro::sim::writeComponentFieldReal(
        *entityManager_, kOpponentProxyEntityName, n8ro::sim::kComponentTransform,
        "headingDeg", pose.headingDeg));
}

void ShooterController::publishOwnState(const EntityPose& pose) {
    if (!peerBus_) {
        return;
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(7)
        << "{\"lat\":" << pose.latDeg
        << ",\"lon\":" << pose.lonDeg
        << std::setprecision(3)
        << ",\"altM\":" << pose.altM
        << ",\"headingDeg\":" << pose.headingDeg
        << ",\"speedMps\":" << pose.speedMps
        << ",\"timestamp\":" << nowEpochSeconds() << "}";
    static_cast<void>(peerBus_->publish(kTopicShooterState, oss.str()));
}

void ShooterController::publishShot(const VisionDetection& det, bool hit) {
    ++shotCount_;
    if (!peerBus_) {
        return;
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3)
        << "{\"timestamp\":" << nowEpochSeconds()
        << ",\"hit\":" << (hit ? "true" : "false")
        << ",\"bearingDeg\":" << det.bearingDeg
        << ",\"rangeM\":" << det.rangeM
        << ",\"confidence\":" << det.confidence << "}";
    static_cast<void>(peerBus_->publish(
        kTopicShooterShot, oss.str(), n8ro::core::MessagePriority::High));
}

GeoPoint ShooterController::computeTargetPoint(
    const EntityPose& own, double bearingDeg, double rangeM) const {
    const double worldAngleRad = (own.headingDeg + bearingDeg) * kDegToRad;
    const double cosLat = std::max(0.01, std::cos(own.latDeg * kDegToRad));
    GeoPoint pt;
    pt.latDeg = own.latDeg + (rangeM * std::cos(worldAngleRad) / kEarthRadiusM) * kRadToDeg;
    pt.lonDeg = own.lonDeg + (rangeM * std::sin(worldAngleRad) / (kEarthRadiusM * cosLat)) * kRadToDeg;
    pt.altM = own.altM;
    return clampToArena(pt);
}

GeoPoint ShooterController::clampToArena(GeoPoint pt) const {
    if (kArenaMinLatDeg != 0.0 && kArenaMaxLatDeg != 0.0) {
        pt.latDeg = std::clamp(pt.latDeg, kArenaMinLatDeg, kArenaMaxLatDeg);
    }
    if (kArenaMinLonDeg != 0.0 && kArenaMaxLonDeg != 0.0) {
        pt.lonDeg = std::clamp(pt.lonDeg, kArenaMinLonDeg, kArenaMaxLonDeg);
    }
    return pt;
}

void ShooterController::buildPatrolPoints(const GeoPoint& origin) {
    const double dLat = (kPatrolRadiusM / kEarthRadiusM) * kRadToDeg;
    const double cosLat = std::max(0.01, std::cos(origin.latDeg * kDegToRad));
    const double dLon = (kPatrolRadiusM / (kEarthRadiusM * cosLat)) * kRadToDeg;

    patrolPoints_[0] = clampToArena({origin.latDeg + dLat, origin.lonDeg, origin.altM});
    patrolPoints_[1] = clampToArena({origin.latDeg, origin.lonDeg + dLon, origin.altM});
    patrolPoints_[2] = clampToArena({origin.latDeg - dLat, origin.lonDeg, origin.altM});
    patrolPoints_[3] = clampToArena({origin.latDeg, origin.lonDeg - dLon, origin.altM});
    patrolBuilt_ = true;
}

bool ShooterController::issueGoToIfNeeded(const GeoPoint& target, bool force) {
    if (!mover_) {
        return false;
    }
    if (!force && secondsSinceGoTo_ < kWaypointMinIntervalS) {
        return false;
    }
    if (!force && hasLastGoTo_) {
        const double shiftM = groundDistanceM(
            lastGoTo_.latDeg, lastGoTo_.lonDeg, target.latDeg, target.lonDeg);
        if (shiftM < kWaypointMinMoveM) {
            return false;
        }
    }

    std::string entityName;
    {
        std::lock_guard<std::mutex> lock(sharedMutex_);
        entityName = ardyEntityName_;
    }

    if (mover_->goTo(entityName, target.latDeg, target.lonDeg, target.altM)) {
        lastGoTo_ = target;
        hasLastGoTo_ = true;
        secondsSinceGoTo_ = 0.0;
        return true;
    }
    return false;
}

void ShooterController::onTickFrame(double dt) {
    if (dt <= 0.0) {
        return;
    }

    if (peerBus_) {
        peerBus_->processMessages();
    }
    updateOpponentProxy();

    EntityPose ownPose;
    const bool hasOwnPose = readOwnArdyPose(ownPose);
    if (hasOwnPose) {
        if (!patrolBuilt_) {
            buildPatrolPoints({ownPose.latDeg, ownPose.lonDeg, ownPose.altM});
        }
        statePublishAccumS_ += dt;
        if (statePublishAccumS_ >= kStatePublishIntervalS) {
            statePublishAccumS_ = 0.0;
            publishOwnState(ownPose);
        }
    }

    secondsSinceVision_ += dt;
    secondsSinceGoTo_ += dt;
    secondsSinceShot_ += dt;
    std::string localCmd;
    if (visionRx_.pollLatest(latestVision_, &localCmd)) {
        secondsSinceVision_ = 0.0;
    }
    if (!localCmd.empty()) {
        std::ostringstream ctrl;
        ctrl << "{\"command\":\"" << localCmd << "\",\"roundSeconds\":" << kDefaultRoundDurationS << "}";
        handleGameControlPayload(ctrl.str());
        if (peerBus_) {
            static_cast<void>(peerBus_->publish(kTopicGameControl, ctrl.str(), n8ro::core::MessagePriority::High));
        }
    }

    if (!roundActive_ || !hasOwnPose || !mover_) {
        return;
    }

    roundElapsedS_ += dt;
    if (roundElapsedS_ >= roundLimitS_) {
        state_ = ShooterState::Timeout;
        finishRound("timeout");
        return;
    }

    const bool targetSeen = latestVision_.valid && latestVision_.seen
        && (secondsSinceVision_ <= kVisionStaleTimeoutS);

    switch (state_) {
    case ShooterState::Search: {
        if (targetSeen) {
            state_ = ShooterState::Chase;
            const GeoPoint targetPt = computeTargetPoint(
                ownPose, latestVision_.bearingDeg, latestVision_.rangeM);
            lastSeen_ = targetPt;
            hasLastSeen_ = true;
            issueGoToIfNeeded(targetPt, /*force=*/true);
            break;
        }
        if (!hasLastGoTo_ || mover_->arrived() || mover_->failed()) {
            if (mover_->failed()) {
                N8RO_LOG_WARNING("ardy-shooter: patrol go_to failed: " + mover_->lastReason(), kLogCat);
            }
            const GeoPoint& wp = patrolPoints_[patrolIndex_ % patrolPoints_.size()];
            if (issueGoToIfNeeded(wp, /*force=*/true)) {
                ++patrolIndex_;
            }
        }
        break;
    }

    case ShooterState::Chase: {
        if (!targetSeen) {
            if (hasLastSeen_) {
                state_ = ShooterState::LastSeen;
                issueGoToIfNeeded(lastSeen_, /*force=*/true);
            } else {
                state_ = ShooterState::Search;
            }
            break;
        }

        const GeoPoint targetPt = computeTargetPoint(
            ownPose, latestVision_.bearingDeg, latestVision_.rangeM);
        lastSeen_ = targetPt;
        hasLastSeen_ = true;

        const bool inAim = std::abs(latestVision_.bearingDeg) <= kFireMaxBearingDeg;
        const bool inRange = latestVision_.rangeM > 0.1 && latestVision_.rangeM <= kFireMaxRangeM;
        if (inAim && inRange && secondsSinceShot_ >= kFireCooldownS) {
            state_ = ShooterState::Fire;
            secondsSinceShot_ = 0.0;
            publishShot(latestVision_, /*hit=*/true);

            std::string entityName;
            {
                std::lock_guard<std::mutex> lock(sharedMutex_);
                entityName = ardyEntityName_;
            }
            static_cast<void>(mover_->holdPosition(
                entityName, ownPose.latDeg, ownPose.lonDeg, ownPose.altM));

            state_ = ShooterState::Hit;
            finishRound("hit");
            break;
        }

        issueGoToIfNeeded(targetPt, /*force=*/false);
        break;
    }

    case ShooterState::LastSeen: {
        if (targetSeen) {
            state_ = ShooterState::Chase;
            const GeoPoint targetPt = computeTargetPoint(
                ownPose, latestVision_.bearingDeg, latestVision_.rangeM);
            lastSeen_ = targetPt;
            hasLastSeen_ = true;
            issueGoToIfNeeded(targetPt, /*force=*/true);
            break;
        }
        if (mover_->arrived() || mover_->failed()) {
            hasLastGoTo_ = false;
            state_ = ShooterState::Search;
        }
        break;
    }

    case ShooterState::Fire:
    case ShooterState::Hit:
    case ShooterState::Timeout:
        break;
    }
}

void ShooterController::shutdown() {
    visionRx_.close();

    if (peerBus_) {
        if (escaperSubId_ != 0) {
            peerBus_->unsubscribe(escaperSubId_);
            escaperSubId_ = 0;
        }
        if (gameCtrlSubId_ != 0) {
            peerBus_->unsubscribe(gameCtrlSubId_);
            gameCtrlSubId_ = 0;
        }
        peerBus_.reset();
    }

    if (simBus_ && entityStateSubId_ != 0) {
        static_cast<void>(simBus_->unsubscribe(entityStateSubId_));
        entityStateSubId_ = 0;
    }
    mover_.reset();
    simBus_ = nullptr;
    entityManager_ = nullptr;
}

} // namespace ardy::shooter