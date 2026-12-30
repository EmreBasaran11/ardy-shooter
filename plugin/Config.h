#pragma once

#include <array>
#include <cstdint>

namespace ardy::shooter {

// Laboratuvardaki sabit N8RO kurulum yolu (kodda yalnizca burada tanimlanir)
inline constexpr const char* kN8roRoot = "C:\\N8RO";

// Yerel OpenCV -> Plugin UDP portu
inline constexpr const char* kVisionBindHost = "127.0.0.1";
inline constexpr std::uint16_t kVisionUdpPort = 47010;

// Iki bilgisayar arasi TCP mesaj veriyolu (arkadasin gelince karsi IP'yi gir)
// Tek basina yerel testte kPeerConnectAddress bos birakilabilir.
inline constexpr const char* kPeerSenderId = "ardy-shooter";
inline constexpr const char* kPeerBindAddress = "tcp://0.0.0.0:47000";
inline constexpr const char* kPeerConnectAddress = ""; // Ornek: "tcp://192.168.1.25:47000"

// Mesaj sozlesmesi konu adlari (sinif standardi)
inline constexpr const char* kTopicShooterState = "ardy/shooter/state";
inline constexpr const char* kTopicEscaperState = "ardy/escaper/state";
inline constexpr const char* kTopicShooterShot  = "ardy/shooter/shot";
inline constexpr const char* kTopicGameControl  = "game/control";

// Sahnede Escaper'i temsil eden vekil (proxy) varlik adi
inline constexpr const char* kOpponentProxyEntityName = "EscaperProxy";

// Oyun kurallari
inline constexpr double kStatePublishIntervalS   = 0.1;   // 10 Hz
inline constexpr double kVisionStaleTimeoutS     = 1.0;   // 1 sn tespit gelmezse kayip say
inline constexpr double kWaypointMinIntervalS    = 1.0;   // En cok saniyede 1 go_to
inline constexpr double kWaypointMinMoveM        = 1.5;   // Hedef 2 m'den fazla kayarsa guncelle
inline constexpr double kFireMaxBearingDeg       = 5.0;   // +/- 5 derece
inline constexpr double kFireMaxRangeM           = 15.0;  // 15 metre ve alti
inline constexpr double kFireCooldownS           = 1.0;   // Iki atis arasi en az 1 sn
inline constexpr double kDefaultRoundDurationS   = 300.0; // 5 dakika

// Devriye yari capi (metre)
inline constexpr double kPatrolRadiusM = 6.0;

// 3B ortam sinirlari (0.0 iken sinirlama kapalidir; GLB sahne koordinati kesinlesince doldurulur)
inline constexpr double kArenaMinLatDeg = 40.139865;
inline constexpr double kArenaMaxLatDeg = 40.140135;
inline constexpr double kArenaMinLonDeg = 33.069563;
inline constexpr double kArenaMaxLonDeg = 33.069917;

// Kosum ve atis kayit dosyasi
inline constexpr const char* kRunLogPath = "C:\\N8RO\\logs\\shooter_runs.csv";

} // namespace ardy::shooter