/*
 * Persistent Native C++ Bridge for Anti Jam-Spoof Studio
 * Directly executes model/Spoof/GNSSConstellation.cpp + model/Jam modules (Groves & Kaplan equations)
 * over stdin/stdout line protocol with sub-millisecond latency per epoch.
 */
#include "GNSSConstellation.h"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

static std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 4);
    for (size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (c == '"' || c == '\\') {
            out.push_back('\\');
            out.push_back(c);
        } else if (static_cast<unsigned char>(c) >= 0x20) {
            out.push_back(c);
        }
    }
    return out;
}

static const char* constToStr(ConstellationSystem c) {
    switch (c) {
        case ConstellationSystem::GPS:     return "GPS";
        case ConstellationSystem::GLONASS: return "GLONASS";
        case ConstellationSystem::GALILEO: return "Galileo";
        case ConstellationSystem::BEIDOU:  return "BeiDou";
        default:                           return "GPS";
    }
}

static const char* signalBandLabel(GNSSSignalType s) {
    switch (s) {
        case GNSSSignalType::GPS_L1_CA:     return "L1 C/A · 1575.42 MHz";
        case GNSSSignalType::GLONASS_L1OF:  return "L1OF · 1602.00 MHz";
        case GNSSSignalType::GALILEO_E1_OS: return "E1 OS · 1575.42 MHz";
        case GNSSSignalType::BEIDOU_B1I:    return "B1I · 1561.10 MHz";
        default:                            return "L1 · 1575.42 MHz";
    }
}

static const char* visToStr(SatelliteVisualState v) {
    switch (v) {
        case SatelliteVisualState::BELOW_MASK:       return "BELOW_MASK";
        case SatelliteVisualState::OBSTRUCTED_NLOS:  return "OBSTRUCTED_NLOS";
        case SatelliteVisualState::LOCKED_HEALTHY:   return "LOCKED_HEALTHY";
        case SatelliteVisualState::LOCKED_DEGRADED:  return "LOCKED_DEGRADED";
        case SatelliteVisualState::JAMMED_LOST_LOCK: return "JAMMED_LOST_LOCK";
        default:                                     return "BELOW_MASK";
    }
}

static Eigen::Matrix3f eulerToCnb(float roll, float pitch, float yaw) {
    const float cr = std::cos(roll),  sr = std::sin(roll);
    const float cp = std::cos(pitch), sp = std::sin(pitch);
    const float cy = std::cos(yaw),   sy = std::sin(yaw);

    Eigen::Matrix3f C;
    C(0, 0) = cy * cp;
    C(0, 1) = cy * sp * sr - sy * cr;
    C(0, 2) = cy * sp * cr + sy * sr;
    C(1, 0) = sy * cp;
    C(1, 1) = sy * sp * sr + cy * cr;
    C(1, 2) = sy * sp * cr - cy * sr;
    C(2, 0) = -sp;
    C(2, 1) = cp * sr;
    C(2, 2) = cp * cr;
    return C;
}

int main() {
    std::ios::sync_with_stdio(false);
    std::cin.tie(NULL);

    GNSSConstellation engine;
    const ReceiverFrontEndConfig baseRxCfg = JammingCorrelator::createDefaultReceiverConfig(GNSSSignalType::GPS_L1_CA);
    const TrackingLoopConfig baseTrkCfg    = JammingTrackingLoop::createDefaultTrackingConfig(
        GNSSSignalType::GPS_L1_CA, ReceiverAidingMode::UNAIDED);
    const std::vector<ActiveJammerInput> emptyJammers;

    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        if (line == "QUIT") break;

        std::istringstream iss(line);
        std::string tag;
        iss >> tag;
        if (tag != "EPOCH") {
            std::cout << "{\"ok\":false,\"error\":\"bad_tag\"}\n" << std::flush;
            continue;
        }

        double lat_rad = 0.0, lon_rad = 0.0, alt_m = 0.0;
        float roll_rad = 0.0f, pitch_rad = 0.0f, yaw_rad = 0.0f;
        float mask_deg = 5.0f;
        int enGPS = 1, enGLO = 1, enGAL = 1, enBDS = 1;
        int bodyMask = 1, isb = 0, wls = 1, maxCh = 16;
        float ax = 0.0f, ay = 0.0f, az = 0.0f;
        int numSats = 0;

        iss >> lat_rad >> lon_rad >> alt_m
            >> roll_rad >> pitch_rad >> yaw_rad
            >> mask_deg
            >> enGPS >> enGLO >> enGAL >> enBDS
            >> bodyMask >> isb >> wls >> maxCh
            >> ax >> ay >> az
            >> numSats;

        std::vector<SatelliteECEFInput> sats;
        if (numSats > 0 && numSats <= 512) {
            sats.reserve(static_cast<size_t>(numSats));
            for (int i = 0; i < numSats; ++i) {
                std::string sline;
                if (!std::getline(std::cin, sline)) break;
                std::istringstream sss(sline);
                std::string stag;
                int cidx = 0, blocked = 0;
                double ex = 0.0, ey = 0.0, ez = 0.0;
                sss >> stag >> cidx >> blocked >> ex >> ey >> ez;

                std::string rest;
                std::getline(sss, rest);
                if (!rest.empty() && rest[0] == ' ') rest.erase(0, 1);

                std::string noradId = rest;
                std::string satName = rest;
                const size_t barPos = rest.find('|');
                if (barPos != std::string::npos) {
                    noradId = rest.substr(0, barPos);
                    satName = rest.substr(barPos + 1);
                }

                SatelliteECEFInput item;
                item.noradId = noradId;
                item.name    = satName;
                if (cidx == 1)      item.constellation = ConstellationSystem::GLONASS;
                else if (cidx == 2) item.constellation = ConstellationSystem::GALILEO;
                else if (cidx == 3) item.constellation = ConstellationSystem::BEIDOU;
                else                item.constellation = ConstellationSystem::GPS;
                item.r_es_e_m            = Eigen::Vector3d(ex, ey, ez);
                item.isBlockedByObstacle = (blocked != 0);
                sats.push_back(item);
            }
        }

        ConstellationConfig cfg = GNSSConstellation::createDefaultConfig();
        cfg.enableGPS               = (enGPS != 0);
        cfg.enableGLONASS           = (enGLO != 0);
        cfg.enableGalileo           = (enGAL != 0);
        cfg.enableBeiDou            = (enBDS != 0);
        cfg.elevationMask_deg       = mask_deg;
        cfg.enableBodyMasking       = (bodyMask != 0);
        cfg.solveInterSystemBias    = (isb != 0);
        cfg.useWeightedLeastSquares = (wls != 0);
        cfg.maxTrackedChannels      = maxCh;

        const Eigen::Matrix3f cn_b = eulerToCnb(roll_rad, pitch_rad, yaw_rad);
        const Eigen::Vector3f accelNed(ax, ay, az);
        const ConstellationEpochResult res = engine.evaluateFromECEF(
            lat_rad, lon_rad, alt_m, cn_b, sats,
            baseRxCfg, baseTrkCfg, emptyJammers, cfg,
            0.0f, 0.0f, &accelNed, NULL);

        int lockedByConst[4] = {0, 0, 0, 0};
        for (size_t i = 0; i < res.channels.size(); ++i) {
            if (res.channels[i].isUsedInFix) {
                const int ci = static_cast<int>(res.channels[i].constellation);
                if (ci >= 0 && ci < 4) lockedByConst[ci]++;
            }
        }

        std::ostringstream out;
        out << std::fixed << std::setprecision(4);
        out << "{\"ok\":true"
            << ",\"engine\":\"cpp-gnss-constellation\""
            << ",\"total\":" << res.totalTrackedCandidates
            << ",\"visible\":" << res.visibleCount
            << ",\"obstructed\":" << res.obstructedCount
            << ",\"locked\":" << res.lockedCount
            << ",\"constCount\":" << res.activeConstellationCount
            << ",\"lockedByConst\":{\"GPS\":" << lockedByConst[0]
            << ",\"GLONASS\":" << lockedByConst[1]
            << ",\"Galileo\":" << lockedByConst[2]
            << ",\"BeiDou\":" << lockedByConst[3] << "}"
            << ",\"fix3d\":" << (res.hasValid3DFix ? "true" : "false")
            << ",\"fixType\":" << res.px4_fix_type
            << ",\"velValid\":" << (res.px4_vel_ned_valid ? "true" : "false")
            << ",\"hdop\":" << res.hdop
            << ",\"vdop\":" << res.vdop
            << ",\"pdop\":" << res.pdop
            << ",\"gdop\":" << res.gdop
            << ",\"ndop\":" << res.ndop
            << ",\"edop\":" << res.edop
            << ",\"tdop\":" << res.tdop
            << ",\"ephTotal\":" << res.eph_total_m
            << ",\"epvTotal\":" << res.epv_total_m
            << ",\"ephExcess\":" << res.eph_excess_m
            << ",\"epvExcess\":" << res.epv_excess_m
            << ",\"channels\":[";

        bool first = true;
        for (size_t i = 0; i < res.channels.size(); ++i) {
            const SatelliteChannelStatus& ch = res.channels[i];
            if (!ch.isAboveMask) continue;
            if (!first) out << ",";
            first = false;
            out << "{\"noradId\":\"" << jsonEscape(ch.noradId) << "\""
                << ",\"name\":\"" << jsonEscape(ch.name) << "\""
                << ",\"const\":\"" << constToStr(ch.constellation) << "\""
                << ",\"band\":\"" << signalBandLabel(ch.signalType) << "\""
                << ",\"u\":[" << ch.u_as_n(0) << "," << ch.u_as_n(1) << "," << ch.u_as_n(2) << "]"
                << ",\"elev\":" << ch.elev_ned_deg
                << ",\"azim\":" << ch.azim_ned_deg
                << ",\"elevBody\":" << ch.elev_body_deg
                << ",\"rangeKm\":" << (ch.slantRange_m * 0.001f)
                << ",\"footKm\":" << ch.footprintRadius_km
                << ",\"gain\":" << ch.antennaGain_Gsv_dBic
                << ",\"cn0\":" << ch.eff_CN0_dBHz
                << ",\"sigTot\":" << ch.sigma_rho_total_m
                << ",\"used\":" << (ch.isUsedInFix ? "true" : "false")
                << ",\"vis\":\"" << visToStr(ch.visualState) << "\"}";
        }
        out << "]}\n";
        std::cout << out.str() << std::flush;
    }
    return 0;
}
