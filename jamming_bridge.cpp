/*
 * Persistent Native C++ Bridge for Anti Jam-Spoof Studio
 * Directly executes model/Jam/JammingEngine (Propagation, Correlator, TrackingLoop)
 * over stdin/stdout line protocol with sub-millisecond latency per tick.
 */
#include "JammingEngine.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

static constexpr double RAD_TO_DEG = 57.295779513082320876;
static constexpr double R_EARTH_EFF_43 = (4.0 / 3.0) * 6378137.0;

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

static double safeNum(double v) {
    return std::isfinite(v) ? v : 0.0;
}

static Eigen::Matrix3f eulerToCnb(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw), sy = std::sin(yaw);

    Eigen::Matrix3f C;
    C(0, 0) = static_cast<float>(cp * cy);
    C(0, 1) = static_cast<float>(sr * sp * cy - cr * sy);
    C(0, 2) = static_cast<float>(cr * sp * cy + sr * sy);
    C(1, 0) = static_cast<float>(cp * sy);
    C(1, 1) = static_cast<float>(sr * sp * sy + cr * cy);
    C(1, 2) = static_cast<float>(cr * sp * sy - sr * cy);
    C(2, 0) = static_cast<float>(-sp);
    C(2, 1) = static_cast<float>(sr * cp);
    C(2, 2) = static_cast<float>(cr * cp);
    return C;
}

static double computeRadioHorizon_m(float h_base_m, float h_mobile_m) {
    const double hb = std::max(0.0, static_cast<double>(h_base_m));
    const double hm = std::max(0.0, static_cast<double>(h_mobile_m));
    return std::sqrt(2.0 * R_EARTH_EFF_43 * hb) + std::sqrt(2.0 * R_EARTH_EFF_43 * hm);
}

static const char* propModelToStr(PropagationModelType m) {
    switch (m) {
        case PropagationModelType::FREE_SPACE:                 return "FREE_SPACE";
        case PropagationModelType::HATA_URBAN_SMALL_MED_CITY:  return "HATA_URBAN_SMALL_MED_CITY";
        case PropagationModelType::HATA_URBAN_LARGE_CITY:      return "HATA_URBAN_LARGE_CITY";
        case PropagationModelType::HATA_SUBURBAN:              return "HATA_SUBURBAN";
        case PropagationModelType::HATA_OPEN_AREA:             return "HATA_OPEN_AREA";
        case PropagationModelType::ERCEG_HILLY_MOD_HEAVY_TREE: return "ERCEG_HILLY_MOD_HEAVY_TREE";
        case PropagationModelType::ERCEG_HILLY_LIGHT_TREE:     return "ERCEG_HILLY_LIGHT_TREE";
        case PropagationModelType::ERCEG_FLAT_LIGHT_TREE:      return "ERCEG_FLAT_LIGHT_TREE";
        default:                                               return "FREE_SPACE";
    }
}

static PropagationModelType intToPropModel(int idx) {
    switch (idx) {
        case 0:  return PropagationModelType::FREE_SPACE;
        case 1:  return PropagationModelType::HATA_URBAN_SMALL_MED_CITY;
        case 2:  return PropagationModelType::HATA_URBAN_LARGE_CITY;
        case 3:  return PropagationModelType::HATA_SUBURBAN;
        case 4:  return PropagationModelType::HATA_OPEN_AREA;
        case 5:  return PropagationModelType::ERCEG_HILLY_MOD_HEAVY_TREE;
        case 6:  return PropagationModelType::ERCEG_HILLY_LIGHT_TREE;
        case 7:  return PropagationModelType::ERCEG_FLAT_LIGHT_TREE;
        default: return PropagationModelType::FREE_SPACE;
    }
}

static const char* lockStateToStr(TrackingLockState s) {
    switch (s) {
        case TrackingLockState::FULL_LOCK_PLL:          return "FULL_LOCK_PLL";
        case TrackingLockState::FLL_BACKUP_LOCK:        return "FLL_BACKUP_LOCK";
        case TrackingLockState::OPEN_CARRIER_AIDED_DLL: return "OPEN_CARRIER_AIDED_DLL";
        case TrackingLockState::LOST_LOCK:              return "LOST_LOCK";
        default:                                        return "LOST_LOCK";
    }
}

static GNSSSignalType intToSignalType(int idx) {
    switch (idx) {
        case 0:  return GNSSSignalType::GPS_L1_CA;
        case 1:  return GNSSSignalType::GPS_L1_PY;
        case 2:  return GNSSSignalType::GPS_L2_CL;
        case 3:  return GNSSSignalType::GPS_L5_Q5;
        case 4:  return GNSSSignalType::GPS_L1_M_TDDM;
        case 5:  return GNSSSignalType::GPS_L1C_PILOT;
        case 6:  return GNSSSignalType::GALILEO_E1_OS;
        case 7:  return GNSSSignalType::BEIDOU_B1I;
        case 8:  return GNSSSignalType::GLONASS_L1OF;
        default: return GNSSSignalType::GPS_L1_CA;
    }
}

static JammerWaveformType intToWaveform(int idx) {
    switch (idx) {
        case 0:  return JammerWaveformType::NARROWBAND_CW;
        case 1:  return JammerWaveformType::MATCHED_SPECTRUM;
        case 2:  return JammerWaveformType::WIDEBAND_BLWN_NULL;
        case 3:  return JammerWaveformType::WIDEBAND_BLWN_CUSTOM;
        case 4:  return JammerWaveformType::WIDEBAND_PULSED;
        default: return JammerWaveformType::WIDEBAND_BLWN_NULL;
    }
}

static JammerPolarization intToPolarization(int idx) {
    return (idx == 1) ? JammerPolarization::LINEAR : JammerPolarization::RHCP;
}

static ReceiverAidingMode intToAidingMode(int idx) {
    return (idx == 1) ? ReceiverAidingMode::INS_VELOCITY_AIDED : ReceiverAidingMode::UNAIDED;
}

int main() {
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);

    JammingEngine engine;
    std::vector<JammerEntity> currentJammers;

    ReceiverFrontEndConfig curRx = JammingCorrelator::createDefaultReceiverConfig(GNSSSignalType::GPS_L1_CA);
    TrackingLoopConfig curTrk = JammingTrackingLoop::createDefaultTrackingConfig(
        GNSSSignalType::GPS_L1_CA, ReceiverAidingMode::UNAIDED);
    JammingSimOptions curOpts{42u, true, true};
    engine.configure(curRx, curTrk, curOpts);

    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);
        std::string cmd;
        iss >> cmd;

        if (cmd == "QUIT") {
            break;
        }

        if (cmd == "CONFIGURE") {
            int sigTypeIdx = 0;
            float gainTowardSV = curRx.gainTowardSV_dBic;
            float antTempK = curRx.antennaNoiseTemp_K;
            float noiseFig = curRx.noiseFigure_dB;
            float implLoss = curRx.implLoss_dB;
            float feBw = curRx.frontEndBandwidth_Hz;
            float lnaSat = curRx.lnaSaturationPower_dBW;
            int enCRPA = 0;
            int crpaElems = 4;
            float crpaNull = -35.0f;
            int enPulseBlank = 0;
            int enNbExcision = 0;

            int aidingIdx = 0;
            int usePilot = 0;
            int pllOrder = 3;
            float pllBw = 15.0f;
            float pllInt = 0.01f;
            int enFll = 1;
            float fllBw = 2.0f;
            float fllInt = 0.005f;
            int useCohDll = 1;
            float dllBw = 0.1f;
            float dllInt = 0.02f;
            float corrSpacing = 1.0f;
            float hdop = 1.2f;
            float vdop = 2.0f;

            unsigned int seed = 42u;
            int reportDegraded = 1;
            int zeroVelOpenCarrier = 1;

            iss >> sigTypeIdx >> gainTowardSV >> antTempK >> noiseFig >> implLoss >> feBw >> lnaSat
                >> enCRPA >> crpaElems >> crpaNull >> enPulseBlank >> enNbExcision
                >> aidingIdx >> usePilot >> pllOrder >> pllBw >> pllInt
                >> enFll >> fllBw >> fllInt >> useCohDll >> dllBw >> dllInt >> corrSpacing
                >> hdop >> vdop >> seed >> reportDegraded >> zeroVelOpenCarrier;

            if (iss.fail()) {
                std::cout << "{\"ok\":false,\"error\":\"invalid_configure_args\"}\n" << std::flush;
                continue;
            }

            const GNSSSignalType sigType = intToSignalType(sigTypeIdx);
            const ReceiverAidingMode aidMode = intToAidingMode(aidingIdx);

            curRx = JammingCorrelator::createDefaultReceiverConfig(sigType);
            curRx.gainTowardSV_dBic = gainTowardSV;
            curRx.antennaNoiseTemp_K = antTempK;
            curRx.noiseFigure_dB = noiseFig;
            curRx.implLoss_dB = implLoss;
            curRx.frontEndBandwidth_Hz = feBw;
            curRx.lnaSaturationPower_dBW = lnaSat;
            curRx.enableCRPA = (enCRPA != 0);
            curRx.crpaNumElements = std::max(1, crpaElems);
            curRx.crpaNullDepth_dB = crpaNull;
            curRx.enablePulseBlanking = (enPulseBlank != 0);
            curRx.enableNarrowbandExcision = (enNbExcision != 0);

            curTrk = JammingTrackingLoop::createDefaultTrackingConfig(sigType, aidMode);
            curTrk.usePilotChannel = (usePilot != 0);
            curTrk.pllOrder = (pllOrder == 2) ? 2 : 3;
            curTrk.pllBandwidth_Hz = pllBw;
            curTrk.pllIntegrationTime_s = pllInt;
            curTrk.enableFLLBackup = (enFll != 0);
            curTrk.fllBandwidth_Hz = fllBw;
            curTrk.fllIntegrationTime_s = fllInt;
            curTrk.useCoherentDLL = (useCohDll != 0);
            curTrk.dllBandwidth_Hz = dllBw;
            curTrk.dllIntegrationTime_s = dllInt;
            curTrk.correlatorSpacing_chips = corrSpacing;
            curTrk.hdop = hdop;
            curTrk.vdop = vdop;

            curOpts.randomSeed = seed;
            curOpts.reportDegradedAccuracy = (reportDegraded != 0);
            curOpts.zeroVelocityOnOpenCarrier = (zeroVelOpenCarrier != 0);

            engine.configure(curRx, curTrk, curOpts);
            std::cout << "{\"ok\":true}\n" << std::flush;
            continue;
        }

        if (cmd == "SET_JAMMERS") {
            int count = 0;
            iss >> count;
            if (count < 0) count = 0;
            std::vector<JammerEntity> next;
            next.reserve(static_cast<size_t>(count));

            for (int i = 0; i < count; ++i) {
                std::string jline;
                if (!std::getline(std::cin, jline)) break;
                std::istringstream jss(jline);
                std::string jcmd;
                jss >> jcmd;
                if (jcmd != "JAMMER") continue;

                int enabled = 1, propModelIdx = 0, vegInLeaf = 1;
                int numFloors = 0, numIntWalls = 0, waveformIdx = 2, polIdx = 0;
                double start_s = 0.0, end_s = 3600.0;
                double lat_rad = 0.0, lon_rad = 0.0, alt_m = 0.0;
                float freq_MHz = 1575.42f, txPower_W = 1.0f, txGain_dBic = 0.0f, baseH_m = 2.0f;
                float vegDepth_m = 0.0f, roofLoss_dB = 0.0f, floorLoss_dB = 0.0f;
                float extWallLoss_dB = 0.0f, intWallLoss_dB = 0.0f;
                float customBw_Hz = 2.046e6f, pulseDuty = 0.5f;

                jss >> enabled >> start_s >> end_s >> lat_rad >> lon_rad >> alt_m
                    >> freq_MHz >> txPower_W >> txGain_dBic >> baseH_m
                    >> propModelIdx >> vegDepth_m >> vegInLeaf
                    >> roofLoss_dB >> numFloors >> floorLoss_dB
                    >> extWallLoss_dB >> numIntWalls >> intWallLoss_dB
                    >> waveformIdx >> polIdx >> customBw_Hz >> pulseDuty;

                std::string id;
                std::getline(jss, id);
                const size_t first = id.find_first_not_of(" \t\r\n");
                if (first != std::string::npos) id = id.substr(first);
                else id = "Jammer_" + std::to_string(i + 1);

                JammerEntity ent{};
                ent.id = id;
                ent.propCfg.isEnabled = (enabled != 0);
                ent.propCfg.startTime_s = start_s;
                ent.propCfg.endTime_s = end_s;
                ent.propCfg.L_j = lat_rad;
                ent.propCfg.lambda_j = lon_rad;
                ent.propCfg.h_j = alt_m;
                ent.propCfg.freq_MHz = freq_MHz;
                ent.propCfg.transmitPower_W = txPower_W;
                ent.propCfg.antennaGain_dBic = txGain_dBic;
                ent.propCfg.baseHeightAGL_m = baseH_m;
                ent.propCfg.propModel = intToPropModel(propModelIdx);
                ent.propCfg.vegetationDepth_m = vegDepth_m;
                ent.propCfg.isVegetationInLeaf = (vegInLeaf != 0);
                ent.propCfg.roofLoss_dB = roofLoss_dB;
                ent.propCfg.numFloorsPenetrated = numFloors;
                ent.propCfg.floorLoss_dB = floorLoss_dB;
                ent.propCfg.exteriorWallLoss_dB = extWallLoss_dB;
                ent.propCfg.numInteriorWalls = numIntWalls;
                ent.propCfg.interiorWallLoss_dB = intWallLoss_dB;

                ent.sigCfg.waveform = intToWaveform(waveformIdx);
                ent.sigCfg.polarization = intToPolarization(polIdx);
                ent.sigCfg.customBandwidth_Hz = customBw_Hz;
                ent.sigCfg.pulseDutyCycle = pulseDuty;

                next.push_back(ent);
            }

            currentJammers = std::move(next);
            engine.setJammers(currentJammers);
            std::cout << "{\"ok\":true,\"jammerCount\":" << currentJammers.size() << "}\n" << std::flush;
            continue;
        }

        if (cmd == "THREAT_RADIUS") {
            float nomMobileH_m = 50.0f;
            float nomElev_deg = 5.0f;
            float targetCN0_dBHz = -1.0f;
            iss >> nomMobileH_m >> nomElev_deg >> targetCN0_dBHz;

            std::ostringstream out;
            out << std::fixed << std::setprecision(2);
            out << "{\"ok\":true,\"radii\":[";
            for (size_t i = 0; i < currentJammers.size(); ++i) {
                if (i > 0) out << ",";
                const auto& j = currentJammers[i];
                const double r = safeNum(engine.computeThreatRadius_m(j, nomMobileH_m, nomElev_deg, targetCN0_dBHz));
                const double horiz = safeNum(computeRadioHorizon_m(j.propCfg.baseHeightAGL_m, nomMobileH_m));
                out << "{\"id\":\"" << jsonEscape(j.id) << "\""
                    << ",\"propModel\":\"" << propModelToStr(j.propCfg.propModel) << "\""
                    << ",\"threatRadius_m\":" << r
                    << ",\"radioHorizon_m\":" << horiz
                    << "}";
            }
            out << "]}\n";
            std::cout << out.str() << std::flush;
            continue;
        }

        if (cmd == "STEP") {
            double missionTime_s = 0.0, lat_rad = 0.0, lon_rad = 0.0, alt_m = 0.0;
            float heightAGL_m = 0.0f;
            double roll_rad = 0.0, pitch_rad = 0.0, yaw_rad = 0.0;
            float losAccel = 0.0f, losJerk = 0.0f;
            double timestamp_us = 0.0;
            float vn = 0.0f, ve = 0.0f, vd = 0.0f;
            float eph = 2.0f, epv = 4.0f, s_var = 0.2f;
            int fix_type = 3, vel_valid = 1, sats_used = 12;

            iss >> missionTime_s >> lat_rad >> lon_rad >> alt_m >> heightAGL_m
                >> roll_rad >> pitch_rad >> yaw_rad >> losAccel >> losJerk
                >> timestamp_us >> vn >> ve >> vd >> eph >> epv >> s_var
                >> fix_type >> vel_valid >> sats_used;

            if (iss.fail()) {
                std::cout << "{\"ok\":false,\"error\":\"invalid_step_args\"}\n" << std::flush;
                continue;
            }

            VehicleKinematicsInput veh{};
            veh.missionTime_s = missionTime_s;
            veh.lat_rad = lat_rad;
            veh.lon_rad = lon_rad;
            veh.alt_m = alt_m;
            veh.heightAGL_m = heightAGL_m;
            veh.cn_b = eulerToCnb(roll_rad, pitch_rad, yaw_rad);
            veh.losAccel_m_s2 = losAccel;
            veh.losJerk_m_s3 = losJerk;

            GNSSObservationPacket clean{};
            clean.timestamp_us = timestamp_us;
            clean.lat_rad = lat_rad;
            clean.lon_rad = lon_rad;
            clean.alt_m = alt_m;
            clean.vn = vn;
            clean.ve = ve;
            clean.vd = vd;
            clean.eph = eph;
            clean.epv = epv;
            clean.s_variance = s_var;
            clean.fix_type = fix_type;
            clean.vel_ned_valid = (vel_valid != 0);
            clean.satellites_used = sats_used;

            const JammingStepOutput stepOut = engine.step(veh, clean);
            const auto& g = stepOut.jammedGps;
            const auto& c = stepOut.corrResult;
            const auto& t = stepOut.trkResult;

            std::ostringstream out;
            out << std::fixed;
            out << "{\"ok\":true";

            // jammedGps
            out << ",\"jammedGps\":{"
                << "\"latDeg\":" << std::setprecision(8) << safeNum(g.lat_rad * RAD_TO_DEG)
                << ",\"lonDeg\":" << safeNum(g.lon_rad * RAD_TO_DEG)
                << ",\"altMsl\":" << std::setprecision(3) << safeNum(g.alt_m)
                << ",\"vn\":" << std::setprecision(4) << safeNum(g.vn)
                << ",\"ve\":" << safeNum(g.ve)
                << ",\"vd\":" << safeNum(g.vd)
                << ",\"eph\":" << std::setprecision(3) << safeNum(g.eph)
                << ",\"epv\":" << safeNum(g.epv)
                << ",\"s_variance\":" << safeNum(g.s_variance)
                << ",\"fix_type\":" << g.fix_type
                << ",\"vel_ned_valid\":" << (g.vel_ned_valid ? "true" : "false")
                << ",\"satellites_used\":" << g.satellites_used
                << "}";

            // correlator
            out << std::setprecision(3);
            out << ",\"correlator\":{"
                << "\"unjammed_CN0_dBHz\":" << safeNum(c.unjammed_CN0_dBHz)
                << ",\"effective_CN0_dBHz\":" << safeNum(c.effective_CN0_dBHz)
                << ",\"total_JS_dB\":" << safeNum(c.total_JS_dB)
                << ",\"total_Ci_Cs_dB\":" << safeNum(c.total_Ci_Cs_dB)
                << ",\"activeJammerCount\":" << c.activeJammerCount
                << ",\"crpaNulledCount\":" << c.crpaNulledCount
                << ",\"isFrontEndSaturated\":" << (c.isFrontEndSaturated ? "true" : "false")
                << ",\"isCWLeakthroughRisk\":" << (c.isCWLeakthroughRisk ? "true" : "false")
                << ",\"N0_dBW_Hz\":" << safeNum(c.N0_dBW_Hz)
                << ",\"T_receiver_K\":" << safeNum(c.T_receiver_K)
                << "}";

            // tracking
            out << ",\"tracking\":{"
                << "\"lockState\":\"" << lockStateToStr(t.lockState) << "\""
                << ",\"px4_fix_type\":" << t.px4_fix_type
                << ",\"px4_vel_ned_valid\":" << (t.px4_vel_ned_valid ? "true" : "false")
                << ",\"isPLLLocked\":" << (t.isPLLLocked ? "true" : "false")
                << ",\"isFLLLocked\":" << (t.isFLLLocked ? "true" : "false")
                << ",\"isDLLLocked\":" << (t.isDLLLocked ? "true" : "false")
                << ",\"total_PLL_1sig_deg\":" << safeNum(t.total_PLL_1sig_deg)
                << ",\"pllThreshold_1sig_deg\":" << safeNum(t.pllThreshold_1sig_deg)
                << ",\"sigma_tFLL_Hz\":" << std::setprecision(4) << safeNum(t.sigma_tFLL_Hz)
                << ",\"fllThreshold_3sig_Hz\":" << safeNum(t.fllThreshold_3sig_Hz)
                << ",\"sigma_tDLL_chips\":" << safeNum(t.sigma_tDLL_chips)
                << ",\"dllThreshold_3sig_chips\":" << safeNum(t.dllThreshold_3sig_chips)
                << ",\"sigma_rho_excess_m\":" << std::setprecision(3) << safeNum(t.sigma_rho_excess_m)
                << ",\"sigma_rhodot_excess_m_s\":" << safeNum(t.sigma_rhodot_excess_m_s)
                << ",\"eph_excess_m\":" << safeNum(t.eph_excess_m)
                << ",\"epv_excess_m\":" << safeNum(t.epv_excess_m)
                << ",\"s_var_excess_m_s\":" << safeNum(t.s_var_excess_m_s)
                << ",\"sigma_pos_excess_ned_m\":["
                    << safeNum(t.sigma_pos_excess_ned_m.x()) << ","
                    << safeNum(t.sigma_pos_excess_ned_m.y()) << ","
                    << safeNum(t.sigma_pos_excess_ned_m.z()) << "]"
                << ",\"sigma_vel_excess_ned_m_s\":["
                    << safeNum(t.sigma_vel_excess_ned_m_s.x()) << ","
                    << safeNum(t.sigma_vel_excess_ned_m_s.y()) << ","
                    << safeNum(t.sigma_vel_excess_ned_m_s.z()) << "]"
                << "}";

            // propagations
            out << ",\"propagations\":[";
            for (size_t i = 0; i < stepOut.propResults.size(); ++i) {
                if (i > 0) out << ",";
                const auto& pr = stepOut.propResults[i];
                const std::string jid = (i < currentJammers.size())
                    ? currentJammers[i].id
                    : ("Jammer_" + std::to_string(i + 1));
                out << "{\"id\":\"" << jsonEscape(jid) << "\""
                    << ",\"isJammerActive\":" << (pr.isJammerActive ? "true" : "false")
                    << ",\"isBeyondHorizon\":" << (pr.isBeyondHorizon ? "true" : "false")
                    << ",\"jammerFreq_MHz\":" << std::setprecision(3) << safeNum(pr.jammerFreq_MHz)
                    << ",\"slantRange_m\":" << std::setprecision(2) << safeNum(pr.slantRange_m)
                    << ",\"elevNedDeg\":" << std::setprecision(3) << safeNum(pr.elevAngle_ned_rad * RAD_TO_DEG)
                    << ",\"azimNedDeg\":" << safeNum(pr.azimAngle_ned_rad * RAD_TO_DEG)
                    << ",\"elevBodyDeg\":" << safeNum(pr.elevAngle_body_rad * RAD_TO_DEG)
                    << ",\"azimBodyDeg\":" << safeNum(pr.azimAngle_body_rad * RAD_TO_DEG)
                    << ",\"eirp_dBW\":" << safeNum(pr.eirp_dBW)
                    << ",\"pathLoss_dB\":" << safeNum(pr.pathLoss_dB)
                    << ",\"blockageLoss_dB\":" << safeNum(pr.blockageLoss_dB)
                    << ",\"incidentPower_Jr_dBW\":" << safeNum(pr.incidentPower_Jr_dBW)
                    << ",\"r_bj_n\":["
                        << std::setprecision(2)
                        << safeNum(pr.r_bj_n.x()) << ","
                        << safeNum(pr.r_bj_n.y()) << ","
                        << safeNum(pr.r_bj_n.z()) << "]"
                    << "}";
            }
            out << "]";

            // injected noise vectors
            out << std::setprecision(4);
            out << ",\"injectedPosNoise_ned_m\":["
                << safeNum(stepOut.injectedPosNoise_ned_m.x()) << ","
                << safeNum(stepOut.injectedPosNoise_ned_m.y()) << ","
                << safeNum(stepOut.injectedPosNoise_ned_m.z()) << "]";
            out << ",\"injectedVelNoise_ned_m_s\":["
                << safeNum(stepOut.injectedVelNoise_ned_m_s.x()) << ","
                << safeNum(stepOut.injectedVelNoise_ned_m_s.y()) << ","
                << safeNum(stepOut.injectedVelNoise_ned_m_s.z()) << "]";

            out << "}\n";
            std::cout << out.str() << std::flush;
            continue;
        }

        std::cout << "{\"ok\":false,\"error\":\"unknown_command\"}\n" << std::flush;
    }

    return 0;
}
