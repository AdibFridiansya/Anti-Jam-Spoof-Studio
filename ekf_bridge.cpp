#ifndef EIGEN_DONT_VECTORIZE
#define EIGEN_DONT_VECTORIZE
#endif

#ifndef EIGEN_DISABLE_UNALIGNED_ARRAY_ASSERT
#define EIGEN_DISABLE_UNALIGNED_ARRAY_ASSERT
#endif

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "../core/ExtendedKF.h"
#include "../core/IMUPreProcessing.h"
#include "../core/INSMechanization.h"
#include "../sim/SensorReader.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

inline double finiteOr(double v, double fallback = 0.0) {
    return std::isfinite(v) ? v : fallback;
}

inline double deg2rad(double d) { return d * (M_PI / 180.0); }
inline double rad2deg(double r) { return r * (180.0 / M_PI); }

static double wrapAnglePi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

static Eigen::Matrix3f eulerToDcm(float roll_rad, float pitch_rad, float yaw_rad) {
    Eigen::AngleAxisf r(roll_rad, Eigen::Vector3f::UnitX());
    Eigen::AngleAxisf p(pitch_rad, Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf y(yaw_rad, Eigen::Vector3f::UnitZ());
    return (y * p * r).toRotationMatrix();
}

static Eigen::Vector3f wgs84Gravity(double lat_rad, double h_m) {
    const double sin_L = std::sin(lat_rad);
    const double sin_L2 = sin_L * sin_L;
    const double g0 = 9.7803253359;
    const double num = g0 * (1.0 + 0.00193185265241 * sin_L2);
    const double denom = std::sqrt(1.0 - INSMechanization::E_SQR * sin_L2);
    const double gamma = num / denom;
    const double g = gamma * (1.0 - (2.0 / INSMechanization::R_0) * h_m);
    return Eigen::Vector3f(0.0f, 0.0f, static_cast<float>(g));
}

static Eigen::Matrix3f omegaIeNed(double lat_rad) {
    const float w_sin = INSMechanization::W_IE * static_cast<float>(std::sin(lat_rad));
    const float w_cos = INSMechanization::W_IE * static_cast<float>(std::cos(lat_rad));
    Eigen::Matrix3f m;
    m << 0.0f, w_sin, 0.0f,
        -w_sin, 0.0f, -w_cos,
         0.0f, w_cos, 0.0f;
    return m;
}

static Eigen::Matrix3f omegaEnNed(const Eigen::Vector3f& v, double lat_rad, double h_m,
                                  double rn, double re) {
    const float wx = static_cast<float>(static_cast<double>(v(1)) / (re + h_m));
    const float wy = static_cast<float>(-static_cast<double>(v(0)) / (rn + h_m));
    const float wz = static_cast<float>(-static_cast<double>(v(1)) * std::tan(lat_rad) / (re + h_m));
    Eigen::Matrix3f m;
    m << 0.0f, -wz, wy,
         wz, 0.0f, -wx,
        -wy, wx, 0.0f;
    return m;
}

struct EkfSample {
    double t;
    double lat_deg;
    double lon_deg;
    double height_m;
    float vN;
    float vE;
    float vD;
};

struct GnssSample {
    double t;
    double lat_deg;
    double lon_deg;
    double height_m;
    float vN;
    float vE;
    float vD;
    float eph;
    float epv;
};

struct SummaryStats {
    double duration_s = 0.0;
    int imuSamples = 0;
    int gnssUpdates = 0;
    double rmseHoriz_m = 0.0;
    double rmseAlt_m = 0.0;
    double rmseVn_ms = 0.0;
    double rmseVe_ms = 0.0;
    double rmseVd_ms = 0.0;
    double meanEph_m = 0.0;
    double meanEpv_m = 0.0;
    std::string sourceLabel;
};

struct GPSDataPacket {
    double timestamp; // usec
    double lat_rad;
    double lon_rad;
    double alt_m;
    float vn;
    float ve;
    float vd;
    float eph;
    float epv;
    float s_variance;
    int fix_type;
    bool vel_ned_valid;
    bool has_dynamic_acc;
    bool isValid;
};

class GPSReader {
public:
    explicit GPSReader(const std::string& path) : filename(path) {}
    ~GPSReader() {
        if (file.is_open()) file.close();
    }

    bool initialize() {
        file.open(filename);
        if (!file.is_open()) return false;
        std::string headerLine;
        if (!std::getline(file, headerLine)) return false;
        headerLine.erase(std::remove(headerLine.begin(), headerLine.end(), '\r'), headerLine.end());
        headerLine.erase(std::remove(headerLine.begin(), headerLine.end(), '\n'), headerLine.end());

        std::stringstream ss(headerLine);
        std::string col;
        int index = 0;
        while (std::getline(ss, col, ',')) {
            col.erase(std::remove(col.begin(), col.end(), '\"'), col.end());
            if (col == "timestamp") idx_time = index;
            else if (col == "latitude_deg") { idx_lat = index; is_lat_scaled_int = false; }
            else if (col == "lat") { idx_lat = index; is_lat_scaled_int = true; }
            else if (col == "longitude_deg") { idx_lon = index; is_lon_scaled_int = false; }
            else if (col == "lon") { idx_lon = index; is_lon_scaled_int = true; }
            else if (col == "altitude_ellipsoid_m") { idx_alt = index; is_alt_scaled_mm = false; }
            else if (col == "altitude_msl_m" && idx_alt == -1) { idx_alt = index; is_alt_scaled_mm = false; }
            else if (col == "alt_ellipsoid" && idx_alt == -1) { idx_alt = index; is_alt_scaled_mm = true; }
            else if (col == "alt" && idx_alt == -1) { idx_alt = index; is_alt_scaled_mm = true; }
            else if (col == "vel_n_m_s") idx_vn = index;
            else if (col == "vel_e_m_s") idx_ve = index;
            else if (col == "vel_d_m_s") idx_vd = index;
            else if (col == "eph") idx_eph = index;
            else if (col == "epv") idx_epv = index;
            else if (col == "s_variance_m_s") idx_s_var = index;
            else if (col == "fix_type") idx_fix_type = index;
            else if (col == "vel_ned_valid") idx_vel_valid = index;
            index++;
        }

        return !(idx_time == -1 || idx_lat == -1 || idx_lon == -1 || idx_alt == -1 ||
                 idx_vn == -1 || idx_ve == -1 || idx_vd == -1);
    }

    GPSDataPacket readNext() {
        GPSDataPacket pkt = {};
        pkt.isValid = false;
        pkt.fix_type = 3;
        pkt.vel_ned_valid = true;
        pkt.has_dynamic_acc = false;

        std::string line;
        if (!std::getline(file, line)) return pkt;
        line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
        line.erase(std::remove(line.begin(), line.end(), '\n'), line.end());
        if (line.empty()) return pkt;

        std::stringstream ss(line);
        std::string val;
        std::vector<std::string> row;
        while (std::getline(ss, val, ',')) row.push_back(val);

        const int req_max = std::max({idx_time, idx_lat, idx_lon, idx_alt, idx_vn, idx_ve, idx_vd});
        if (static_cast<int>(row.size()) <= req_max) return pkt;

        try {
            pkt.timestamp = std::stod(row[idx_time]);
            double raw_lat = std::stod(row[idx_lat]);
            double raw_lon = std::stod(row[idx_lon]);
            double raw_alt = std::stod(row[idx_alt]);

            if (is_lat_scaled_int || std::abs(raw_lat) > 90.0) raw_lat *= 1.0e-7;
            if (is_lon_scaled_int || std::abs(raw_lon) > 180.0) raw_lon *= 1.0e-7;
            if (is_alt_scaled_mm) raw_alt *= 1.0e-3;

            pkt.lat_rad = deg2rad(raw_lat);
            pkt.lon_rad = deg2rad(raw_lon);
            pkt.alt_m = raw_alt;

            pkt.vn = std::stof(row[idx_vn]);
            pkt.ve = std::stof(row[idx_ve]);
            pkt.vd = std::stof(row[idx_vd]);

            if (idx_eph >= 0 && idx_epv >= 0 && idx_s_var >= 0 &&
                static_cast<int>(row.size()) > std::max({idx_eph, idx_epv, idx_s_var})) {
                pkt.eph = std::stof(row[idx_eph]);
                pkt.epv = std::stof(row[idx_epv]);
                pkt.s_variance = std::stof(row[idx_s_var]);
                pkt.has_dynamic_acc = std::isfinite(pkt.eph) &&
                                      std::isfinite(pkt.epv) &&
                                      std::isfinite(pkt.s_variance);
            }
            if (idx_fix_type >= 0 && static_cast<int>(row.size()) > idx_fix_type) {
                pkt.fix_type = std::stoi(row[idx_fix_type]);
            }
            if (idx_vel_valid >= 0 && static_cast<int>(row.size()) > idx_vel_valid) {
                pkt.vel_ned_valid = (std::stoi(row[idx_vel_valid]) != 0);
            }
            pkt.isValid = true;
        } catch (...) {
            pkt.isValid = false;
        }
        return pkt;
    }

private:
    std::string filename;
    std::ifstream file;
    int idx_time = -1, idx_lat = -1, idx_lon = -1, idx_alt = -1;
    int idx_vn = -1, idx_ve = -1, idx_vd = -1;
    int idx_eph = -1, idx_epv = -1, idx_s_var = -1;
    int idx_fix_type = -1, idx_vel_valid = -1;
    bool is_lat_scaled_int = false;
    bool is_lon_scaled_int = false;
    bool is_alt_scaled_mm = false;
};

static bool loadInitialAttitudeFromCSV(const std::string& path,
                                       float& roll_rad, float& pitch_rad, float& yaw_rad) {
    std::ifstream file(path);
    if (!file.is_open()) return false;
    std::string headerLine;
    if (!std::getline(file, headerLine)) return false;
    headerLine.erase(std::remove(headerLine.begin(), headerLine.end(), '\r'), headerLine.end());
    headerLine.erase(std::remove(headerLine.begin(), headerLine.end(), '\n'), headerLine.end());

    int idx_q[4] = {-1, -1, -1, -1};
    std::stringstream ssHeader(headerLine);
    std::string col;
    int idx = 0;
    while (std::getline(ssHeader, col, ',')) {
        col.erase(std::remove(col.begin(), col.end(), '\"'), col.end());
        if (col == "q[0]") idx_q[0] = idx;
        else if (col == "q[1]") idx_q[1] = idx;
        else if (col == "q[2]") idx_q[2] = idx;
        else if (col == "q[3]") idx_q[3] = idx;
        idx++;
    }
    if (idx_q[0] == -1 || idx_q[1] == -1 || idx_q[2] == -1 || idx_q[3] == -1) return false;

    std::string dataLine;
    if (!std::getline(file, dataLine)) return false;
    dataLine.erase(std::remove(dataLine.begin(), dataLine.end(), '\r'), dataLine.end());
    dataLine.erase(std::remove(dataLine.begin(), dataLine.end(), '\n'), dataLine.end());

    std::stringstream ssData(dataLine);
    std::string val;
    std::vector<std::string> row;
    while (std::getline(ssData, val, ',')) row.push_back(val);

    const int max_q = std::max({idx_q[0], idx_q[1], idx_q[2], idx_q[3]});
    if (static_cast<int>(row.size()) <= max_q) return false;

    try {
        const double q0 = std::stod(row[idx_q[0]]);
        const double q1 = std::stod(row[idx_q[1]]);
        const double q2 = std::stod(row[idx_q[2]]);
        const double q3 = std::stod(row[idx_q[3]]);
        roll_rad = static_cast<float>(std::atan2(2.0 * (q0 * q1 + q2 * q3),
                                                 1.0 - 2.0 * (q1 * q1 + q2 * q2)));
        const double sin_p = std::max(-1.0, std::min(2.0 * (q0 * q2 - q3 * q1), 1.0));
        pitch_rad = static_cast<float>(std::asin(sin_p));
        yaw_rad = static_cast<float>(std::atan2(2.0 * (q0 * q3 + q1 * q2),
                                                1.0 - 2.0 * (q2 * q2 + q3 * q3)));
        return true;
    } catch (...) {
        return false;
    }
}

static void initStandardEkf(ExtendedKF& ekf, float nom_pos, float nom_alt, float nom_vel) {
    Eigen::Matrix<float, 15, 15> P0 = Eigen::Matrix<float, 15, 15>::Zero();
    P0.block<3, 3>(0, 0) = Eigen::Matrix3f::Identity() * (1.0f * 1.0f);
    P0.block<3, 3>(3, 3) = Eigen::Matrix3f::Identity() * (0.2f * 0.2f);
    P0.block<3, 3>(6, 6) = Eigen::Matrix3f::Identity() * (0.01745f * 0.01745f);
    P0.block<3, 3>(9, 9) = Eigen::Matrix3f::Identity() * (0.05f * 0.05f);
    P0.block<3, 3>(12, 12) = Eigen::Matrix3f::Identity() * (0.005f * 0.005f);

    const float Sa_psd = 0.05f * 0.05f;
    const float Sg_psd = 0.005f * 0.005f;
    const float Sba_psd = 0.0001f * 0.0001f;
    const float Sbg_psd = 0.00001f * 0.00001f;
    ekf.setProcessNoisePSD(Sa_psd, Sg_psd, Sba_psd, Sbg_psd);
    ekf.setBiasCorrelationTimes(0.0f, 0.0f);

    Eigen::Matrix<float, 6, 6> R_init = Eigen::Matrix<float, 6, 6>::Zero();
    R_init(0, 0) = nom_pos * nom_pos;
    R_init(1, 1) = nom_pos * nom_pos;
    R_init(2, 2) = nom_alt * nom_alt;
    R_init(3, 3) = nom_vel * nom_vel;
    R_init(4, 4) = nom_vel * nom_vel;
    R_init(5, 5) = (nom_vel * 1.5f) * (nom_vel * 1.5f);
    ekf.initialize(P0, R_init);
}

template <typename T>
static std::vector<T> downsampleEven(const std::vector<T>& src, size_t maxPts) {
    if (src.size() <= maxPts || maxPts < 2) return src;
    std::vector<T> out;
    out.reserve(maxPts);
    const double step = static_cast<double>(src.size() - 1) / static_cast<double>(maxPts - 1);
    for (size_t i = 0; i < maxPts; ++i) {
        size_t idx = (i == maxPts - 1)
                         ? (src.size() - 1)
                         : static_cast<size_t>(std::llround(static_cast<double>(i) * step));
        if (idx >= src.size()) idx = src.size() - 1;
        out.push_back(src[idx]);
    }
    return out;
}

static std::string escapeJson(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '\"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out += c;
    }
    return out;
}

static void printArrayHeader(std::ostream& os, const char* key, bool first = false) {
    if (!first) os << ',';
    os << '\"' << key << "\":[";
}

static void emitJsonResult(const std::string& mode,
                           const std::vector<EkfSample>& ekfAll,
                           const std::vector<GnssSample>& gnssAll,
                           const SummaryStats& stats) {
    const auto ekf = downsampleEven(ekfAll, 500);
    const auto gnss = downsampleEven(gnssAll, 500);

    std::ostringstream os;
    os << std::fixed;
    os << "{\"ok\":true,\"mode\":\"" << escapeJson(mode) << "\",\"ekf\":{";

    printArrayHeader(os, "t", true);
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(ekf[i].t); }
    os << ']';

    printArrayHeader(os, "lat");
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(7) << finiteOr(ekf[i].lat_deg); }
    os << ']';

    printArrayHeader(os, "lon");
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(7) << finiteOr(ekf[i].lon_deg); }
    os << ']';

    printArrayHeader(os, "height");
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(ekf[i].height_m); }
    os << ']';

    printArrayHeader(os, "vN");
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(ekf[i].vN); }
    os << ']';

    printArrayHeader(os, "vE");
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(ekf[i].vE); }
    os << ']';

    printArrayHeader(os, "vD");
    for (size_t i = 0; i < ekf.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(ekf[i].vD); }
    os << "]},\"gnss\":{";

    printArrayHeader(os, "t", true);
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(gnss[i].t); }
    os << ']';

    printArrayHeader(os, "lat");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(7) << finiteOr(gnss[i].lat_deg); }
    os << ']';

    printArrayHeader(os, "lon");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(7) << finiteOr(gnss[i].lon_deg); }
    os << ']';

    printArrayHeader(os, "height");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(gnss[i].height_m); }
    os << ']';

    printArrayHeader(os, "vN");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(gnss[i].vN); }
    os << ']';

    printArrayHeader(os, "vE");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(gnss[i].vE); }
    os << ']';

    printArrayHeader(os, "vD");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(3) << finiteOr(gnss[i].vD); }
    os << ']';

    printArrayHeader(os, "eph");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(2) << finiteOr(gnss[i].eph); }
    os << ']';

    printArrayHeader(os, "epv");
    for (size_t i = 0; i < gnss.size(); ++i) { if (i) os << ','; os << std::setprecision(2) << finiteOr(gnss[i].epv); }
    os << "]},\"stats\":{";

    os << "\"duration_s\":" << std::setprecision(2) << finiteOr(stats.duration_s)
       << ",\"imuSamples\":" << stats.imuSamples
       << ",\"gnssUpdates\":" << stats.gnssUpdates
       << ",\"ekfPoints\":" << ekf.size()
       << ",\"gnssPoints\":" << gnss.size()
       << ",\"rmseHoriz_m\":" << std::setprecision(3) << finiteOr(stats.rmseHoriz_m)
       << ",\"rmseAlt_m\":" << std::setprecision(3) << finiteOr(stats.rmseAlt_m)
       << ",\"rmseVn_ms\":" << std::setprecision(3) << finiteOr(stats.rmseVn_ms)
       << ",\"rmseVe_ms\":" << std::setprecision(3) << finiteOr(stats.rmseVe_ms)
       << ",\"rmseVd_ms\":" << std::setprecision(3) << finiteOr(stats.rmseVd_ms)
       << ",\"meanEph_m\":" << std::setprecision(2) << finiteOr(stats.meanEph_m)
       << ",\"meanEpv_m\":" << std::setprecision(2) << finiteOr(stats.meanEpv_m)
       << ",\"sourceLabel\":\"" << escapeJson(stats.sourceLabel) << "\""
       << ",\"engine\":\"C++ ExtendedKF (15-State ESKF)\""
       << "}}\n";

    std::cout << os.str() << std::flush;
}

static void emitError(const std::string& msg) {
    std::cout << "{\"ok\":false,\"error\":\"" << escapeJson(msg) << "\"}\n" << std::flush;
}

static int runDatasetMode(const std::string& pathIMU,
                          const std::string& pathGPS,
                          const std::string& pathAtt) {
    SensorReader imuReader(pathIMU);
    if (!imuReader.initialize()) {
        emitError("Failed to open IMU CSV: " + pathIMU);
        return 1;
    }

    GPSReader gpsReader(pathGPS);
    if (!gpsReader.initialize()) {
        emitError("Failed to open GPS CSV: " + pathGPS);
        return 1;
    }

    GPSDataPacket firstGPS = {};
    while (true) {
        firstGPS = gpsReader.readNext();
        if (!firstGPS.isValid) {
            emitError("No valid 3D fix GNSS row found in CSV.");
            return 1;
        }
        if (firstGPS.fix_type >= 3) break;
    }

    IMUDataPacket firstIMU = imuReader.readNextRow();
    if (!firstIMU.isDataValid) {
        emitError("Failed to read first IMU row.");
        return 1;
    }

    GPSDataPacket nextGPS = gpsReader.readNext();
    while (nextGPS.isValid && nextGPS.timestamp <= firstIMU.timestamp) {
        if (nextGPS.fix_type >= 3) firstGPS = nextGPS;
        nextGPS = gpsReader.readNext();
    }

    float init_roll = 0.046976f;
    float init_pitch = -0.006194f;
    float init_yaw = 1.172044f;
    if (!pathAtt.empty()) {
        loadInitialAttitudeFromCSV(pathAtt, init_roll, init_pitch, init_yaw);
    }

    INSMechanization ins;
    ins.initialize(firstGPS.lat_rad, firstGPS.lon_rad, firstGPS.alt_m,
                   init_roll, init_pitch, init_yaw);

    IMUPreProcessing preProc;
    preProc.setBiasesStatic(Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero());
    preProc.setScaleCrossMatrices(Eigen::Matrix3f::Identity(),
                                  Eigen::Matrix3f::Identity(),
                                  Eigen::Matrix3f::Zero());

    const float nom_pos = 0.80f;
    const float nom_alt = 1.37f;
    const float nom_vel = 0.26f;

    ExtendedKF ekf;
    initStandardEkf(ekf, nom_pos, nom_alt, nom_vel);

    Eigen::Vector3f ba_est = Eigen::Vector3f::Zero();
    Eigen::Vector3f bg_est = Eigen::Vector3f::Zero();

    const double t0_us = firstIMU.timestamp;
    double prev_imu_us = firstIMU.timestamp;

    std::vector<EkfSample> ekfSamples;
    std::vector<GnssSample> gnssSamples;
    ekfSamples.reserve(2000);
    gnssSamples.reserve(600);

    // Push initial GNSS sample at t=0
    gnssSamples.push_back({
        0.0,
        rad2deg(firstGPS.lat_rad),
        rad2deg(firstGPS.lon_rad),
        firstGPS.alt_m,
        firstGPS.vn, firstGPS.ve, firstGPS.vd,
        firstGPS.has_dynamic_acc ? firstGPS.eph : nom_pos,
        firstGPS.has_dynamic_acc ? firstGPS.epv : nom_alt
    });

    ekfSamples.push_back({
        0.0,
        rad2deg(firstGPS.lat_rad),
        rad2deg(firstGPS.lon_rad),
        firstGPS.alt_m,
        0.0f, 0.0f, 0.0f
    });

    int imuCount = 0;
    int gnssUpdates = 0;
    double sumHorizSq = 0.0, sumAltSq = 0.0;
    double sumVnSq = 0.0, sumVeSq = 0.0, sumVdSq = 0.0;
    double sumEph = 0.0, sumEpv = 0.0;

    while (true) {
        IMUDataPacket imuPkt = imuReader.readNextRow();
        if (!imuPkt.isDataValid) break;

        float dt = static_cast<float>((imuPkt.timestamp - prev_imu_us) * 1.0e-6);
        prev_imu_us = imuPkt.timestamp;
        if (dt <= 0.0f || dt > 0.05f) dt = 0.006f;

        preProc.inputRawData(imuPkt);
        ProcessedIMUData procImu = preProc.getProcessedData();
        if (!procImu.isValid) continue;

        Eigen::Vector3f fb_ib = procImu.acc - ba_est;
        Eigen::Vector3f omegab_ib = procImu.gyr - bg_est;

        Eigen::Matrix3f cn_b_minus = ins.getOrientation();
        Eigen::Vector3f vn_minus = ins.getVelocity();

        ins.updateAttitude(omegab_ib, dt);
        Eigen::Matrix3f cn_b_plus = ins.getOrientation();

        Eigen::Vector3f fn_ib = ins.transformSpecificForce(fb_ib, cn_b_minus, cn_b_plus);
        ins.updateVelocity(fn_ib, dt);
        Eigen::Vector3f vn_plus = ins.getVelocity();
        ins.updatePosition(vn_minus, vn_plus, dt);

        ekf.predict(cn_b_plus, fn_ib, dt);

        while (nextGPS.isValid && nextGPS.timestamp <= imuPkt.timestamp) {
            if (nextGPS.fix_type >= 3 && nextGPS.vel_ned_valid) {
                Eigen::Matrix<float, 6, 1> r_diag;
                const float usedEph = nextGPS.has_dynamic_acc ? std::max(nextGPS.eph, 0.5f) : nom_pos;
                const float usedEpv = nextGPS.has_dynamic_acc ? std::max(nextGPS.epv, 1.0f) : nom_alt;
                const float usedVel = nextGPS.has_dynamic_acc ? std::max(nextGPS.s_variance, 0.1f) : nom_vel;
                r_diag << usedEph * usedEph,
                          usedEph * usedEph,
                          usedEpv * usedEpv,
                          usedVel * usedVel,
                          usedVel * usedVel,
                          (usedVel * 1.5f) * (usedVel * 1.5f);
                ekf.setMeasurementNoiseDiagonal(r_diag);

                double cur_L, cur_lambda, cur_h;
                ins.getPosition(cur_L, cur_lambda, cur_h);
                Eigen::Vector3f cur_vel = ins.getVelocity();

                double RN_Lb, RE_Lb;
                ins.computeEarth(cur_L, RN_Lb, RE_Lb);

                Eigen::Matrix<float, 6, 1> dz;
                dz(0) = static_cast<float>((cur_L - nextGPS.lat_rad) * (RN_Lb + cur_h));
                dz(1) = static_cast<float>((cur_lambda - nextGPS.lon_rad) * (RE_Lb + cur_h) * std::cos(cur_L));
                dz(2) = static_cast<float>(-(cur_h - nextGPS.alt_m));
                dz(3) = cur_vel(0) - nextGPS.vn;
                dz(4) = cur_vel(1) - nextGPS.ve;
                dz(5) = cur_vel(2) - nextGPS.vd;

                ekf.correct(dz);

                Eigen::Matrix<float, 15, 1> x_err = ekf.getErrorState();
                ins.applyErrorFeedback(x_err.segment<3>(0),
                                       x_err.segment<3>(3),
                                       x_err.segment<3>(6));
                ba_est += x_err.segment<3>(9);
                bg_est += x_err.segment<3>(12);
                ekf.resetState();

                double post_L, post_lambda, post_h;
                ins.getPosition(post_L, post_lambda, post_h);
                Eigen::Vector3f post_v = ins.getVelocity();

                const double eN = (post_L - nextGPS.lat_rad) * (RN_Lb + post_h);
                const double eE = (post_lambda - nextGPS.lon_rad) * (RE_Lb + post_h) * std::cos(post_L);
                const double eH = post_h - nextGPS.alt_m;
                const double eVn = post_v(0) - nextGPS.vn;
                const double eVe = post_v(1) - nextGPS.ve;
                const double eVd = post_v(2) - nextGPS.vd;

                sumHorizSq += eN * eN + eE * eE;
                sumAltSq += eH * eH;
                sumVnSq += eVn * eVn;
                sumVeSq += eVe * eVe;
                sumVdSq += eVd * eVd;
                sumEph += usedEph;
                sumEpv += usedEpv;

                const double tSec = (nextGPS.timestamp - t0_us) * 1.0e-6;
                gnssSamples.push_back({
                    std::max(0.0, tSec),
                    rad2deg(nextGPS.lat_rad),
                    rad2deg(nextGPS.lon_rad),
                    nextGPS.alt_m,
                    nextGPS.vn, nextGPS.ve, nextGPS.vd,
                    usedEph, usedEpv
                });
                gnssUpdates++;
            }
            nextGPS = gpsReader.readNext();
        }

        imuCount++;
        if (imuCount % 10 == 0) {
            double out_L, out_lambda, out_h;
            ins.getPosition(out_L, out_lambda, out_h);
            Eigen::Vector3f out_v = ins.getVelocity();
            ekfSamples.push_back({
                std::max(0.0, (imuPkt.timestamp - t0_us) * 1.0e-6),
                rad2deg(out_L),
                rad2deg(out_lambda),
                out_h,
                out_v(0), out_v(1), out_v(2)
            });
        }
    }

    SummaryStats stats;
    stats.duration_s = ekfSamples.empty() ? 0.0 : ekfSamples.back().t;
    stats.imuSamples = imuCount;
    stats.gnssUpdates = gnssUpdates;
    if (gnssUpdates > 0) {
        stats.rmseHoriz_m = std::sqrt(sumHorizSq / gnssUpdates);
        stats.rmseAlt_m = std::sqrt(sumAltSq / gnssUpdates);
        stats.rmseVn_ms = std::sqrt(sumVnSq / gnssUpdates);
        stats.rmseVe_ms = std::sqrt(sumVeSq / gnssUpdates);
        stats.rmseVd_ms = std::sqrt(sumVdSq / gnssUpdates);
        stats.meanEph_m = sumEph / gnssUpdates;
        stats.meanEpv_m = sumEpv / gnssUpdates;
    }
    stats.sourceLabel = "PX4 Flight CSV (sim/data)";

    emitJsonResult("dataset", ekfSamples, gnssSamples, stats);
    return 0;
}

struct PoseKey {
    double t;
    double lat_rad;
    double lon_rad;
    double alt_m;
    double roll_rad;
    double pitch_rad;
    double yaw_rad;
};

static PoseKey interpolatePose(const std::vector<PoseKey>& keys, double t) {
    if (t <= keys.front().t) return keys.front();
    if (t >= keys.back().t) return keys.back();

    auto it = std::lower_bound(keys.begin(), keys.end(), t,
                               [](const PoseKey& a, double tv) { return a.t < tv; });
    size_t i1 = static_cast<size_t>(std::distance(keys.begin(), it));
    if (i1 == 0) return keys.front();
    size_t i0 = i1 - 1;
    const PoseKey& a = keys[i0];
    const PoseKey& b = keys[i1];
    const double span = b.t - a.t;
    const double f = (span > 1.0e-9) ? std::max(0.0, std::min(1.0, (t - a.t) / span)) : 0.0;

    PoseKey out;
    out.t = t;
    out.lat_rad = a.lat_rad + (b.lat_rad - a.lat_rad) * f;
    out.lon_rad = a.lon_rad + (b.lon_rad - a.lon_rad) * f;
    out.alt_m = a.alt_m + (b.alt_m - a.alt_m) * f;
    out.roll_rad = a.roll_rad + wrapAnglePi(b.roll_rad - a.roll_rad) * f;
    out.pitch_rad = a.pitch_rad + wrapAnglePi(b.pitch_rad - a.pitch_rad) * f;
    out.yaw_rad = a.yaw_rad + wrapAnglePi(b.yaw_rad - a.yaw_rad) * f;
    return out;
}

static int runMissionMode() {
    std::string tag;
    int nKeys = 0;
    double eph_m = 2.0, epv_m = 4.0, vel_sigma = 0.25;
    if (!(std::cin >> tag >> nKeys >> eph_m >> epv_m >> vel_sigma) || tag != "MISSION" || nKeys < 2) {
        emitError("Invalid MISSION stdin header.");
        return 1;
    }

    eph_m = std::max(0.4, std::min(25.0, finiteOr(eph_m, 2.0)));
    epv_m = std::max(0.8, std::min(40.0, finiteOr(epv_m, 4.0)));
    vel_sigma = std::max(0.08, std::min(5.0, finiteOr(vel_sigma, 0.25)));

    std::vector<PoseKey> keys;
    keys.reserve(static_cast<size_t>(nKeys));
    for (int i = 0; i < nKeys; ++i) {
        double t, lat_d, lon_d, alt_m, roll_d, pitch_d, yaw_d;
        if (!(std::cin >> t >> lat_d >> lon_d >> alt_m >> roll_d >> pitch_d >> yaw_d)) {
            break;
        }
        if (!keys.empty() && t <= keys.back().t) {
            t = keys.back().t + 0.01;
        }
        keys.push_back({
            t, deg2rad(lat_d), deg2rad(lon_d), alt_m,
            deg2rad(roll_d), deg2rad(pitch_d), deg2rad(yaw_d)
        });
    }

    if (keys.size() < 2) {
        emitError("Mission requires at least 2 poses.");
        return 1;
    }

    const double tStart = keys.front().t;
    double tEnd = keys.back().t;
    const double rawDur = tEnd - tStart;
    if (rawDur < 0.2) {
        emitError("Mission duration too short.");
        return 1;
    }
    const double duration = std::min(rawDur, 600.0);
    const float dt = 0.01f; // 100 Hz synthetic IMU
    const int nSteps = static_cast<int>(std::floor(duration / dt));

    // Precompute truth state at 100 Hz
    std::vector<PoseKey> truth(static_cast<size_t>(nSteps) + 1);
    std::vector<Eigen::Vector3f> vTrue(static_cast<size_t>(nSteps) + 1, Eigen::Vector3f::Zero());
    std::vector<Eigen::Matrix3f> dcmTrue(static_cast<size_t>(nSteps) + 1);

    for (int k = 0; k <= nSteps; ++k) {
        const double t = tStart + k * static_cast<double>(dt);
        truth[static_cast<size_t>(k)] = interpolatePose(keys, t);
        dcmTrue[static_cast<size_t>(k)] = eulerToDcm(
            static_cast<float>(truth[static_cast<size_t>(k)].roll_rad),
            static_cast<float>(truth[static_cast<size_t>(k)].pitch_rad),
            static_cast<float>(truth[static_cast<size_t>(k)].yaw_rad));
    }

    INSMechanization earthHelper;
    for (int k = 0; k <= nSteps; ++k) {
        const int i0 = std::max(0, k - 1);
        const int i1 = std::min(nSteps, k + 1);
        const double dts = std::max(1.0e-4, (i1 - i0) * static_cast<double>(dt));
        double rn = 0.0, re = 0.0;
        earthHelper.computeEarth(truth[static_cast<size_t>(k)].lat_rad, rn, re);
        const double h = truth[static_cast<size_t>(k)].alt_m;
        const double cosL = std::max(std::abs(std::cos(truth[static_cast<size_t>(k)].lat_rad)), 1.0e-6);

        const double vN = (truth[static_cast<size_t>(i1)].lat_rad - truth[static_cast<size_t>(i0)].lat_rad) * (rn + h) / dts;
        const double vE = (truth[static_cast<size_t>(i1)].lon_rad - truth[static_cast<size_t>(i0)].lon_rad) * (re + h) * cosL / dts;
        const double vD = -(truth[static_cast<size_t>(i1)].alt_m - truth[static_cast<size_t>(i0)].alt_m) / dts;
        vTrue[static_cast<size_t>(k)] = Eigen::Vector3f(
            static_cast<float>(finiteOr(vN)),
            static_cast<float>(finiteOr(vE)),
            static_cast<float>(finiteOr(vD)));
    }

    // Deterministic RNG so graphs don't jitter wildly on re-fetch
    std::mt19937 rng(20260419u);
    std::normal_distribution<float> norm(0.0f, 1.0f);

    const Eigen::Vector3f ba_true(0.08f, -0.06f, 0.05f);
    const Eigen::Vector3f bg_true(0.002f, -0.0015f, 0.0025f);
    const float acc_noise_std = 0.06f; // m/s^2
    const float gyr_noise_std = 0.004f; // rad/s
    const float pos_h_std = static_cast<float>(eph_m);
    const float pos_v_std = static_cast<float>(epv_m);
    const float vel_std = static_cast<float>(vel_sigma);

    INSMechanization ins;
    ins.initialize(truth[0].lat_rad, truth[0].lon_rad, truth[0].alt_m,
                   static_cast<float>(truth[0].roll_rad),
                   static_cast<float>(truth[0].pitch_rad),
                   static_cast<float>(truth[0].yaw_rad));

    IMUPreProcessing preProc;
    preProc.setBiasesStatic(Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero());
    preProc.setScaleCrossMatrices(Eigen::Matrix3f::Identity(),
                                  Eigen::Matrix3f::Identity(),
                                  Eigen::Matrix3f::Zero());

    ExtendedKF ekf;
    initStandardEkf(ekf, pos_h_std, pos_v_std, vel_std);

    Eigen::Vector3f ba_est = Eigen::Vector3f::Zero();
    Eigen::Vector3f bg_est = Eigen::Vector3f::Zero();

    std::vector<EkfSample> ekfSamples;
    std::vector<GnssSample> gnssSamples;
    ekfSamples.reserve(static_cast<size_t>(nSteps / 5 + 4));
    gnssSamples.reserve(static_cast<size_t>(nSteps / 20 + 4));

    ekfSamples.push_back({
        0.0,
        rad2deg(truth[0].lat_rad),
        rad2deg(truth[0].lon_rad),
        truth[0].alt_m,
        0.0f, 0.0f, 0.0f
    });

    int gnssUpdates = 0;
    double sumHorizSq = 0.0, sumAltSq = 0.0;
    double sumVnSq = 0.0, sumVeSq = 0.0, sumVdSq = 0.0;

    for (int k = 1; k <= nSteps; ++k) {
        const size_t idx = static_cast<size_t>(k);
        const size_t prevIdx = static_cast<size_t>(k - 1);

        double rn = 0.0, re = 0.0;
        earthHelper.computeEarth(truth[prevIdx].lat_rad, rn, re);

        const Eigen::Vector3f a_n = (vTrue[idx] - vTrue[prevIdx]) / dt;
        const Eigen::Vector3f g_n = wgs84Gravity(truth[prevIdx].lat_rad, truth[prevIdx].alt_m);
        const Eigen::Matrix3f O_ie = omegaIeNed(truth[prevIdx].lat_rad);
        const Eigen::Matrix3f O_en = omegaEnNed(vTrue[prevIdx], truth[prevIdx].lat_rad, truth[prevIdx].alt_m, rn, re);
        const Eigen::Vector3f fn_true = a_n - g_n + (O_en + 2.0f * O_ie) * vTrue[prevIdx];

        const Eigen::Matrix3f C_avg = 0.5f * (dcmTrue[prevIdx] + dcmTrue[idx]);
        Eigen::Vector3f fb_meas = C_avg.transpose() * fn_true + ba_true +
                                  Eigen::Vector3f(norm(rng), norm(rng), norm(rng)) * acc_noise_std;

        // Body angular rate consistent with INSMechanization::updateAttitude
        const Eigen::Matrix3f skewW =
            (dcmTrue[prevIdx].transpose() * (dcmTrue[idx] - dcmTrue[prevIdx]) / dt) +
            (dcmTrue[prevIdx].transpose() * (O_ie + O_en) * dcmTrue[prevIdx]);
        const Eigen::Vector3f wb_true(
            0.5f * (skewW(2, 1) - skewW(1, 2)),
            0.5f * (skewW(0, 2) - skewW(2, 0)),
            0.5f * (skewW(1, 0) - skewW(0, 1)));
        Eigen::Vector3f wb_meas = wb_true + bg_true +
                                  Eigen::Vector3f(norm(rng), norm(rng), norm(rng)) * gyr_noise_std;

        IMUDataPacket imuPkt = {};
        imuPkt.timestamp = static_cast<double>(k) * 10000.0;
        imuPkt.accX = fb_meas(0); imuPkt.accY = fb_meas(1); imuPkt.accZ = fb_meas(2);
        imuPkt.gyrX = wb_meas(0); imuPkt.gyrY = wb_meas(1); imuPkt.gyrZ = wb_meas(2);
        imuPkt.temperature = 25.0f;
        imuPkt.isDataValid = true;

        preProc.inputRawData(imuPkt);
        ProcessedIMUData procImu = preProc.getProcessedData();
        if (!procImu.isValid) continue;

        Eigen::Vector3f fb_ib = procImu.acc - ba_est;
        Eigen::Vector3f omegab_ib = procImu.gyr - bg_est;

        Eigen::Matrix3f cn_b_minus = ins.getOrientation();
        Eigen::Vector3f vn_minus = ins.getVelocity();

        ins.updateAttitude(omegab_ib, dt);
        Eigen::Matrix3f cn_b_plus = ins.getOrientation();

        Eigen::Vector3f fn_ib = ins.transformSpecificForce(fb_ib, cn_b_minus, cn_b_plus);
        ins.updateVelocity(fn_ib, dt);
        Eigen::Vector3f vn_plus = ins.getVelocity();
        ins.updatePosition(vn_minus, vn_plus, dt);

        ekf.predict(cn_b_plus, fn_ib, dt);

        // 5 Hz synthetic GNSS measurement update (every 20 IMU samples = 0.2 s)
        if (k % 20 == 0 || k == nSteps) {
            double rn_k = 0.0, re_k = 0.0;
            earthHelper.computeEarth(truth[idx].lat_rad, rn_k, re_k);
            const double cosL = std::max(std::abs(std::cos(truth[idx].lat_rad)), 1.0e-6);

            const double g_nN = static_cast<double>(norm(rng)) * eph_m * 0.7071;
            const double g_nE = static_cast<double>(norm(rng)) * eph_m * 0.7071;
            const double g_nH = static_cast<double>(norm(rng)) * epv_m;

            const double gnss_lat = truth[idx].lat_rad + g_nN / (rn_k + truth[idx].alt_m);
            const double gnss_lon = truth[idx].lon_rad + g_nE / ((re_k + truth[idx].alt_m) * cosL);
            const double gnss_alt = truth[idx].alt_m + g_nH;
            const float gnss_vn = vTrue[idx](0) + norm(rng) * vel_std;
            const float gnss_ve = vTrue[idx](1) + norm(rng) * vel_std;
            const float gnss_vd = vTrue[idx](2) + norm(rng) * vel_std * 1.5f;

            Eigen::Matrix<float, 6, 1> r_diag;
            r_diag << pos_h_std * pos_h_std,
                      pos_h_std * pos_h_std,
                      pos_v_std * pos_v_std,
                      vel_std * vel_std,
                      vel_std * vel_std,
                      (vel_std * 1.5f) * (vel_std * 1.5f);
            ekf.setMeasurementNoiseDiagonal(r_diag);

            double cur_L, cur_lambda, cur_h;
            ins.getPosition(cur_L, cur_lambda, cur_h);
            Eigen::Vector3f cur_vel = ins.getVelocity();

            double RN_Lb, RE_Lb;
            ins.computeEarth(cur_L, RN_Lb, RE_Lb);

            Eigen::Matrix<float, 6, 1> dz;
            dz(0) = static_cast<float>((cur_L - gnss_lat) * (RN_Lb + cur_h));
            dz(1) = static_cast<float>((cur_lambda - gnss_lon) * (RE_Lb + cur_h) * std::cos(cur_L));
            dz(2) = static_cast<float>(-(cur_h - gnss_alt));
            dz(3) = cur_vel(0) - gnss_vn;
            dz(4) = cur_vel(1) - gnss_ve;
            dz(5) = cur_vel(2) - gnss_vd;

            ekf.correct(dz);

            Eigen::Matrix<float, 15, 1> x_err = ekf.getErrorState();
            ins.applyErrorFeedback(x_err.segment<3>(0),
                                   x_err.segment<3>(3),
                                   x_err.segment<3>(6));
            ba_est += x_err.segment<3>(9);
            bg_est += x_err.segment<3>(12);
            ekf.resetState();

            double post_L, post_lambda, post_h;
            ins.getPosition(post_L, post_lambda, post_h);
            Eigen::Vector3f post_v = ins.getVelocity();

            const double eN = (post_L - truth[idx].lat_rad) * (rn_k + truth[idx].alt_m);
            const double eE = (post_lambda - truth[idx].lon_rad) * (re_k + truth[idx].alt_m) * cosL;
            const double eH = post_h - truth[idx].alt_m;
            const double eVn = post_v(0) - vTrue[idx](0);
            const double eVe = post_v(1) - vTrue[idx](1);
            const double eVd = post_v(2) - vTrue[idx](2);

            sumHorizSq += eN * eN + eE * eE;
            sumAltSq += eH * eH;
            sumVnSq += eVn * eVn;
            sumVeSq += eVe * eVe;
            sumVdSq += eVd * eVd;

            gnssSamples.push_back({
                k * static_cast<double>(dt),
                rad2deg(gnss_lat),
                rad2deg(gnss_lon),
                gnss_alt,
                gnss_vn, gnss_ve, gnss_vd,
                pos_h_std, pos_v_std
            });
            gnssUpdates++;
        }

        if (k % 10 == 0 || k == nSteps) {
            double out_L, out_lambda, out_h;
            ins.getPosition(out_L, out_lambda, out_h);
            Eigen::Vector3f out_v = ins.getVelocity();
            ekfSamples.push_back({
                k * static_cast<double>(dt),
                rad2deg(out_L),
                rad2deg(out_lambda),
                out_h,
                out_v(0), out_v(1), out_v(2)
            });
        }
    }

    SummaryStats stats;
    stats.duration_s = duration;
    stats.imuSamples = nSteps;
    stats.gnssUpdates = gnssUpdates;
    if (gnssUpdates > 0) {
        stats.rmseHoriz_m = std::sqrt(sumHorizSq / gnssUpdates);
        stats.rmseAlt_m = std::sqrt(sumAltSq / gnssUpdates);
        stats.rmseVn_ms = std::sqrt(sumVnSq / gnssUpdates);
        stats.rmseVe_ms = std::sqrt(sumVeSq / gnssUpdates);
        stats.rmseVd_ms = std::sqrt(sumVdSq / gnssUpdates);
    }
    stats.meanEph_m = eph_m;
    stats.meanEpv_m = epv_m;
    stats.sourceLabel = "Active 3D Mission (100 Hz IMU + 5 Hz GNSS)";

    emitJsonResult("mission", ekfSamples, gnssSamples, stats);
    return 0;
}

struct LiveState {
    bool initialized = false;
    double prev_t = 0.0;
    double prev_lat_rad = 0.0;
    double prev_lon_rad = 0.0;
    double prev_alt_m = 0.0;
    Eigen::Vector3f prev_v = Eigen::Vector3f::Zero();
    Eigen::Matrix3f prev_dcm = Eigen::Matrix3f::Identity();
    Eigen::Vector3f ba_est = Eigen::Vector3f::Zero();
    Eigen::Vector3f bg_est = Eigen::Vector3f::Zero();
    INSMechanization ins;
    IMUPreProcessing preProc;
    ExtendedKF ekf;
    std::mt19937 rng{20260419u};
    std::normal_distribution<float> norm{0.0f, 1.0f};
};

static int runLiveMode() {
    LiveState st;
    const Eigen::Vector3f ba_true(0.05f, -0.04f, 0.03f);
    const Eigen::Vector3f bg_true(0.0012f, -0.0010f, 0.0015f);
    const float acc_noise_std = 0.05f;
    const float gyr_noise_std = 0.0035f;
    const float vel_sigma_nom = 0.25f;

    std::string line;
    while (std::getline(std::cin, line)) {
        line.erase(std::remove(line.begin(), line.end(), '\r'), line.end());
        if (line.empty()) continue;

        std::istringstream iss(line);
        std::string cmd;
        iss >> cmd;

        if (cmd == "QUIT") {
            std::cout << "{\"ok\":true,\"quit\":true}\n" << std::flush;
            break;
        }

        if (cmd == "RESET") {
            double t = 0.0, lat_d = 0.0, lon_d = 0.0, alt_m = 0.0;
            double vN = 0.0, vE = 0.0, vD = 0.0;
            double roll_d = 0.0, pitch_d = 0.0, yaw_d = 0.0;
            double eph = 2.0, epv = 4.0;
            if (!(iss >> t >> lat_d >> lon_d >> alt_m >> vN >> vE >> vD >> roll_d >> pitch_d >> yaw_d >> eph >> epv)) {
                emitError("Invalid RESET args");
                continue;
            }
            const double lat_r = deg2rad(finiteOr(lat_d));
            const double lon_r = deg2rad(finiteOr(lon_d));
            const double alt_c = finiteOr(alt_m);
            const float roll_r = static_cast<float>(deg2rad(finiteOr(roll_d)));
            const float pitch_r = static_cast<float>(deg2rad(finiteOr(pitch_d)));
            const float yaw_r = static_cast<float>(deg2rad(finiteOr(yaw_d)));
            const float pos_h = static_cast<float>(std::max(0.4, std::min(50.0, finiteOr(eph, 2.0))));
            const float pos_v = static_cast<float>(std::max(0.8, std::min(80.0, finiteOr(epv, 4.0))));

            st.ins.initialize(lat_r, lon_r, alt_c, roll_r, pitch_r, yaw_r);
            st.preProc.setBiasesStatic(Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero());
            st.preProc.setScaleCrossMatrices(Eigen::Matrix3f::Identity(),
                                             Eigen::Matrix3f::Identity(),
                                             Eigen::Matrix3f::Zero());
            initStandardEkf(st.ekf, pos_h, pos_v, vel_sigma_nom);
            st.ba_est = Eigen::Vector3f::Zero();
            st.bg_est = Eigen::Vector3f::Zero();
            st.rng.seed(20260419u);
            st.norm.reset();

            st.prev_t = finiteOr(t);
            st.prev_lat_rad = lat_r;
            st.prev_lon_rad = lon_r;
            st.prev_alt_m = alt_c;
            st.prev_v = Eigen::Vector3f(static_cast<float>(finiteOr(vN)),
                                        static_cast<float>(finiteOr(vE)),
                                        static_cast<float>(finiteOr(vD)));
            st.prev_dcm = eulerToDcm(roll_r, pitch_r, yaw_r);
            st.initialized = true;

            std::cout << "{\"ok\":true,\"reset\":true}\n" << std::flush;
            continue;
        }

        if (cmd == "STEP") {
            double dt_in = 0.2, t = 0.0, lat_d = 0.0, lon_d = 0.0, alt_m = 0.0;
            double vN = 0.0, vE = 0.0, vD = 0.0;
            double roll_d = 0.0, pitch_d = 0.0, yaw_d = 0.0;
            int hasGnss = 0, fixType = 0;
            double eph = 2.5, epv = 5.0;
            if (!(iss >> dt_in >> t >> lat_d >> lon_d >> alt_m >> vN >> vE >> vD
                      >> roll_d >> pitch_d >> yaw_d >> hasGnss >> fixType >> eph >> epv)) {
                emitError("Invalid STEP args");
                continue;
            }

            const double lat_r = deg2rad(finiteOr(lat_d));
            const double lon_r = deg2rad(finiteOr(lon_d));
            const double alt_c = finiteOr(alt_m);
            const float roll_r = static_cast<float>(deg2rad(finiteOr(roll_d)));
            const float pitch_r = static_cast<float>(deg2rad(finiteOr(pitch_d)));
            const float yaw_r = static_cast<float>(deg2rad(finiteOr(yaw_d)));
            const Eigen::Vector3f v_cur(static_cast<float>(finiteOr(vN)),
                                        static_cast<float>(finiteOr(vE)),
                                        static_cast<float>(finiteOr(vD)));
            const Eigen::Matrix3f dcm_cur = eulerToDcm(roll_r, pitch_r, yaw_r);

            if (!st.initialized) {
                st.ins.initialize(lat_r, lon_r, alt_c, roll_r, pitch_r, yaw_r);
                st.preProc.setBiasesStatic(Eigen::Vector3f::Zero(), Eigen::Vector3f::Zero());
                st.preProc.setScaleCrossMatrices(Eigen::Matrix3f::Identity(),
                                                 Eigen::Matrix3f::Identity(),
                                                 Eigen::Matrix3f::Zero());
                initStandardEkf(st.ekf, 2.0f, 4.0f, vel_sigma_nom);
                st.ba_est = Eigen::Vector3f::Zero();
                st.bg_est = Eigen::Vector3f::Zero();
                st.prev_t = finiteOr(t);
                st.prev_lat_rad = lat_r;
                st.prev_lon_rad = lon_r;
                st.prev_alt_m = alt_c;
                st.prev_v = v_cur;
                st.prev_dcm = dcm_cur;
                st.initialized = true;
            }

            const double dt_total = std::max(0.01, std::min(5.0, finiteOr(dt_in, 0.2)));
            const int nSub = std::max(1, static_cast<int>(std::ceil(dt_total / 0.01)));
            const float dt_sub = static_cast<float>(dt_total / nSub);

            const Eigen::Vector3f a_n = (v_cur - st.prev_v) / static_cast<float>(dt_total);
            // Clamp extreme synthetic acceleration spikes on teleport/seek
            Eigen::Vector3f a_n_clamped = a_n;
            for (int ax = 0; ax < 3; ++ax) {
                if (!std::isfinite(a_n_clamped(ax))) a_n_clamped(ax) = 0.0f;
                a_n_clamped(ax) = std::max(-15.0f, std::min(15.0f, a_n_clamped(ax)));
            }

            const Eigen::Matrix3f dcm_diff = (dcm_cur - st.prev_dcm) / static_cast<float>(dt_total);

            for (int s = 0; s < nSub; ++s) {
                const float f0 = static_cast<float>(s) / static_cast<float>(nSub);
                const float f1 = static_cast<float>(s + 1) / static_cast<float>(nSub);
                const double fm = 0.5 * (f0 + f1);

                const double lat_m = st.prev_lat_rad + (lat_r - st.prev_lat_rad) * fm;
                const double alt_m_i = st.prev_alt_m + (alt_c - st.prev_alt_m) * fm;
                const Eigen::Vector3f v_m = st.prev_v + (v_cur - st.prev_v) * static_cast<float>(fm);

                double rn = 0.0, re = 0.0;
                st.ins.computeEarth(lat_m, rn, re);
                const Eigen::Vector3f g_n = wgs84Gravity(lat_m, alt_m_i);
                const Eigen::Matrix3f O_ie = omegaIeNed(lat_m);
                const Eigen::Matrix3f O_en = omegaEnNed(v_m, lat_m, alt_m_i, rn, re);
                const Eigen::Vector3f fn_true = a_n_clamped - g_n + (O_en + 2.0f * O_ie) * v_m;

                const Eigen::Matrix3f C_m = st.prev_dcm + (dcm_cur - st.prev_dcm) * static_cast<float>(fm);
                const Eigen::Vector3f fb_meas = C_m.transpose() * fn_true + ba_true +
                                                Eigen::Vector3f(st.norm(st.rng), st.norm(st.rng), st.norm(st.rng)) * acc_noise_std;

                const Eigen::Matrix3f skewW = (C_m.transpose() * dcm_diff) + (C_m.transpose() * (O_ie + O_en) * C_m);
                Eigen::Vector3f wb_true(
                    0.5f * (skewW(2, 1) - skewW(1, 2)),
                    0.5f * (skewW(0, 2) - skewW(2, 0)),
                    0.5f * (skewW(1, 0) - skewW(0, 1)));
                for (int ax = 0; ax < 3; ++ax) {
                    if (!std::isfinite(wb_true(ax))) wb_true(ax) = 0.0f;
                    wb_true(ax) = std::max(-4.0f, std::min(4.0f, wb_true(ax)));
                }
                const Eigen::Vector3f wb_meas = wb_true + bg_true +
                                                Eigen::Vector3f(st.norm(st.rng), st.norm(st.rng), st.norm(st.rng)) * gyr_noise_std;

                IMUDataPacket imuPkt = {};
                imuPkt.timestamp = (finiteOr(t) - dt_total + (s + 1) * dt_sub) * 1.0e6;
                imuPkt.accX = fb_meas(0); imuPkt.accY = fb_meas(1); imuPkt.accZ = fb_meas(2);
                imuPkt.gyrX = wb_meas(0); imuPkt.gyrY = wb_meas(1); imuPkt.gyrZ = wb_meas(2);
                imuPkt.temperature = 25.0f;
                imuPkt.isDataValid = true;

                st.preProc.inputRawData(imuPkt);
                ProcessedIMUData procImu = st.preProc.getProcessedData();
                if (!procImu.isValid) continue;

                const Eigen::Vector3f fb_ib = procImu.acc - st.ba_est;
                const Eigen::Vector3f omegab_ib = procImu.gyr - st.bg_est;

                const Eigen::Matrix3f cn_b_minus = st.ins.getOrientation();
                const Eigen::Vector3f vn_minus = st.ins.getVelocity();

                st.ins.updateAttitude(omegab_ib, dt_sub);
                const Eigen::Matrix3f cn_b_plus = st.ins.getOrientation();

                const Eigen::Vector3f fn_ib = st.ins.transformSpecificForce(fb_ib, cn_b_minus, cn_b_plus);
                st.ins.updateVelocity(fn_ib, dt_sub);
                const Eigen::Vector3f vn_plus = st.ins.getVelocity();
                st.ins.updatePosition(vn_minus, vn_plus, dt_sub);

                st.ekf.predict(cn_b_plus, fn_ib, dt_sub);
            }

            st.prev_t = finiteOr(t);
            st.prev_lat_rad = lat_r;
            st.prev_lon_rad = lon_r;
            st.prev_alt_m = alt_c;
            st.prev_v = v_cur;
            st.prev_dcm = dcm_cur;

            bool gnssAccepted = false;
            bool hasGnssObj = false;
            double gnss_lat_d = lat_d, gnss_lon_d = lon_d, gnss_alt = alt_c;
            float gnss_vn = v_cur(0), gnss_ve = v_cur(1), gnss_vd = v_cur(2);
            const float usedEph = static_cast<float>(std::max(0.4, std::min(50.0, finiteOr(eph, 2.5))));
            const float usedEpv = static_cast<float>(std::max(0.8, std::min(80.0, finiteOr(epv, 5.0))));

            // Event-driven GNSS measurement update ONLY when GNSSConstellation reports valid fixType >= 3!
            if (hasGnss == 1 && fixType >= 3) {
                hasGnssObj = true;
                double rn_k = 0.0, re_k = 0.0;
                st.ins.computeEarth(lat_r, rn_k, re_k);
                const double cosL = std::max(std::abs(std::cos(lat_r)), 1.0e-6);

                const double g_nN = static_cast<double>(st.norm(st.rng)) * usedEph * 0.7071;
                const double g_nE = static_cast<double>(st.norm(st.rng)) * usedEph * 0.7071;
                const double g_nH = static_cast<double>(st.norm(st.rng)) * usedEpv;

                const double gnss_lat_r = lat_r + g_nN / (rn_k + alt_c);
                const double gnss_lon_r = lon_r + g_nE / ((re_k + alt_c) * cosL);
                gnss_alt = alt_c + g_nH;
                gnss_lat_d = rad2deg(gnss_lat_r);
                gnss_lon_d = rad2deg(gnss_lon_r);
                const float vel_std = std::max(0.15f, std::min(3.0f, usedEph * 0.08f + 0.12f));
                gnss_vn = v_cur(0) + st.norm(st.rng) * vel_std;
                gnss_ve = v_cur(1) + st.norm(st.rng) * vel_std;
                gnss_vd = v_cur(2) + st.norm(st.rng) * vel_std * 1.5f;

                Eigen::Matrix<float, 6, 1> r_diag;
                r_diag << usedEph * usedEph,
                          usedEph * usedEph,
                          usedEpv * usedEpv,
                          vel_std * vel_std,
                          vel_std * vel_std,
                          (vel_std * 1.5f) * (vel_std * 1.5f);
                st.ekf.setMeasurementNoiseDiagonal(r_diag);

                double cur_L, cur_lambda, cur_h;
                st.ins.getPosition(cur_L, cur_lambda, cur_h);
                const Eigen::Vector3f cur_vel = st.ins.getVelocity();
                double RN_Lb, RE_Lb;
                st.ins.computeEarth(cur_L, RN_Lb, RE_Lb);

                Eigen::Matrix<float, 6, 1> dz;
                dz(0) = static_cast<float>((cur_L - gnss_lat_r) * (RN_Lb + cur_h));
                dz(1) = static_cast<float>((cur_lambda - gnss_lon_r) * (RE_Lb + cur_h) * std::cos(cur_L));
                dz(2) = static_cast<float>(-(cur_h - gnss_alt));
                dz(3) = cur_vel(0) - gnss_vn;
                dz(4) = cur_vel(1) - gnss_ve;
                dz(5) = cur_vel(2) - gnss_vd;

                st.ekf.correct(dz);

                const Eigen::Matrix<float, 15, 1> x_err = st.ekf.getErrorState();
                st.ins.applyErrorFeedback(x_err.segment<3>(0),
                                          x_err.segment<3>(3),
                                          x_err.segment<3>(6));
                st.ba_est += x_err.segment<3>(9);
                st.bg_est += x_err.segment<3>(12);
                st.ekf.resetState();
                gnssAccepted = true;
            }

            double out_L, out_lambda, out_h;
            st.ins.getPosition(out_L, out_lambda, out_h);
            const Eigen::Vector3f out_v = st.ins.getVelocity();

            std::ostringstream os;
            os << std::fixed
               << "{\"ok\":true,\"gnssAccepted\":" << (gnssAccepted ? "true" : "false")
               << ",\"ekf\":{\"t\":" << std::setprecision(3) << finiteOr(t)
               << ",\"lat\":" << std::setprecision(7) << finiteOr(rad2deg(out_L), lat_d)
               << ",\"lon\":" << std::setprecision(7) << finiteOr(rad2deg(out_lambda), lon_d)
               << ",\"height\":" << std::setprecision(3) << finiteOr(out_h, alt_c)
               << ",\"vN\":" << std::setprecision(3) << finiteOr(out_v(0))
               << ",\"vE\":" << std::setprecision(3) << finiteOr(out_v(1))
               << ",\"vD\":" << std::setprecision(3) << finiteOr(out_v(2)) << "},\"gnss\":";

            if (hasGnssObj) {
                os << "{\"t\":" << std::setprecision(3) << finiteOr(t)
                   << ",\"lat\":" << std::setprecision(7) << finiteOr(gnss_lat_d, lat_d)
                   << ",\"lon\":" << std::setprecision(7) << finiteOr(gnss_lon_d, lon_d)
                   << ",\"height\":" << std::setprecision(3) << finiteOr(gnss_alt, alt_c)
                   << ",\"vN\":" << std::setprecision(3) << finiteOr(gnss_vn)
                   << ",\"vE\":" << std::setprecision(3) << finiteOr(gnss_ve)
                   << ",\"vD\":" << std::setprecision(3) << finiteOr(gnss_vd)
                   << ",\"eph\":" << std::setprecision(2) << finiteOr(usedEph)
                   << ",\"epv\":" << std::setprecision(2) << finiteOr(usedEpv)
                   << ",\"fixType\":" << fixType << "}";
            } else {
                os << "null";
            }
            os << "}\n";
            std::cout << os.str() << std::flush;
            continue;
        }

        emitError("Unknown live command: " + cmd);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2) {
            emitError("Usage: ekf_bridge <dataset|mission|live> ...");
            return 1;
        }
        const std::string mode = argv[1];
        if (mode == "dataset") {
            if (argc < 4) {
                emitError("Usage: ekf_bridge dataset <imu_csv> <gps_csv> [att_csv]");
                return 1;
            }
            const std::string pathAtt = (argc >= 5) ? argv[4] : "";
            return runDatasetMode(argv[2], argv[3], pathAtt);
        }
        if (mode == "mission") {
            return runMissionMode();
        }
        if (mode == "live") {
            return runLiveMode();
        }
        emitError("Unknown mode: " + mode);
        return 1;
    } catch (const std::exception& e) {
        emitError(std::string("Exception: ") + e.what());
        return 1;
    }
}
