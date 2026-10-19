// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CNavStateFilter.h"
#include <os/CCsvReader.h>
#include <os/CTimer.h>

#define DYNALO_EXPORT_SYMBOLS
#include <dynalo/symbol_helper.hpp>

DYNALO_EXPORT CyC_FILTER_TYPE DYNALO_CALL getFilterType()
{
    CycDatablockKey key;
    return CNavStateFilter(key).getFilterType();
}

DYNALO_EXPORT CCycFilterBase* DYNALO_CALL createFilter(const ConfigFilterParameters _params)
{
    return new CNavStateFilter(_params);
}

CNavStateFilter::CNavStateFilter(CycDatablockKey _key) :
    CCycFilterBase(_key)
{
    setFilterType("CyC_HW_NAV_STATE_FILTER_TYPE");

    // Assign the output data type
    m_OutputDataType = CyC_NAV;
}

CNavStateFilter::CNavStateFilter(ConfigFilterParameters _params) :
    CCycFilterBase(_params)
{
    setFilterType("CyC_HW_NAV_STATE_FILTER_TYPE");

    // Assign the output data type
    m_OutputDataType = CyC_NAV;

    if (!m_CustomParameters["interface"].empty())
        m_ApiType = StringToEnumType(m_CustomParameters["interface"]);
    else
        spdlog::error("Filter [{}-{}]: CNavStateFilter: No interface type defined.", getFilterKey().nCoreID, getFilterKey().nFilterID);

    // Register the BetaFlight robot API (shared with the imu, gps, barometer and actuator filters)
    if (m_ApiType == NavState_API_BETAFLIGHT && _params.pSingletonRegistry != nullptr)
    {
#ifdef Build_Robot_BetaFlight
        if (_params.pSingletonRegistry->get<CBetaFlightApi>() == nullptr)
            _params.pSingletonRegistry->registerInstance<CBetaFlightApi>();
        m_pBetaFlight = _params.pSingletonRegistry->get<CBetaFlightApi>();
#else
        spdlog::error("Filter [{}-{}]: CNavStateFilter: betaflight interface selected but Robot_BetaFlight is not built.", getFilterKey().nCoreID, getFilterKey().nFilterID);
#endif
    }
}

CNavStateFilter::~CNavStateFilter()
{
    if (m_bIsEnabled)
        disable();
}

bool CNavStateFilter::enable()
{
    if (!isNetworkFilter() && !isReplayFilter())
    {
        if (m_ApiType != NavState_API_BETAFLIGHT)
        {
            spdlog::error("Filter [{}-{}]: CNavStateFilter: Unknown interface \"{}\" (supported: betaflight).", getFilterKey().nCoreID, getFilterKey().nFilterID, m_CustomParameters["interface"]);
            m_bIsEnabled = false;
            return false;
        }

#ifdef Build_Robot_BetaFlight
        if (m_pBetaFlight == nullptr)
        {
            spdlog::error("Filter [{}-{}]: CNavStateFilter: BetaFlight API not available.", getFilterKey().nCoreID, getFilterKey().nFilterID);
            m_bIsEnabled = false;
            return false;
        }

        const std::string port = m_CustomParameters["port"];
        if (port.empty())
        {
            spdlog::error("Filter [{}-{}]: CNavStateFilter: No BetaFlight port defined.", getFilterKey().nCoreID, getFilterKey().nFilterID);
            m_bIsEnabled = false;
            return false;
        }

        // init() is idempotent, so it is safe even if another filter (e.g. imu) already connected
        if (!m_pBetaFlight->init(port.c_str()))
        {
            spdlog::error("Filter [{}-{}]: CNavStateFilter: Can't open BetaFlight port {}", getFilterKey().nCoreID, getFilterKey().nFilterID, port);
            m_bIsEnabled = false;
            return false;
        }
#else
        spdlog::error("Filter [{}-{}]: CNavStateFilter: betaflight interface selected but Robot_BetaFlight is not built.", getFilterKey().nCoreID, getFilterKey().nFilterID);
        m_bIsEnabled = false;
        return false;
#endif

        spdlog::info("Filter [{}-{}]: CNavStateFilter::enable() successful", getFilterKey().nCoreID, getFilterKey().nFilterID);
    }

    m_bIsEnabled = true;

    return true;
}

bool CNavStateFilter::disable()
{
    if (isRunning())
        stop();

    m_bIsEnabled = false;
    return true;
}

bool CNavStateFilter::process()
{
    bool bReturn = false;

    if (m_ApiType == NavState_API_BETAFLIGHT)
    {
#ifdef Build_Robot_BetaFlight
        const CBetaFlightApi::State        att = m_pBetaFlight->get_latest_state();
        const CBetaFlightApi::AltitudeData alt = m_pBetaFlight->get_latest_altitude();

        // Published once both estimates have arrived. The API keeps no arrival time for them, so the
        // timestamp is the read time, and a dead serial link keeps publishing the last values.
        if (att.updated && alt.updated)
        {
            CycStateNavigation nav;
            nav.timestamp  = CTimer::now();
            // INAV's yaw is its heading, clockwise seen from above. Body_W is FLU (ZYX), whose yaw turns
            // counter-clockwise, so the heading enters negated. INAV's roll and pitch already follow FLU.
            nav.Body_W     = CPose(0.f, 0.f, alt.altitude_m, att.roll, att.pitch, -att.yaw);
            nav.Velocity_W = Eigen::Vector3f(0.f, 0.f, alt.vario_ms);

            updateData(nav);
            bReturn = true;
        }
#endif
    }

    return bReturn;
}

void CNavStateFilter::loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path)
{
    // Set the processing flag
    m_bIsProcessing = true;

    csv::reader::row row;
    row.parse_line(_datastream_entry, ',');

    // Columns as CHddStorage writes CyC_NAV. Poses are x, y, z, roll, pitch, yaw.
    enum
    {
        TS_STOP = 0, SAMPLING_TIME, TS_NAV, TRACKING_STATE, RESET_COUNTER, IS_KEYFRAME, IS_MULTIMAP,
        NUM_MAP_POINTS, NUM_MAP_MATCHES, NUM_KEYFRAMES,
        BODY_W        = 10,
        VELOCITY_W    = 16,
        BIAS_ACC_I    = 19,
        BIAS_GYRO_I   = 22,
        RESET_DELTA_W = 25,
        BODY_ENU      = 31,
        ORIGIN_LLA    = 37,  // timestamp, latitude, longitude, altitude, num_satellites, fix_type
        NUM_COLUMNS   = 43
    };

    if (row.size() < NUM_COLUMNS)
    {
        spdlog::error("Filter [{}-{}]: Wrong number of columns. {} provided, but expected {}", getFilterKey().nCoreID, getFilterKey().nFilterID, static_cast<int>(row.size()), static_cast<int>(NUM_COLUMNS));
        m_bIsProcessing = false;
        return;
    }

    const auto get_vec3 = [&row](size_t _col)
    {
        return Eigen::Vector3f(row.get<float>(_col), row.get<float>(_col + 1), row.get<float>(_col + 2));
    };

    const auto get_pose = [&get_vec3](size_t _col)
    {
        return CPose(get_vec3(_col), get_vec3(_col + 3));
    };

    const auto tTimestampStop  = row.get<CyC_TIME_UNIT>(TS_STOP);
    const auto tSamplingTime   = row.get<CyC_TIME_UNIT>(SAMPLING_TIME);
    const auto tTimestampStart = tTimestampStop - tSamplingTime;

    CycStateNavigation nav;
    nav.timestamp       = row.get<CyC_TIME_UNIT>(TS_NAV);
    nav.tracking_state  = static_cast<CyC_TRACKING_STATE>(row.get<int>(TRACKING_STATE));
    nav.reset_counter   = static_cast<uint8_t>(row.get<int>(RESET_COUNTER));
    nav.is_keyframe     = row.get<int>(IS_KEYFRAME) != 0;
    nav.is_multimap     = row.get<int>(IS_MULTIMAP) != 0;
    nav.num_map_points  = row.get<int>(NUM_MAP_POINTS);
    nav.num_map_matches = row.get<int>(NUM_MAP_MATCHES);
    nav.num_keyframes   = row.get<int>(NUM_KEYFRAMES);
    nav.Body_W          = get_pose(BODY_W);
    nav.Velocity_W      = get_vec3(VELOCITY_W);
    nav.Bias_Acc_I      = get_vec3(BIAS_ACC_I);
    nav.Bias_Gyro_I     = get_vec3(BIAS_GYRO_I);
    nav.reset_delta_W   = get_pose(RESET_DELTA_W);
    nav.Body_ENU        = get_pose(BODY_ENU);
    nav.EnuOrigin_LLA   = CycGps(
        row.get<CyC_TIME_UNIT>(ORIGIN_LLA),
        row.get<double>(ORIGIN_LLA + 1), row.get<double>(ORIGIN_LLA + 2), row.get<double>(ORIGIN_LLA + 3),
        row.get<int>(ORIGIN_LLA + 4), row.get<int>(ORIGIN_LLA + 5));

    updateData(nav, std::unordered_map<CycDatablockKey, CyC_TIME_UNIT>(), tTimestampStart, tTimestampStop, tSamplingTime);

    // Unset the processing flag
    m_bIsProcessing = false;
}

int CNavStateFilter::StringToEnumType(const std::string& str_type)
{
    if (str_type.compare("betaflight") == 0)
        return NavState_API_BETAFLIGHT;

    return NavState_API_UNDEFINED;
}
