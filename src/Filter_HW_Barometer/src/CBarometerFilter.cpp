// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CBarometerFilter.h"
#include <os/CCsvReader.h>

#define DYNALO_EXPORT_SYMBOLS
#include <dynalo/symbol_helper.hpp>

DYNALO_EXPORT CyC_FILTER_TYPE DYNALO_CALL getFilterType()
{
    CycDatablockKey key;
    return CBarometerFilter(key).getFilterType();
}

DYNALO_EXPORT CCycFilterBase* DYNALO_CALL createFilter(const ConfigFilterParameters _params)
{
    return new CBarometerFilter(_params);
}

CBarometerFilter::CBarometerFilter(CycDatablockKey _key) :
    CCycFilterBase(_key)
{
    setFilterType("CyC_BAROMETER_FILTER_TYPE");

    // Assign the output data type
    m_OutputDataType = CyC_VECTOR_FLOAT;
}

CBarometerFilter::CBarometerFilter(ConfigFilterParameters _params) :
    CCycFilterBase(_params)
{
    setFilterType("CyC_BAROMETER_FILTER_TYPE");

    // Assign the output data type
    m_OutputDataType = CyC_VECTOR_FLOAT;

    if (!m_CustomParameters["interface"].empty())
    {
        m_ApiType = StringToEnumType(m_CustomParameters["interface"]);
    }
    else
    {
        spdlog::warn("Filter [{}-{}]: CBarometerFilter: No barometer interface type defined. Switching to simulation.", getFilterKey().nCoreID, getFilterKey().nFilterID);
        m_ApiType = Barometer_API_SIM;
    }

    // Register the BetaFlight robot API (shared with e.g. the gps filter)
    if (m_ApiType == Barometer_API_BETAFLIGHT && _params.pSingletonRegistry != nullptr)
    {
#ifdef Build_Robot_BetaFlight
        if (_params.pSingletonRegistry->get<CBetaFlightApi>() == nullptr)
            _params.pSingletonRegistry->registerInstance<CBetaFlightApi>();
        m_pBetaFlight = _params.pSingletonRegistry->get<CBetaFlightApi>();
#else
        spdlog::error("Filter [{}-{}]: CBarometerFilter: betaflight interface selected but Robot_BetaFlight is not built.", getFilterKey().nCoreID, getFilterKey().nFilterID);
#endif
    }
}

CBarometerFilter::~CBarometerFilter()
{
    if (m_bIsEnabled)
        disable();
}

bool CBarometerFilter::enable()
{
    if (!isNetworkFilter() && !isReplayFilter())
    {
        if (m_ApiType == Barometer_API_BETAFLIGHT)
        {
#ifdef Build_Robot_BetaFlight
            if (m_pBetaFlight == nullptr)
            {
                spdlog::error("Filter [{}-{}]: CBarometerFilter: BetaFlight API not available.", getFilterKey().nCoreID, getFilterKey().nFilterID);
                m_bIsEnabled = false;
                return false;
            }

            const std::string port = m_CustomParameters["port"];
            if (port.empty())
            {
                spdlog::error("Filter [{}-{}]: CBarometerFilter: No BetaFlight port defined.", getFilterKey().nCoreID, getFilterKey().nFilterID);
                m_bIsEnabled = false;
                return false;
            }

            // init() is idempotent, so it is safe even if another filter (e.g. gps) already connected
            if (!m_pBetaFlight->init(port.c_str()))
            {
                spdlog::error("Filter [{}-{}]: CBarometerFilter: Can't open BetaFlight port {}", getFilterKey().nCoreID, getFilterKey().nFilterID, port);
                m_bIsEnabled = false;
                return false;
            }
#else
            spdlog::error("Filter [{}-{}]: CBarometerFilter: betaflight interface selected but Robot_BetaFlight is not built.", getFilterKey().nCoreID, getFilterKey().nFilterID);
            m_bIsEnabled = false;
            return false;
#endif
        }

        spdlog::info("Filter [{}-{}]: CBarometerFilter::enable() successful", getFilterKey().nCoreID, getFilterKey().nFilterID);
    }

    m_bIsEnabled = true;

    return true;
}

bool CBarometerFilter::disable()
{
    if (isRunning())
        stop();

    m_bIsEnabled = false;
    return true;
}

bool CBarometerFilter::process()
{
    bool bReturn = false;
    std::vector<float> baro;

    if (m_ApiType == Barometer_API_SIM)
    {
        // [0] = altitude [m], [1] = vertical speed (vario) [m/s]
        baro = { 10.f, 0.5f };
        bReturn = true;
    }
    else if (m_ApiType == Barometer_API_BETAFLIGHT)
    {
#ifdef Build_Robot_BetaFlight
        const CBetaFlightApi::AltitudeData data = m_pBetaFlight->get_latest_altitude();
        if (data.updated)
        {
            // [0] = altitude [m], [1] = vertical speed (vario) [m/s]
            baro = { data.altitude_m, data.vario_ms };
            bReturn = true;
        }
#endif
    }

    if (bReturn)
        updateData(baro);
    
    return bReturn;
}

void CBarometerFilter::loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path)
{
    // Set the processing flag
    m_bIsProcessing = true;

    csv::reader::row row;
    row.parse_line(_datastream_entry, ',');

    // timestamp_stop,sampling_time,data_0,data_1,...
    enum { TS_STOP, SAMPLING_TIME, DATA_START };
    if (row.size() < DATA_START)
    {
        spdlog::error("Filter [{}-{}]: Wrong number of columns. {} provided, but expected at least {}", getFilterKey().nCoreID, getFilterKey().nFilterID, static_cast<int>(row.size()), static_cast<int>(DATA_START));
        m_bIsProcessing = false;
        return;
    }

    const auto tTimestampStop  = row.get<CyC_TIME_UNIT>(TS_STOP);
    const auto tSamplingTime   = row.get<CyC_TIME_UNIT>(SAMPLING_TIME);
    const auto tTimestampStart = tTimestampStop - tSamplingTime;

    std::vector<float> baro;
    for (size_t i = DATA_START; i < row.size(); ++i)
        baro.push_back(row.get<float>(i));

    updateData(baro, std::unordered_map<CycDatablockKey, CyC_TIME_UNIT>(), tTimestampStart, tTimestampStop, tSamplingTime);

    // Unset the processing flag
    m_bIsProcessing = false;
}

int CBarometerFilter::StringToEnumType(const std::string& str_type)
{
    if (str_type.compare("sim") == 0)
        return Barometer_API_SIM;
    else if (str_type.compare("betaflight") == 0)
        return Barometer_API_BETAFLIGHT;

    return Barometer_API_SIM;
}
