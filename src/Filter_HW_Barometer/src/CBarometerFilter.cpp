// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CBarometerFilter.h"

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
}

CBarometerFilter::~CBarometerFilter()
{
    if (m_bIsEnabled)
        disable();

    delete this->m_pSensorModel;
}

bool CBarometerFilter::enable()
{
    if (!isNetworkFilter())
    {
        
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
    
    return true;
}

void CBarometerFilter::loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path)
{}

int CBarometerFilter::StringToEnumType(const std::string& str_type)
{
    if (str_type.compare("sim") == 0)
        return BAROMETER_SIM_API;
    else if (str_type.compare("betaflight") == 0)
        return BAROMETER_BETAFLIGHT_API;

    return BAROMETER_SIM_API;
}
