// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#ifndef CBarometerFilter_H_
#define CBarometerFilter_H_

#include "CyC_TYPES.h"
#include "CCycFilterBase.h"
#include "os/CSingletonRegistry.h"
#ifdef Build_Robot_BetaFlight
#include "CBetaFlightApi.h"
#endif

class CBarometerFilter : public CCycFilterBase
{
public:
    enum BarometerApiType
    {
        Barometer_API_SIM = 0,
        Barometer_API_BETAFLIGHT = 1,
    };

public:
    explicit CBarometerFilter(CycDatablockKey _key);
    explicit CBarometerFilter(ConfigFilterParameters _params);
    ~CBarometerFilter() override;

    bool enable() override;
    bool disable() override;

private:
    bool	    process() override;
    void        loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path) override;
    static int  StringToEnumType(const std::string& _str_type);

private:
    CyC_INT m_ApiType = Barometer_API_SIM;

#ifdef Build_Robot_BetaFlight
    std::shared_ptr<CBetaFlightApi> m_pBetaFlight;
#endif
};

#endif /* CBarometerFilter_H_ */
