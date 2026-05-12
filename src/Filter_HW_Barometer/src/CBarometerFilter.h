// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#ifndef CBarometerFilter_H_
#define CBarometerFilter_H_

#include "CyC_TYPES.h"
#include "CCycFilterBase.h"
#ifdef Build_Robot_BetaFlight
#include "CBetaFlightApi.h"
#endif

class CBarometerFilter : public CCycFilterBase
{
public:
    enum BarometerApiType
    {
        BAROMETER_SIM_API = 0,
        BAROMETER_BETAFLIGHT_API = 1,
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
#ifdef Build_Robot_BetaFlight
    std::shared_ptr<CBetaFlightApi> m_pBetaFlight;
#endif
};

#endif /* CBarometerFilter_H_ */
