#ifndef CBarometerBetaFlight_H
#define CBarometerBetaFlight_H

#include "CyC_TYPES.h"

class CBarometerBetaFlight
{
public:
    CBarometerBetaFlight() = default;
    ~CBarometerBetaFlight();
    CBarometerBetaFlight(const CBarometerBetaFlight&) = delete;
    CBarometerBetaFlight(CBarometerBetaFlight&&) = delete;
    CBarometerBetaFlight& operator=(const CBarometerBetaFlight&) = delete;
    CBarometerBetaFlight& operator=(CBarometerBetaFlight&&) = delete;
};

#endif //CBarometerBetaFlight_H
