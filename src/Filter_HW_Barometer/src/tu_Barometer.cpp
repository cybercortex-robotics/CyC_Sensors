// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CyC_TYPES.h"

void showUsage()
{
    printf("\nUsage:\n"
        "tu_Barometer calibration_file\n\n"
        "  --sim                # Simulated data [default]\n"
        "  --betaflight         # Live BetaFlight data acquisition\n"
        "\n"
        "eg: tu_Barometer --betaflight calibration.cal\n");
    exit(1);
}

int main(int argc, char** argv)
{
    // Do not use scientific notation
    std::cout << std::fixed;
    std::cout << std::setprecision(6);

    return EXIT_SUCCESS;
}
