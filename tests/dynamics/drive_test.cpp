#include <cstdlib>
#include <iostream>
#include <limits>
#include <type_traits>

#include "autopilot/local_planner/webots_drive.h"

namespace {
    using celeris::local::WebotsDrive;
    using celeris::local::webots_protocol::encode;
    using celeris::local::webots_protocol::Frame;

    static_assert(!std::is_copy_constructible_v<WebotsDrive>);
    static_assert(!std::is_copy_assignable_v<WebotsDrive>);
    static_assert(std::is_nothrow_destructible_v<WebotsDrive>);

    bool check_frames() {
        constexpr Frame reverse{
            'C', 'L', 'P', '1',
            0x00, 0x00, 0x20, 0xc0,
            0x00, 0x00, 0x80, 0x3e
        };
        constexpr Frame forward{
            'C', 'L', 'P', '1',
            0x00, 0x00, 0x80, 0x3f,
            0x00, 0x00, 0x00, 0xbf
        };
        constexpr Frame stop{'C', 'L', 'P', '1'};
        return encode(-2.5f, 0.25f) == reverse &&
            encode(1.0f, -0.5f) == forward &&
            encode(0.0f, 0.0f) == stop;
    }

    bool check_limits() {
        const auto nan = std::numeric_limits<float>::quiet_NaN();
        const auto infinity = std::numeric_limits<float>::infinity();
        for (const float invalid : {nan, infinity, -infinity}) {
            if (encode(invalid, 0.0f) || encode(0.0f, invalid)) {
                return false;
            }
        }
        for (const float sign : {-1.0f, 1.0f}) {
            if (!encode(sign * 20.0f, sign * 0.7f) ||
                encode(sign * 20.01f, 0.0f) ||
                encode(0.0f, sign * 0.701f)) {
                return false;
            }
        }
        return true;
    }
}

int main() {
    if (!check_frames()) {
        std::cerr << "Unexpected Webots CLP1 wire format\n";
        return EXIT_FAILURE;
    }
    if (!check_limits()) {
        std::cerr << "Webots setpoint validation disagrees with receiver limits\n";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
