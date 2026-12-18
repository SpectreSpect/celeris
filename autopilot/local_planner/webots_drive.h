#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace celeris::local {
    namespace webots_protocol {
        using Frame = std::array<std::uint8_t, 12>;

        // CLP1, signed speed in m/s, steering angle in radians. Both floats are LE.
        [[nodiscard]]
        std::optional<Frame> encode(float speed_mps, float steering_rad) noexcept;
    }

    /*
        Single-threaded, nonblocking client for the loopback simulator.
        While connecting, send() returns Pending without retaining a target.
        A Sent result means the local TCP stack accepted the whole frame.
        The protocol has no acknowledgement.

        The caller supplies fresh setpoints while armed. A failed write ends
        the session without retrying an old command. The simulator also stops
        on disconnect or after 250 ms without a fresh frame.
    */
    class WebotsDrive {
    public:
        enum class Result { Pending, Sent, Failed };

        WebotsDrive() = default;
        WebotsDrive(const WebotsDrive&) = delete;
        WebotsDrive& operator=(const WebotsDrive&) = delete;

        ~WebotsDrive() noexcept;

        [[nodiscard]]
        Result send(float speed_mps, float steering_rad) noexcept;

        void stop() noexcept;

    private:
        int m_socket = -1;
        bool m_connected = false;

        bool connect_to_simulator() noexcept;

        void disconnect() noexcept;
    };
}
