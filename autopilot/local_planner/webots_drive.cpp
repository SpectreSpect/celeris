#include "webots_drive.h"

#include <bit>
#include <cerrno>
#include <cmath>
#include <limits>

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace celeris::local {
    namespace {
        constexpr std::uint16_t simulator_port = 5015;

        void write_float(std::uint8_t* out, float value) noexcept {
            static_assert(std::numeric_limits<float>::is_iec559);
            const auto bits = std::bit_cast<std::uint32_t>(value);
            for (unsigned i = 0; i < 4; ++i) {
                out[i] = static_cast<std::uint8_t>(bits >> (8 * i));
            }
        }

        bool write_frame(int socket, const webots_protocol::Frame& frame) noexcept {
            // A partial frame cannot be followed by a new command on this stream.
            const auto sent = ::send(socket, frame.data(), frame.size(), MSG_NOSIGNAL);
            return sent == static_cast<ssize_t>(frame.size());
        }
    }

    std::optional<webots_protocol::Frame> webots_protocol::encode(
        float speed_mps,
        float steering_rad) noexcept
    {
        if (!std::isfinite(speed_mps) || std::abs(speed_mps) > 20.0f ||
            !std::isfinite(steering_rad) || std::abs(steering_rad) > 0.7f) {
            return std::nullopt;
        }

        Frame frame{'C', 'L', 'P', '1'};
        write_float(frame.data() + 4, speed_mps);
        write_float(frame.data() + 8, steering_rad);
        return frame;
    }

    WebotsDrive::~WebotsDrive() noexcept {
        stop();
    }

    bool WebotsDrive::connect_to_simulator() noexcept {
        m_socket = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_TCP);
        if (m_socket < 0) {
            return false;
        }

        const int enabled = 1;
        if (::setsockopt(m_socket, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)) != 0) {
            return false;
        }

        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(simulator_port);
        const auto* endpoint = reinterpret_cast<const sockaddr*>(&address);
        return ::connect(m_socket, endpoint, sizeof(address)) == 0 || errno == EINPROGRESS;
    }

    WebotsDrive::Result WebotsDrive::send(float speed_mps, float steering_rad) noexcept {
        const auto frame = webots_protocol::encode(speed_mps, steering_rad);
        if (!frame) {
            stop();
            return Result::Failed;
        }
        if (m_socket < 0 && !connect_to_simulator()) {
            disconnect();
            return Result::Failed;
        }

        // A pending handshake must not block the sensor loop. The navigation
        // watchdog bounds it by the same deadline as a control interval.
        pollfd descriptor{m_socket, POLLIN | POLLOUT, 0};
        const int events = ::poll(&descriptor, 1, 0);
        if (!m_connected && events == 0) {
            return Result::Pending;
        }
        // Readability on this one-way connection indicates EOF or a bad peer.
        if (events != 1 || descriptor.revents != POLLOUT || !write_frame(m_socket, *frame)) {
            disconnect();
            return Result::Failed;
        }
        m_connected = true;
        return Result::Sent;
    }

    void WebotsDrive::stop() noexcept {
        if (m_connected) {
            write_frame(m_socket, *webots_protocol::encode(0.0f, 0.0f));
        }
        disconnect();
    }

    void WebotsDrive::disconnect() noexcept {
        m_connected = false;
        if (m_socket >= 0) {
            ::close(m_socket);
            m_socket = -1;
        }
    }
}
