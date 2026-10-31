#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>

#include <kord/api/kord.h>
#include <kord/api/kord_receive_interface.h>

namespace {
volatile std::sig_atomic_t running = 1;
constexpr double PI = 3.14159265358979323846;

void on_signal(int) { running = 0; }

double rad_to_deg(double value) { return value * 180.0 / PI; }
}

int main(int argc, char** argv) {
    using kr2::kord::KordCore;
    using kr2::kord::ReceiverInterface;

    const std::string ip = argc > 1 ? argv[1] : "192.168.38.1";
    const unsigned int port = argc > 2 ? static_cast<unsigned int>(std::stoul(argv[2])) : 7582U;
    const unsigned int session = argc > 3 ? static_cast<unsigned int>(std::stoul(argv[3])) : 1U;

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    try {
        auto core = std::make_shared<KordCore>(ip, port, session, kr2::kord::UDP_CLIENT);
        ReceiverInterface receiver(core);

        if (!core->connect()) {
            std::cerr << "ERROR: Cannot connect to KORD controller\n";
            return 2;
        }
        if (!core->waitSync(std::chrono::milliseconds(1000))) {
            std::cerr << "ERROR: No initial KORD heartbeat\n";
            return 3;
        }

        std::cout << "READY" << std::endl;
        unsigned int timeout_count = 0;
        while (running) {
            if (!core->waitSync(std::chrono::milliseconds(100))) {
                if (++timeout_count >= 10) {
                    std::cerr << "ERROR: Lost KORD synchronization\n";
                    return 4;
                }
                continue;
            }
            timeout_count = 0;
            receiver.fetchData();
            const auto q = receiver.getJoint(ReceiverInterface::EJointValue::S_ACTUAL_Q);
            if (q.size() < 7) {
                continue;
            }
            const double master_speed = receiver.getMasterSpeed();
            std::cout << std::fixed << std::setprecision(6)
                      << "J," << rad_to_deg(q[0])
                      << ',' << rad_to_deg(q[1])
                      << ',' << rad_to_deg(q[2])
                      << ',' << rad_to_deg(q[3])
                      << ',' << rad_to_deg(q[4])
                      << ',' << rad_to_deg(q[5])
                      << ',' << rad_to_deg(q[6])
                      << ',' << master_speed
                      << std::endl;
        }
        return 0;
    } catch (const std::exception& exc) {
        std::cerr << "ERROR: " << exc.what() << '\n';
        return 5;
    }
}
