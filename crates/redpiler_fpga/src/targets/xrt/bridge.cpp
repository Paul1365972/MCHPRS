#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "xrt/xrt_device.h"
#if __has_include("xrt/experimental/xrt_ip.h")
#include "xrt/experimental/xrt_ip.h"
#else
#include "experimental/xrt_ip.h"
#endif

constexpr uint32_t REQUEST_LOW = 0x10;
constexpr uint32_t REQUEST_HIGH = 0x14;
constexpr uint32_t STATUS = 0x18;
constexpr uint32_t REPLY = 0x1c;

constexpr uint32_t IDLE = 1 << 0;
constexpr uint32_t REPLY_VALID = 1 << 1;

// The kernel answers within a few clocks, and reading its status takes microseconds.
constexpr int STATUS_READS = 1000000;

std::vector<uint32_t> answer(xrt::ip& kernel, uint64_t request) {
    kernel.write_register(REQUEST_LOW, static_cast<uint32_t>(request));
    kernel.write_register(REQUEST_HIGH, static_cast<uint32_t>(request >> 32));
    std::vector<uint32_t> reply;
    for (int reads = 0; reads < STATUS_READS; reads++) {
        uint32_t status = kernel.read_register(STATUS);
        if (status & REPLY_VALID) {
            reply.push_back(kernel.read_register(REPLY));
            reads = 0;
        } else if (status & IDLE) {
            return reply;
        }
    }
    throw std::runtime_error("the kernel did not finish its reply");
}

int main(int, char** argv) {
    try {
        xrt::device device(0u);
        xrt::ip kernel(device, device.load_xclbin(argv[1]), "mchprs_kernel:{mchprs_kernel_1}");
        uint64_t request;
        while (std::cin.read(reinterpret_cast<char*>(&request), sizeof request)) {
            std::vector<uint32_t> reply = answer(kernel, request);
            std::cout.write(reinterpret_cast<char*>(reply.data()), reply.size() * sizeof(uint32_t));
            std::cout.flush();
        }
    } catch (const std::exception& error) {
        std::cerr << "bridge: " << error.what() << "\n";
        return 1;
    }
}
