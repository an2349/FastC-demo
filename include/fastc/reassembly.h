// Ghép các mảnh CSI UDP thành một CsiHeader + IQ đầy đủ.
#pragma once

#include <cstddef>
#include <array>
#include <cstdint>
#include <vector>

namespace fastc {

enum class ReassemblyResult {
    kRejected,
    kPending,
    kComplete,
};

struct ReassemblyConfig {
    size_t max_inflight = 64;
    uint64_t timeout_ns = 500000000ull;
};

class CsiReassembler {
public:
    explicit CsiReassembler(const ReassemblyConfig& cfg = {});

    // source_id phải ổn định cho một nguồn UDP (IPv4 được biểu diễn bằng
    // sin_addr.s_addr). `out` chỉ bị thay đổi khi trả kComplete.
    ReassemblyResult push(const uint8_t* datagram, size_t len,
                          uint64_t source_id, uint64_t now_ns,
                          std::vector<uint8_t>* out);
    void expire(uint64_t now_ns);
    void reset();
    size_t inflight() const { return assemblies_.size(); }

private:
    struct Assembly {
        uint64_t source_id = 0;
        uint64_t last_update_ns = 0;
        uint32_t seq = 0;
        uint8_t node_id = 0;
        std::array<uint8_t, 6> tx_mac{};
        size_t received = 0;
        std::vector<uint8_t> frame;
        std::vector<uint8_t> seen;
    };

    ReassemblyConfig cfg_;
    std::vector<Assembly> assemblies_;
};

}  // namespace fastc
