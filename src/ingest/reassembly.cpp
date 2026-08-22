#include "fastc/reassembly.h"

#include <algorithm>
#include <cstring>

#include "fastc/wire.h"

namespace fastc {
namespace {

CsiHeader normalized_header(const CsiHeader& input) {
    CsiHeader h = input;
    h.flags = static_cast<uint8_t>(h.flags & ~kFlagFragmented);
    h.reserved[0] = 0;
    h.reserved[1] = 0;
    return h;
}

bool expired(uint64_t last, uint64_t now, uint64_t timeout) {
    return now > last && now - last > timeout;
}

}  // namespace

CsiReassembler::CsiReassembler(const ReassemblyConfig& cfg) : cfg_(cfg) {
    if (cfg_.max_inflight == 0) cfg_.max_inflight = 1;
    if (cfg_.timeout_ns == 0) cfg_.timeout_ns = 500000000ull;
}

void CsiReassembler::reset() { assemblies_.clear(); }

void CsiReassembler::expire(uint64_t now_ns) {
    assemblies_.erase(
        std::remove_if(assemblies_.begin(), assemblies_.end(),
                       [&](const Assembly& a) {
                           return expired(a.last_update_ns, now_ns,
                                          cfg_.timeout_ns);
                       }),
        assemblies_.end());
}

ReassemblyResult CsiReassembler::push(const uint8_t* datagram, size_t len,
                                      uint64_t source_id, uint64_t now_ns,
                                      std::vector<uint8_t>* out) {
    if (out == nullptr || !csi_fragment_validate(datagram, len, nullptr))
        return ReassemblyResult::kRejected;

    CsiHeader fragment_header{};
    std::memcpy(&fragment_header, datagram, sizeof(fragment_header));
    const uint8_t index = fragment_header.reserved[0];
    const uint8_t count = fragment_header.reserved[1];
    const CsiHeader clean = normalized_header(fragment_header);

    expire(now_ns);
    auto it = std::find_if(
        assemblies_.begin(), assemblies_.end(), [&](const Assembly& a) {
            return a.source_id == source_id &&
                   a.node_id == fragment_header.node_id &&
                   std::equal(a.tx_mac.begin(), a.tx_mac.end(),
                              fragment_header.tx_mac) &&
                   a.seq == fragment_header.seq;
        });

    if (it == assemblies_.end()) {
        if (assemblies_.size() >= cfg_.max_inflight) {
            const auto oldest = std::min_element(
                assemblies_.begin(), assemblies_.end(),
                [](const Assembly& a, const Assembly& b) {
                    return a.last_update_ns < b.last_update_ns;
                });
            assemblies_.erase(oldest);
        }

        Assembly created;
        created.source_id = source_id;
        created.last_update_ns = now_ns;
        created.seq = fragment_header.seq;
        created.node_id = fragment_header.node_id;
        std::copy(fragment_header.tx_mac, fragment_header.tx_mac + 6,
                  created.tx_mac.begin());
        created.frame.assign(csi_frame_size(fragment_header.n_subcarriers), 0u);
        created.seen.assign(count, 0u);
        std::memcpy(created.frame.data(), &clean, sizeof(clean));
        assemblies_.push_back(std::move(created));
        it = assemblies_.end() - 1;
    } else {
        CsiHeader existing{};
        std::memcpy(&existing, it->frame.data(), sizeof(existing));
        if (std::memcmp(&existing, &clean, sizeof(clean)) != 0 ||
            it->seen.size() != count) {
            assemblies_.erase(it);
            return ReassemblyResult::kRejected;
        }
        it->last_update_ns = now_ns;
    }

    const size_t iq_offset =
        static_cast<size_t>(index) * kFragmentIqBytes;
    const size_t iq_len = len - sizeof(CsiHeader);
    uint8_t* destination =
        it->frame.data() + sizeof(CsiHeader) + iq_offset;
    if (it->seen[index] != 0) {
        if (std::memcmp(destination, datagram + sizeof(CsiHeader), iq_len) != 0) {
            assemblies_.erase(it);
            return ReassemblyResult::kRejected;
        }
    } else {
        std::memcpy(destination, datagram + sizeof(CsiHeader), iq_len);
        it->seen[index] = 1u;
        ++it->received;
    }

    if (it->received != it->seen.size())
        return ReassemblyResult::kPending;

    size_t full_len = 0;
    if (!csi_validate(it->frame.data(), it->frame.size(), &full_len) ||
        full_len != it->frame.size()) {
        assemblies_.erase(it);
        return ReassemblyResult::kRejected;
    }
    *out = std::move(it->frame);
    assemblies_.erase(it);
    return ReassemblyResult::kComplete;
}

}  // namespace fastc
