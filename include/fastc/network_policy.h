#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace fastc {

enum class UdpAdmission { kAllowed, kSourceRejected, kRateLimited };

// Bộ lọc IPv4/CIDR + token bucket theo từng IP. Địa chỉ truyền vào ở byte
// order mạng, đúng dạng sockaddr_in::sin_addr.s_addr.
class UdpAdmissionPolicy {
public:
    bool configure(const std::vector<std::string>& allowed_cidrs,
                   double max_datagrams_per_sec, std::string* err = nullptr);
    UdpAdmission admit(uint32_t source_network_order, uint64_t now_ns);

private:
    struct Cidr { uint32_t network = 0; uint32_t mask = 0; };
    struct Bucket { double tokens = 0.0; uint64_t last_ns = 0; };

    static bool parse_cidr(const std::string& text, Cidr* out);

    std::vector<Cidr> allowed_;
    std::unordered_map<uint32_t, Bucket> buckets_;
    double rate_limit_ = 0.0;
};

}  // namespace fastc
