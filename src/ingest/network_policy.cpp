#include "fastc/network_policy.h"

#include <arpa/inet.h>
#include <errno.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace fastc {

bool UdpAdmissionPolicy::parse_cidr(const std::string& text, Cidr* out) {
    const size_t slash = text.find('/');
    const std::string ip = text.substr(0, slash);
    int prefix = 32;
    if (slash != std::string::npos) {
        if (text.find('/', slash + 1) != std::string::npos) return false;
        const std::string p = text.substr(slash + 1);
        if (p.empty()) return false;
        char* end = nullptr;
        errno = 0;
        const long v = std::strtol(p.c_str(), &end, 10);
        if (errno != 0 || end == p.c_str() || *end != '\0' || v < 0 || v > 32)
            return false;
        prefix = static_cast<int>(v);
    }
    in_addr addr{};
    if (::inet_pton(AF_INET, ip.c_str(), &addr) != 1) return false;
    const uint32_t host = ntohl(addr.s_addr);
    const uint32_t mask = prefix == 0 ? 0u : (0xffffffffu << (32 - prefix));
    out->mask = mask;
    out->network = host & mask;
    return true;
}

bool UdpAdmissionPolicy::configure(const std::vector<std::string>& allowed_cidrs,
                                   double max_datagrams_per_sec,
                                   std::string* err) {
    allowed_.clear();
    buckets_.clear();
    rate_limit_ = max_datagrams_per_sec;
    if (allowed_cidrs.empty() || !std::isfinite(rate_limit_) || rate_limit_ < 1.0) {
        if (err) *err = "allowlist/rate UDP không hợp lệ";
        return false;
    }
    for (const std::string& text : allowed_cidrs) {
        Cidr cidr{};
        if (!parse_cidr(text, &cidr)) {
            if (err) *err = "CIDR nguồn UDP không hợp lệ: " + text;
            allowed_.clear();
            return false;
        }
        allowed_.push_back(cidr);
    }
    return true;
}

UdpAdmission UdpAdmissionPolicy::admit(uint32_t source_network_order,
                                       uint64_t now_ns) {
    const uint32_t host = ntohl(source_network_order);
    bool allowed = false;
    for (const Cidr& c : allowed_) {
        if ((host & c.mask) == c.network) { allowed = true; break; }
    }
    if (!allowed) return UdpAdmission::kSourceRejected;

    auto it = buckets_.find(source_network_order);
    if (it == buckets_.end()) {
        if (buckets_.size() >= 4096) return UdpAdmission::kRateLimited;
        Bucket b;
        b.tokens = rate_limit_;
        b.last_ns = now_ns;
        it = buckets_.emplace(source_network_order, b).first;
    }
    Bucket& b = it->second;
    if (now_ns > b.last_ns) {
        const double elapsed = static_cast<double>(now_ns - b.last_ns) * 1e-9;
        b.tokens = std::min(rate_limit_, b.tokens + elapsed * rate_limit_);
        b.last_ns = now_ns;
    }
    if (b.tokens < 1.0) return UdpAdmission::kRateLimited;
    b.tokens -= 1.0;
    return UdpAdmission::kAllowed;
}

}  // namespace fastc
