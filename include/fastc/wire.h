// Định dạng gói tin trên dây: thiết bị CSI -> tiến trình ingest.
//
// Khác biệt so với dự án cũ:
//   - số sóng mang là THAM SỐ, không cứng 64 -> lên 40/160/320 MHz không phải
//     đổi định dạng
//   - mang RSSI, AGC, dấu thời gian thiết bị, số thứ tự: tất cả đều là thứ
//     tầng DSP cần mà định dạng cũ không có (dẫn tới phải bịa rssi = -62)
//   - mang địa chỉ máy phát: bắt buộc cho topology nhiều máy phát, vì node
//     phải biết gói đến từ TX nào mới gán đúng liên kết
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace fastc {

inline constexpr uint8_t kWireMagic0 = 'F';
inline constexpr uint8_t kWireMagic1 = 'C';
inline constexpr uint8_t kWireVersion = 2;

// Số sóng mang tối đa hỗ trợ (320 MHz / 802.11be dùng FFT 4096 điểm).
inline constexpr uint16_t kMaxSubcarriers = 4096;

// Kích thước tối đa một bản ghi CSI trên dây.
inline constexpr size_t kMaxWirePayload = 32u + kMaxSubcarriers * 4u;
// Mỗi datagram ứng dụng nằm dưới MTU Ethernet 1500 sau khi cộng IP/UDP.
inline constexpr size_t kFragmentIqBytes = 1200u;

enum WireFlags : uint8_t {
    kFlagNone = 0,
    kFlagLosPresent = 1u << 0,  // thiết bị báo có đường truyền thẳng
    kFlagFragmented = 1u << 1,  // reserved[0]=index, reserved[1]=count
};

#pragma pack(push, 1)
struct CsiHeader {
    uint8_t magic[2];        // "FC"
    uint8_t version;         // kWireVersion
    uint8_t node_id;         // 1..N, node NHẬN gói này

    uint32_t seq;            // tăng đơn điệu, để phát hiện mất gói
    uint64_t t_device_ns;    // đồng hồ thiết bị lúc bắt gói

    uint16_t n_subcarriers;  // 64 / 128 / 512 / 4096
    uint16_t bandwidth_mhz;  // 20 / 40 / 80 / 160 / 320

    int8_t rssi_dbm;
    uint8_t agc_gain;
    uint8_t antenna_idx;
    uint8_t flags;

    uint8_t tx_mac[6];       // AI phát gói này
    uint8_t reserved[2];
};
#pragma pack(pop)

static_assert(sizeof(CsiHeader) == 32, "CsiHeader phải đúng 32 byte trên dây");
inline constexpr size_t kMaxCsiDatagram =
    sizeof(CsiHeader) + kFragmentIqBytes;

// Ngay sau header là n_subcarriers cặp int16 (real, imag), little-endian.
inline size_t csi_frame_size(uint16_t n_subcarriers) {
    return sizeof(CsiHeader) + static_cast<size_t>(n_subcarriers) * 4u;
}

inline uint8_t csi_fragment_count(uint16_t n_subcarriers) {
    if (n_subcarriers == 0 || n_subcarriers > kMaxSubcarriers) return 0;
    const size_t iq_bytes = static_cast<size_t>(n_subcarriers) * 4u;
    return static_cast<uint8_t>(
        (iq_bytes + kFragmentIqBytes - 1u) / kFragmentIqBytes);
}

inline size_t csi_fragment_size(uint16_t n_subcarriers, uint8_t index) {
    const uint8_t count = csi_fragment_count(n_subcarriers);
    if (count < 2 || index >= count) return 0;
    const size_t iq_bytes = static_cast<size_t>(n_subcarriers) * 4u;
    const size_t offset = static_cast<size_t>(index) * kFragmentIqBytes;
    return sizeof(CsiHeader) +
           std::min(kFragmentIqBytes, iq_bytes - offset);
}

// Kiểm tra một buffer thô có phải bản ghi CSI hợp lệ không.
// Trả về true và ghi ra kích thước thật; false nếu dị dạng.
inline bool csi_validate(const uint8_t* buf, size_t len, size_t* out_size) {
    if (len < sizeof(CsiHeader)) return false;
    const CsiHeader* h = reinterpret_cast<const CsiHeader*>(buf);
    if (h->magic[0] != kWireMagic0 || h->magic[1] != kWireMagic1) return false;
    if (h->version != kWireVersion) return false;
    if (h->n_subcarriers == 0 || h->n_subcarriers > kMaxSubcarriers) return false;
    if (h->node_id == 0) return false;
    if ((h->flags & kFlagFragmented) != 0) return false;
    const size_t need = csi_frame_size(h->n_subcarriers);
    if (len < need) return false;
    if (out_size) *out_size = need;
    return true;
}

inline bool csi_fragment_validate(const uint8_t* buf, size_t len,
                                  size_t* out_size = nullptr) {
    if (buf == nullptr || len < sizeof(CsiHeader)) return false;
    CsiHeader h{};
    std::memcpy(&h, buf, sizeof(h));
    if (h.magic[0] != kWireMagic0 || h.magic[1] != kWireMagic1 ||
        h.version != kWireVersion || h.node_id == 0 ||
        h.n_subcarriers == 0 || h.n_subcarriers > kMaxSubcarriers ||
        (h.flags & kFlagFragmented) == 0) {
        return false;
    }
    const uint8_t expected_count = csi_fragment_count(h.n_subcarriers);
    const uint8_t index = h.reserved[0];
    const uint8_t count = h.reserved[1];
    if (expected_count < 2 || count != expected_count || index >= count)
        return false;
    const size_t need = csi_fragment_size(h.n_subcarriers, index);
    if (need == 0 || len != need) return false;
    if (out_size) *out_size = need;
    return true;
}

// Tạo một mảnh từ khung đầy đủ. Không cấp phát; caller cấp kMaxCsiDatagram.
inline bool csi_write_fragment(const uint8_t* frame, size_t frame_len,
                               uint8_t index, uint8_t* out,
                               size_t out_capacity, size_t* out_len) {
    size_t need_full = 0;
    if (frame == nullptr || out == nullptr ||
        !csi_validate(frame, frame_len, &need_full) ||
        need_full != frame_len) {
        return false;
    }
    CsiHeader h{};
    std::memcpy(&h, frame, sizeof(h));
    const uint8_t count = csi_fragment_count(h.n_subcarriers);
    const size_t frag_len = csi_fragment_size(h.n_subcarriers, index);
    if (count < 2 || frag_len == 0 || out_capacity < frag_len) return false;

    h.flags = static_cast<uint8_t>(h.flags | kFlagFragmented);
    h.reserved[0] = index;
    h.reserved[1] = count;
    std::memcpy(out, &h, sizeof(h));
    const size_t offset = static_cast<size_t>(index) * kFragmentIqBytes;
    std::memcpy(out + sizeof(h), frame + sizeof(h) + offset,
                frag_len - sizeof(h));
    if (out_len) *out_len = frag_len;
    return true;
}

}  // namespace fastc
