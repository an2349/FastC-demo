#include "FastC_handler.h"
#include <cstring>
#include <netinet/in.h>

FastC_handler::FastC_handler(SessionStore* store, FILE* log_file)
    : session_store_(store), log_file_(log_file) {
}

void FastC_handler::set_ret_buffer_callback(void (*cb)(const void* ptr, int bid, void* user), void* user) {
    ret_buf_cb_ = cb;
    ret_buf_user_ = user;
}

void FastC_handler::ret_buffer(const void* ptr, int bid) {
    if (ret_buf_cb_) {
        ret_buf_cb_(ptr, bid, ret_buf_user_);
    }
}

void FastC_handler::process_frames(
    const uint8_t* plaintext,
    int plaintext_len,
    uint32_t seq,
    FILE* log_file)
{
    constexpr int FRAME_HDR_SIZE = sizeof(fast_c_header); // 6B

    const uint8_t* cursor = plaintext;
    const uint8_t* end    = plaintext + plaintext_len;
    int frame_idx = 0;

    while (cursor + FRAME_HDR_SIZE <= end) {
        const auto* fhdr = reinterpret_cast<const fast_c_header*>(cursor);
        cursor += FRAME_HDR_SIZE;

        if (cursor + fhdr->length > end) {
            fprintf(log_file, "[WARN] frame %d malformed: length=%u overflows\n",
                    frame_idx, fhdr->length);
            break;
        }

        const uint8_t* frame_payload = cursor;
        cursor += fhdr->length;

        fprintf(log_file, "[FRAME %d] topic=%u offset=%u len=%u\n",
                frame_idx, fhdr->topic_id, fhdr->offset, fhdr->length);
        frame_idx++;
    }
}

// Replay protection 128-bit sliding window
static bool replay_check(cid_mapping* session, uint32_t seq, FILE* log_file) {
    if (seq == 0) return false;

    uint32_t last = session->last_seq;

    if (last == 0) {
        session->last_seq    = seq;
        session->replay_base = (seq / 128) * 128;
        session->replay_low  = 0;
        session->replay_high = 0;
        uint64_t bit = (uint64_t)1 << (seq % 128);
        if (seq % 128 < 64)
            session->replay_low |= bit;
        else
            session->replay_high |= bit;
        return true;
    }

    if (seq > last) {
        uint32_t new_base = (seq / 128) * 128;
        uint32_t old_base = session->replay_base;

        if (new_base > old_base) {
            uint32_t shift = (new_base - old_base) / 128;
            if (shift >= 1) {
                session->replay_base = new_base;
                session->replay_low  = 0;
                session->replay_high = 0;
            }
        }

        uint64_t bit = (uint64_t)1 << (seq % 128);
        if (seq % 128 < 64)
            session->replay_low |= bit;
        else
            session->replay_high |= bit;

        session->last_seq = seq;
        return true;
    }

    uint32_t base = session->replay_base;
    if (seq < base) {
        fprintf(log_file, "[DROP] seq=%u quá cũ (base=%u)\n", seq, base);
        return false;
    }

    uint64_t bit = (uint64_t)1 << (seq % 128);
    bool is_set;
    if (seq % 128 < 64)
        is_set = (session->replay_low & bit) != 0;
    else
        is_set = (session->replay_high & bit) != 0;

    if (is_set) {
        fprintf(log_file, "[DROP] replay seq=%u\n", seq);
        return false;
    }

    if (seq % 128 < 64)
        session->replay_low |= bit;
    else
        session->replay_high |= bit;
    return true;
}

ProcessResult FastC_handler::process_packet(
    const uint8_t* payload_ptr,
    int payload_res,
    int bid,
    const void* buf_ptr,
    uint32_t& cid_out,
    uint32_t& seq_out,
    uint8_t* out_plaintext,
    int& out_plaintext_len)
{
    constexpr int BASE_HDR_SIZE = sizeof(fast_c_base_header); // 8B
    constexpr int FRAME_HDR_SIZE = sizeof(fast_c_header);     // 6B
    constexpr int TAG_SIZE = 16;

    if (payload_res < BASE_HDR_SIZE + FRAME_HDR_SIZE + TAG_SIZE) {
        ret_buffer(buf_ptr, bid);
        return ProcessResult::MALFORMED;
    }

    if (payload_res > PACKAGE_SIZE) {
        ret_buffer(buf_ptr, bid);
        return ProcessResult::MALFORMED;
    }

    // Parse base header
    const auto* pkg = reinterpret_cast<const fast_c_base_header*>(payload_ptr);
    uint8_t  qos = (pkg->conn_id_and_qos >> 24) & 0xFF;
    uint32_t cid =  pkg->conn_id_and_qos & 0x00FFFFFF;
    uint32_t seq =  pkg->seq;

    cid_out = cid;
    seq_out = seq;

    // Find session
    cid_mapping* session = session_find(session_store_, cid);
    if (!session) {
        fprintf(log_file_, "[NACK] cid=0x%06X not found\n", cid);
        ret_buffer(buf_ptr, bid);
        return ProcessResult::CID_NOT_FOUND;
    }

    // Key derivation on wrap-around
    uint8_t key[32];
    if (seq <= 1000 && session->last_seq > 0 && session->last_seq > 0xFF000000) {
        crypto_derive_key(session->key, key);
        memcpy(session->key, key, 32);
        session->last_seq    = 0;
        session->replay_base = 0;
        session->replay_low  = 0;
        session->replay_high = 0;
        fprintf(log_file_, "[KEY] wrap cid=0x%06X new key\n", cid);
    } else {
        memcpy(key, session->key, 32);
    }

    // Replay check
    if (!replay_check(session, seq, log_file_)) {
        ret_buffer(buf_ptr, bid);
        return ProcessResult::DROP;
    }

    // Decrypt
    const uint8_t* ciphertext     = payload_ptr + BASE_HDR_SIZE;
    int            ciphertext_len = payload_res  - BASE_HDR_SIZE;

    auto result = crypto_decrypt(key, cid, seq, ciphertext, ciphertext_len, out_plaintext);

    if (!result.ok) {
        fprintf(log_file_, "[NACK] bad auth tag cid=0x%06X seq=%u\n", cid, seq);
        ret_buffer(buf_ptr, bid);
        return ProcessResult::DECRYPT_FAIL;
    }

    out_plaintext_len = result.len;

    fprintf(log_file_, "[PKT] cid=0x%06X seq=%u decrypted=%d\n",
            cid, seq, result.len);

    // Process frames (parse header info only, CSI data handled by caller)
    process_frames(out_plaintext, result.len, seq, log_file_);

    ret_buffer(buf_ptr, bid);
    return ProcessResult::OK;
}