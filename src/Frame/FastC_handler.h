#ifndef FASTC_MQTT_HANDLER_H
#define FASTC_MQTT_HANDLER_H

#include "../../include/Protocol.h"
#include "../../include/config.h"
#include "../Crypto/Crypto.h"
#include "../SessionStore.h"
#include <cstdio>

enum class ProcessResult {
    OK,
    DROP,
    CID_NOT_FOUND,
    DECRYPT_FAIL,
    MALFORMED,
    HEARTBEAT
};

class FastC_handler {
public:
    FastC_handler(SessionStore* store, FILE* log_file);

    ProcessResult process_packet(
        const uint8_t* payload_ptr,
        int payload_res,
        int bid,
        const void* buf_ptr,
        uint32_t& cid_out,
        uint32_t& seq_out,
        uint8_t* out_plaintext,
        int& out_plaintext_len
    );

    void set_ret_buffer_callback(void (*cb)(const void* ptr, int bid, void* user), void* user);
    void ret_buffer(const void* ptr, int bid);

    static void process_frames(
        const uint8_t* plaintext,
        int plaintext_len,
        uint32_t seq,
        FILE* log_file
    );

private:
    SessionStore* session_store_;
    FILE* log_file_;
    void (*ret_buf_cb_)(const void* ptr, int bid, void* user) = nullptr;
    void* ret_buf_user_ = nullptr;
};

#endif //FASTC_MQTT_HANDLER_H