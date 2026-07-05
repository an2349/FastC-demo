#ifndef BROKER_PROTOCOL_H
#define BROKER_PROTOCOL_H
#include <cstdint>
#include <ctime>

#include "config.h"

struct connection_stream {
};

struct connection_state {
    uint8_t type;
    uint32_t conn_id; // 4 bytes
    uint32_t topic_id; //4
    uint16_t topic_len; // 2 bytes
    uint16_t last_active; // 2 bytes
    uint32_t package_number; // 4 bytes
    uint8_t request_type; // 1 byte
    uint16_t index; //2
} __attribute__((aligned(32)));




struct __attribute__((packed)) udp_header {
    uint16_t src_port;
    uint16_t dst_port;
    uint16_t length;
    uint16_t checksum;
};

struct __attribute__((packed))  fast_c_base_header{
    uint32_t conn_id_and_qos ;//1 byte qos + 3 bytes cid
    uint32_t seq; //4
    //uint8_t auth_tag[16]; //16 mov to end of packet
};//9?
//qos :  1000 0000 + 3 byte c_ids

struct __attribute__((packed)) fast_c_header {
    uint16_t topic_id;//2
    uint16_t offset;//2
    uint16_t length;//2
};//6?

struct __attribute__((packed)) fast_c_t {
    fast_c_header header;
    uint8_t payload[];
};
/*typedef struct {
    udp_header udp_header;//8
    my_package_header package_header;
    uint8_t padding[52];
    uint8_t payload[1984]; //Payload
} __attribute__((aligned(64))) udp_packet_t;*/

typedef struct {
    uint8_t raw[PACKAGE_SIZE];
} __attribute__((aligned(64))) fast_c_base_packet;

struct __attribute__((packed)) csi_packet {
    uint8_t  node_id;        // 1 byte — ESP32 nào gửi (0x01 hoặc 0x02)
    int16_t  beams[64][2];   // 256 byte — real + imag mỗi beam
};

typedef struct __attribute__((packed)) virtual_vector{
    int32_t    real_num;
    int32_t    quadr;
};

struct  __attribute__((packed)) csi_subcarrier {
     double amp;
     double phase;
};

/*
struct __attribute__((packed)) cid_mapping{//32
    uint32_t c_id;//4
    uint32_t worker_id;//4
    time_t timestamp; //8
    __uint128_t key;//16
};
*/

struct __attribute__((packed)) cid_mapping{
    uint32_t c_id;//4
    uint32_t worker_id;//4
    time_t timestamp; //8
    uint8_t key[32];//32
    uint32_t last_seq;         // seq lớn nhất từng thấy
    uint32_t replay_base;      // base của sliding window 
    uint64_t replay_low;      
    uint64_t replay_high;     
};

#endif //BROKER_PROTOCOL_H
