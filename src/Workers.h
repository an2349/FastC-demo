#ifndef MQTT_UDP_TRANSPORT_WORKERS_H
#define MQTT_UDP_TRANSPORT_WORKERS_H

#include <fcntl.h>
#include <iostream>
#include <liburing.h>
#include <sched.h>
#include <thread>
#include <bits/cpu-set.h>
#include <bits/socket.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <arpa/inet.h>

#include "../include/config.h"
#include "../include/Protocol.h"
#include "SessionStore.h"
#include "Frame/FastC_handler.h"

class Workers {
private:
    uint64_t p =0;
    int w_fd;
    int ebpf_fd;
    struct io_uring w_uring;
    unsigned int w_core_id;
    fast_c_base_packet * w_offset;
    SessionStore* session_store;

    // Pipe to write CSI data to CsiWorker
    int pipe_fd[3];

    struct msghdr w_msg{};

    struct io_uring_buf_ring *w_buf_ring = nullptr;
    size_t w_buf_ring_size = 0;

    // Lưu địa chỉ sender cho mỗi bid
    struct sockaddr_storage sender_store_[MAX_PACKAGE];
    socklen_t               sender_len_[MAX_PACKAGE];

    enum tag_type {
        FILL = 0,
        RECV = 1,
        SEND = 2
    };
    bool setup_any();
    bool setup_socket();
    bool init_uring();
    udp_header *get_udp_header(fast_c_base_packet * packet);
    bool decrypt_udp_offset(fast_c_base_packet* packet, uint16_t offset);
    void pre_read();
public:
    void ret_buffer(void* addr, int buffer_idx);
    Workers(unsigned int id, fast_c_base_packet * w_offset, int ebpf_fd,int pipe_fd_in[3]);

    bool create(unsigned int core_id);
    void working(unsigned int id);
};
#endif //MQTT_UDP_TRANSPORT_WORKERS_H