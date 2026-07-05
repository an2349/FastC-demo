#include "Workers.h"

struct ws_base_packet;

Workers::Workers(unsigned int core_id, fast_c_base_packet *w_offset, int ebpf_fd, int pipe_fd_in[3])
    : w_fd(-1), w_core_id(core_id), w_offset(w_offset), ebpf_fd(ebpf_fd) {
    pipe_fd[0] = pipe_fd_in[0];
    pipe_fd[1] = pipe_fd_in[1];
    pipe_fd[2] = pipe_fd_in[2];
}

bool Workers::create(unsigned int core_id) {
    if (!setup_any()) {
        std::cerr << "F CPU" << std::endl;
        return false;
    }
    if (!setup_socket()) {
        std::cerr << "F Socket ";
        return false;
    }
    if (!init_uring()) {
        std::cerr << "F Uring";
        return false;
    }
    std::cout << "Succes at Worker " << core_id << std::endl;
    return true;
}

bool Workers::setup_any() {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(w_core_id % std::thread::hardware_concurrency(), &cpuset);
    if (sched_setaffinity(0, sizeof(cpuset), &cpuset) == -1) {
        std::cerr << "F CPU " << std::endl;
        return false;
    }
    return true;
}

bool Workers::setup_socket() {
    struct sockaddr_in address; // ipv4
    if ((w_fd = socket(AF_INET, SOCK_DGRAM, 0)) < 0) {
        std::cerr << " loi o socket\n";
        return false;
    }
    int opt = 1;
    if (setsockopt(w_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
        std::cerr << "setsockopt SO_REUSEADDR failed\n";
    }

#ifdef SO_REUSEPORT
    if (setsockopt(w_fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt)) < 0) {
        std::cerr << "setsockopt SO_REUSEPORT failed\n";
    }
#endif

    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(PORT);

    if (bind(w_fd, (struct sockaddr *)&address, sizeof(address)) < 0) {
        std::cerr << "loi o bind port\n";
        return false;
    }

    fcntl(w_fd, F_SETFL, fcntl(w_fd, F_GETFL, 0) | O_NONBLOCK);
    return true;
}

bool Workers::init_uring() {
    if (io_uring_queue_init(MAX_PACKAGE, &w_uring, 0) < 0) {
        std::cerr << "F IORING_SETUP\n";
        return false;
    }

    size_t ring_size = sizeof(struct io_uring_buf_ring) + MAX_PACKAGE * sizeof(struct io_uring_buf);

    w_buf_ring = (struct io_uring_buf_ring*)mmap(NULL, ring_size,
                                                 PROT_READ | PROT_WRITE,
                                                 MAP_ANONYMOUS | MAP_SHARED,
                                                 -1, 0);
    if (w_buf_ring == MAP_FAILED) {
        std::cerr << "F mmap buf_ring failed\n";
        return false;
    }

    struct io_uring_buf_reg reg = {
        .ring_addr = (uint64_t)w_buf_ring,
        .ring_entries = MAX_PACKAGE,
        .bgid = (uint16_t)w_core_id
    };
    if (io_uring_register_buf_ring(&w_uring, &reg, 0) < 0) {
        std::cerr << "F register_buf_ring\n";
        return false;
    }

    io_uring_buf_ring_init(w_buf_ring);
    for (int i = 0; i < MAX_PACKAGE; i++) {
        void* addr = (uint8_t*)w_offset + (i * PACKAGE_SIZE);
        io_uring_buf_ring_add(w_buf_ring, addr, PACKAGE_SIZE, i, io_uring_buf_ring_mask(MAX_PACKAGE), i);
    }

    io_uring_buf_ring_advance(w_buf_ring, MAX_PACKAGE);

    w_msg.msg_name    = nullptr;
    w_msg.msg_namelen = sizeof(sockaddr_storage);
    w_msg.msg_iov     = nullptr;
    w_msg.msg_iovlen  = 0;

    return true;
}

void Workers::pre_read() {
    struct io_uring_sqe *sqe = io_uring_get_sqe(&w_uring);
    if (!sqe) return;
    io_uring_prep_recvmsg_multishot(sqe, w_fd, &w_msg, 0);
    sqe->flags |= IOSQE_BUFFER_SELECT;
    sqe->buf_group = w_core_id;
    io_uring_sqe_set_data(sqe, (void*)RECV);
}

void Workers::ret_buffer(void* addr, int buffer_idx) {
    io_uring_buf_ring_add(
        w_buf_ring, addr, PACKAGE_SIZE,
        buffer_idx, io_uring_buf_ring_mask(MAX_PACKAGE), 0
    );
    io_uring_buf_ring_advance(w_buf_ring, 1);
}

void Workers::working(unsigned int id) {
    std::cout << "Worker " << id << " loop started\n";
    struct io_uring_cqe *cqes[MAX_PACKAGE];

    FILE* log_file = fopen("log.log", "a");
    if (!log_file) {
        std::cerr << "F open log.log\n";
        return;
    }

    pre_read();
    io_uring_submit(&w_uring);

    while (true) {
        struct io_uring_cqe *cqe_ptr;
        if (io_uring_wait_cqe(&w_uring, &cqe_ptr) < 0) continue;

        unsigned int count = io_uring_peek_batch_cqe(&w_uring, cqes, MAX_PACKAGE);

        for (unsigned int i = 0; i < count; i++) {
            struct io_uring_cqe *cqe = cqes[i];
            int res = cqe->res;


            if (!(cqe->flags & IORING_CQE_F_MORE)) {
                pre_read();
            }

            if (res < 0) {
                std::cerr << "CQE error: " << res << "\n";
                continue;
            }

            if (res > 0 && (cqe->flags & IORING_CQE_F_BUFFER)) {
                int bid = cqe->flags >> 16;


                uint8_t* raw_buf_addr = (uint8_t*)w_offset + (bid * PACKAGE_SIZE);

                struct io_uring_recvmsg_out *hdr = io_uring_recvmsg_validate((void*)raw_buf_addr, res, &w_msg);
                if (!hdr) {
                    ret_buffer(raw_buf_addr, bid);
                    continue;
                }

                if (hdr->flags & MSG_TRUNC) {
                    ret_buffer(raw_buf_addr, bid);
                    continue;
                }


                int payload_res = io_uring_recvmsg_payload_length(hdr, res, &w_msg);
                if (payload_res <= 0) {
                    ret_buffer(raw_buf_addr, bid);
                    continue;
                }

  
                const uint8_t* payload_base_ptr = (const uint8_t*)io_uring_recvmsg_payload(hdr, &w_msg);


                constexpr int MIN_HDR_SIZE = sizeof(fast_c_base_header) + sizeof(fast_c_header);
                if (payload_res < MIN_HDR_SIZE) {
                    ret_buffer(raw_buf_addr, bid);
                    continue;
                }
                if (payload_res > MAX_SIZE) {
                    ret_buffer(raw_buf_addr, bid);
                    continue;
                }


                const auto* pkg  = reinterpret_cast<const fast_c_base_header*>(payload_base_ptr);
                const auto* mqtt = reinterpret_cast<const fast_c_header*>(payload_base_ptr + sizeof(fast_c_base_header));


                const uint8_t* app_payload = payload_base_ptr + MIN_HDR_SIZE;


                uint32_t native_conn_id_and_qos = ntohl(pkg->conn_id_and_qos);
                uint8_t  qos  = (native_conn_id_and_qos >> 24) & 0xFF;
                uint32_t c_id =  native_conn_id_and_qos & 0x00FFFFFF;
                uint32_t seq  = ntohl(pkg->seq);

                uint16_t topic_id = ntohs(mqtt->topic_id);
                uint16_t mqtt_len = ntohs(mqtt->length);


                int app_payload_len = payload_res - MIN_HDR_SIZE;
                if (mqtt_len > 0 && mqtt_len < app_payload_len) {
                    app_payload_len = mqtt_len;
                }


                fprintf(log_file,
                        "[PKG_HDR]  conn_id=0x%06X qos=0x%02X seq=%u\n"
                        "[FAST_HDR] topic_id=%u length=%u\n"
                        "[PAYLOAD] ",
                        c_id, qos, seq, topic_id, mqtt_len);

                for (int j = 0; j < app_payload_len; j++)
                    fprintf(log_file, "%02X ", app_payload[j]);
                fprintf(log_file, "\n\n");
                fflush(log_file);

                std::cout<<"chua bi crash1\n";


                if (app_payload_len >= (int)sizeof(csi_packet)) {
                    std::cout<<"chua bi crash2\n";
                    const auto* matran = reinterpret_cast<const csi_packet*>(app_payload);


                    const uint8_t* pipe_write_ptr = (const uint8_t*)matran + 1;
                    size_t pipe_write_sz = sizeof(csi_packet) - 1;

                    std::cout<<"chua bi crash3\n";
                    if (matran->node_id == 0x01) {
                        write(pipe_fd[0], pipe_write_ptr, pipe_write_sz);
                        std::cout<<"chua bi crash4\n";
                    } else if (matran->node_id == 0x02) {
                        write(pipe_fd[1], pipe_write_ptr, pipe_write_sz);
                    } else if (matran->node_id == 0x03) {
                        write(pipe_fd[2], pipe_write_ptr, pipe_write_sz);
                    }
                }

                // Trả lại buffer về cho Ring quản lý sau khi đã xử lý xong gói tin hiện tại
                ret_buffer(raw_buf_addr, bid);
            }
        }

        // Tiến lùi hàng đợi CQE tập trung một lần và submit chu kỳ làm việc tiếp theo
        io_uring_cq_advance(&w_uring, count);
        io_uring_submit(&w_uring);
    }

    fclose(log_file);
}
