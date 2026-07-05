#ifndef MQTT_UDP_TRANSPORT_BROKERSERVER_H
#define MQTT_UDP_TRANSPORT_BROKERSERVER_H
#include <cstring>
#include <iostream>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <span>
#include "../include/config.h"
#include <sys/types.h>
#include <sys/wait.h>
#include <sys/mman.h>
#include <liburing.h>
#include <thread>

#include "MemManager.h"
#include "Workers.h"
#include "../include/Protocol.h"

using namespace std;
class BrokerServer {
    int epfd = -1;
    int notifyFd = -1;

    int pipe_fd[3];

    fast_c_base_packet *pool = nullptr;

    void spawn_worker(unsigned int core_id,  pid_t *workers_pid,  fast_c_base_packet *w_offset);

public:
    void start(unsigned int n);

    void stop();

    void restart();

    BrokerServer(int p1, int p2, int p3) {
        pipe_fd[0] = p1;
        pipe_fd[1] = p2;
        pipe_fd[2] = p3;
    }


protected:
    unsigned int getRequest();
};
#endif //FAST_C_BROKERSERVER_H