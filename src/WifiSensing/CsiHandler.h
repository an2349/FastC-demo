
#ifndef FAST_C_CSIHANDLER_H
#define FAST_C_CSIHANDLER_H


#include <fcntl.h>
#include <ostream>
#include <stdlib.h>
#include <unistd.h>
#include <sys/wait.h>
#include <iostream>
class CsiHandler {

    int pipe_fd_from_udp[3];

    int pipe_fd_to_render[3];


    void spawn_workers(unsigned int core_id,  pid_t *workers_pid);


    public:

    CsiHandler(int pipe_fd_from_udp[3], int pipe_fd_to_render[3]);

    void start(int worker);

};


#endif //FAST_C_CSIHANDLER_H
