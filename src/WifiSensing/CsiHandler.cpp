
#include "CsiHandler.h"

#include <cstdint>

#include "Worker/CsiWorker.h"


CsiHandler::CsiHandler(int pipe_fd_from_udp_in[3], int pipe_fd_to_render_in[3]) {

    pipe_fd_from_udp[0] = pipe_fd_from_udp_in[0];
    pipe_fd_from_udp[1] = pipe_fd_from_udp_in[1];
    pipe_fd_from_udp[2] = pipe_fd_from_udp_in[2];


    pipe_fd_to_render[0] = pipe_fd_to_render_in[0];
    pipe_fd_to_render[1] = pipe_fd_to_render_in[1];
    pipe_fd_to_render[2] = pipe_fd_to_render_in[2];
}


void CsiHandler::start(int max_woker) {

    pid_t workers[max_woker];

    for (unsigned int core_id = 0; core_id < max_woker; ++core_id) {
        spawn_workers(core_id+1, workers);
    }

    while (true) {

        int status;

        pid_t dead_pid = wait(&status);
        if (dead_pid > 0) {
            if (WIFEXITED(status) && WEXITSTATUS(status) != 0) {
                std::cerr << "Worker " << dead_pid << " crashed with code " << WEXITSTATUS(status) << std::endl;
            }

            for (unsigned int i = 0; i < max_woker; ++i) {
                if (workers[i] == dead_pid) {
                    usleep(10000);
                    spawn_workers(i+1, workers);
                    break;
                }
            }
        }
    }

}

void CsiHandler::spawn_workers(unsigned int core_id, pid_t *workers_pid) {
    pid_t pid = fork();
    if (pid == 0) {
        // Ánh xạ core_id (1, 2, 3) thành index của pipe (0, 1, 2)
        unsigned int pipe_idx = core_id - 1;

        // Đóng các đầu pipe của các worker khác
        for (int j = 0; j < 3; j++) {
            if (j != pipe_idx) {
                close(pipe_fd_from_udp[j]);
                close(pipe_fd_to_render[j]);
            }
        }
        CsiWorker worker(core_id, pipe_fd_from_udp[pipe_idx],pipe_fd_to_render[pipe_idx]);
        worker.working();

        int exit_code = 0;
        exit(exit_code);

    } else if (pid > 0) {
        workers_pid[core_id - 1] = pid;
        close(pipe_fd_to_render[core_id - 1]);
    }
    else {
        std::cerr<<"False in spawn worker "<<core_id<<std::endl;
    }
}