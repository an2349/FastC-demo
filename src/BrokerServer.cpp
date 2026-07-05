#include "BrokerServer.h"
#include "SessionStore.h"


void BrokerServer::start(unsigned int n) {
    mem_manager mm;
    size_t pool_size = (size_t)n *  MAX_PACKAGE * sizeof(fast_c_base_packet);
    pool = mm.setup_mem_package_pool(mm, pool_size);
    if (!pool) {
        cerr << "Mem pool creation failed!" << endl;
        exit(1);
        return;
    }
    pid_t workers[n];
    for (unsigned int core_id = 0; core_id < n; ++core_id) {
        fast_c_base_packet* w_offset = pool + (core_id * MAX_PACKAGE);
       spawn_worker(core_id, workers, w_offset);
    }
    while (true) {
        int status;
        pid_t dead_pid = wait(&status);
        if (dead_pid > 0) {
            if (WIFEXITED(status) && WEXITSTATUS(status) != 0) {
                cerr << "Worker " << dead_pid << " crashed with code " << WEXITSTATUS(status) << endl;
            }
            for (unsigned int i = 0; i < n; ++i) {
                if (workers[i] == dead_pid) {
                    usleep(10000);
                    fast_c_base_packet* w_offset = pool + (i * MAX_PACKAGE);
                    spawn_worker(i, workers , w_offset);
                    break;
                }
            }
        }
    }
}

void BrokerServer::spawn_worker(unsigned int core_id, pid_t *workers_pid, fast_c_base_packet *w_offset) {
    static SessionStore* global_store = nullptr;
    if (!global_store) {
        global_store = session_store_create();
        if (!global_store) {
            std::cerr << "Failed to create SessionStore\n";
            exit(1);
        }
    }

    pid_t pid = fork();
    if (pid == 0) {
        uint8_t exit_code = 0;
        Workers worker(core_id, w_offset, 0, pipe_fd);
        //exit(0);
        if ( !worker.create(core_id)) {
            cerr << "Create worker " << core_id << "fail"<<endl;
            exit_code = 1;
        }
        else {
            worker.working(core_id);
            exit_code = 0;
        }
        exit(exit_code);
    } else if (pid > 0) {
        workers_pid[core_id] = pid;
    } else {
        cerr<<"False in spawn worker "<<core_id;
    }
}