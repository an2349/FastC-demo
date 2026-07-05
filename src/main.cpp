//Sin alba, busco el brillo del ocaso
#include <thread>
#include "BrokerServer.h"
#include "../include/config.h"
#include "WifiSensing/CsiHandler.h"
#include "RenderServer.h"

    int main() {
        unsigned int n = std::thread::hardware_concurrency();
        if (n == 0) n = 1;
        if (n >=MAX_WORKER) n = MAX_WORKER;

        int pipe_udp_to_csi[3][2];

        int pipe_csi_to_rd[3][2];

        for (int i = 0; i < 3; i++) {
            if (pipe(pipe_udp_to_csi[i]) < 0 || pipe(pipe_csi_to_rd[i]) < 0) {
                cerr << "Tạo pipe thất bại!" << endl;
                exit(1);
            }
        }


        pid_t csi_pid = fork();
        if (csi_pid < 0) { exit(1); }
        if (csi_pid == 0) {
            for (int i = 0; i < 3; i++) {
                close(pipe_udp_to_csi[i][1]); // Ghi từ Broker->csi
                close(pipe_csi_to_rd[i][0]); // Đọc từ csi->Render
            }
            //
            //lxu li
            int csi_inputs[3]  = { pipe_udp_to_csi[0][0], pipe_udp_to_csi[1][0], pipe_udp_to_csi[2][0] }; // 3 đầu ĐỌC
            int csi_outputs[3] = { pipe_csi_to_rd[0][1], pipe_csi_to_rd[1][1], pipe_csi_to_rd[2][1] };    // 3 đầu GHI

            CsiHandler csi(csi_inputs, csi_outputs);
            csi.start(3); // <<< BỎ COMMENT: chạy CSI handler thật, nếu không pipe không ai đọc → crash

            exit(0);
        }

        pid_t render_pid = fork();
        if (render_pid < 0) { exit(1); }
        if (render_pid == 0) {
            for (int i = 0; i < 3; i++) {
                close(pipe_udp_to_csi[i][1]); // Ghi từ Broker->csi
                close(pipe_csi_to_rd[i][1]); // Ghi từ csi->Render
                close(pipe_udp_to_csi[i][0]); // Đọc từ Broker->csi
            }
            // Render process: HTTP server với 3D viewer
            {
                int render_pipes[3] = { pipe_csi_to_rd[0][0], pipe_csi_to_rd[1][0], pipe_csi_to_rd[2][0] };
                RenderServer render(render_pipes[0], render_pipes[1], render_pipes[2]);
                render.start();
            }
            exit(0);
        }


        for (int i = 0; i < 3; i++) {
            close(pipe_udp_to_csi[i][0]); // Đọc từ Broker->csi
            close(pipe_csi_to_rd[i][0]); // Đọc từ csi->Render
            close(pipe_csi_to_rd[i][1]); // Ghi từ csi ->Render
        }
        BrokerServer broker(pipe_udp_to_csi[0][1], pipe_udp_to_csi[1][1], pipe_udp_to_csi[2][1]);
        broker.start(n);

        return 0;
    }