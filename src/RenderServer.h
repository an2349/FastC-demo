#ifndef FAST_C_RENDERSERVER_H
#define FAST_C_RENDERSERVER_H

#include <cstdint>
#include <cstring>
#include <iostream>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <thread>
#include <mutex>
#include <vector>
#include <cmath>
#include <ctime>

#include "config.h"

#define RENDER_PORT 8765
#define RENDER_BACKLOG 10
#define RENDER_BUFFER 65536

// === Cấu trúc data từ mỗi node ===
struct NodePerson {
    double distance;
    double motion_score;
    double confidence;
};

// === Cấu trúc Keypoint cho Render ===
struct RenderKeypoint {
    double x;
    double y;
    double z;
    double confidence;
};

// === Cấu trúc kết quả sau trilateration ===
struct RenderPerson {
    int    id;
    double position_x;
    double position_z;
    double motion_score;
    double confidence;
    int    active_nodes; // bao nhiêu node tham gia tính

    // Skeleton data
    RenderKeypoint keypoints[17];
    double bbox_x, bbox_y, bbox_w, bbox_h;
};

// === Cấu trúc node ESP32 ===
struct RenderNode {
    double x;
    double z;
    char label[16];
};

class RenderServer {
    int pipe_fds[3];           // 3 pipe đầu ĐỌC từ CsiWorker
    int server_fd;             // Socket HTTP server
    volatile bool running;

    // Dữ liệu persons hiện tại
    std::mutex data_mutex;
    NodePerson node_persons[3][3];
    int        person_count_per_node[3];
    int        node_active[3];        // 1 = node có dữ liệu, 0 = chưa có
    time_t     node_last_seen[3];

    // Keypoints và bbox từ mỗi node (lưu tạm để copy vào persons sau compute_positions)
    RenderKeypoint node_keypoints[3][3][17]; // [node_idx][person_idx][kp_idx]
    double         node_bboxes[3][3][4];     // [node_idx][person_idx][bbox_x,y,w,h]

    RenderPerson persons[3];   // kết quả sau merge/trilateration
    int          person_count;

    // Node positions (đọc từ config)
    double node_x[3];
    double node_z[3];

    // Node ESP32 positions (có thể kéo thả)
    std::mutex node_mutex;
    RenderNode nodes[3];

    // Internal HTTP response buffers
    char html_page[65536];
    size_t html_len;

    void serve_http(int client_fd);
    void handle_api_persons(int client_fd);
    void handle_api_peaks(int client_fd);
    void handle_api_nodes_get(int client_fd);
    void handle_api_nodes_post(int client_fd, const std::string& body);
    void handle_api_debug(int client_fd);

    static void pipe_reader_thread(RenderServer* self, int pipe_idx);

    void compute_positions();
    bool trilaterate(double x1, double z1, double d1,
                     double x2, double z2, double d2,
                     double x3, double z3, double d3,
                     double& out_x, double& out_z);
    bool bilaterate(double x1, double z1, double d1,
                    double x2, double z2, double d2,
                    double& out_x1, double& out_z1,
                    double& out_x2, double& out_z2);

public:
    RenderServer(int pipe0, int pipe1, int pipe2);
    ~RenderServer();

    void start();
    void stop();
};

#endif //FAST_C_RENDERSERVER_H