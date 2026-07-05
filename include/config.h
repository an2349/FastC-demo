#ifndef BROKER_CONFIG_H
#define BROKER_CONFIG_H

#define MAX_TOPIC_LEN 128
#define MAX_CONTENT_LEN (10*1024*1024)
#define TIME_OUT 5000

#define MAX_WORKER 1

#define PORT 9999
#define MAX_CONN 100
#define MAX_EVENTS 1000

#define MAX_SIZE 1280
#define MAX_PACKAGE 4096
#define PACKAGE_SIZE 2048
#define BATCH_SIZE  256;

#define HEARTBEAT_MAGIC 0xBB
#define HEARTBEAT_ACK   0xAC
#define NACK_VALUE      0xFFFFFFFF
#define METRICS_PORT    9998
#define MAX_SESSIONS    1024
//#define SLOT_SIZE sizeof(udp_slot_t)

// Node 1 luôn là origin
#define NODE_1_X  -3.0
#define NODE_1_Z  -3.0

// Node 2 và 3 cấu hình theo phòng (đơn vị: mét)
#define NODE_2_X  1.0
#define NODE_2_Z  1.0

#define NODE_3_X  0.0
#define NODE_3_Z  3.0

#define ROOM_MIN_X  -6.0
#define ROOM_MAX_X   6.0
#define ROOM_MIN_Z  -6.0
#define ROOM_MAX_Z   6.0

#define NODE_STALE_TIMEOUT  2
#define CONFIDENCE_THRESHOLD 0.3

#endif //BROKER_CONFIG_H
