#ifndef MQTT_UDP_TRANSPORT_MEM_MANAGER_H
#define MQTT_UDP_TRANSPORT_MEM_MANAGER_H

#include <cstdio>
#include <cstring>
#include <sys/mman.h>
#include <fstream>
#include "../include/Protocol.h"

struct mem_manager {
    uint8_t retry =0;
    static fast_c_base_packet *setup_mem_package_pool( mem_manager& mm, size_t pool_size);
    //static cid_mapping *setup_cid_mapping( mem_manager& mm, size_t pool_size);
    static bool request_hugepages(int num_pages);
};
#endif //FAST_C_MEM_MANAGER_H
