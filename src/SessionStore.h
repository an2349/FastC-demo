#pragma once
#include "../include/Protocol.h"
#include <cstring>
#include <sys/mman.h>

#define MAX_SESSIONS 1024

struct SessionStore {
    cid_mapping sessions[MAX_SESSIONS];
    uint32_t count;
};

inline SessionStore* session_store_create() {
    void* ptr = mmap(NULL, sizeof(SessionStore),
                     PROT_READ | PROT_WRITE,
                     MAP_ANONYMOUS | MAP_SHARED, -1, 0);
    if (ptr == MAP_FAILED) return nullptr;
    memset(ptr, 0, sizeof(SessionStore));
    return static_cast<SessionStore*>(ptr);
}

inline cid_mapping* session_find(SessionStore* store, uint32_t cid) {
    for (uint32_t i = 0; i < store->count; i++)
        if (store->sessions[i].c_id == cid)
            return &store->sessions[i];
    return nullptr;
}

inline cid_mapping* session_insert(SessionStore* store, uint32_t cid, const uint8_t key[32]) {
    if (store->count >= MAX_SESSIONS) return nullptr;
    auto& s = store->sessions[store->count++];
    s.c_id = cid;
    memcpy(s.key, key, 32);
    s.timestamp = time(nullptr);
    s.last_seq    = 0;
    s.replay_base = 0;
    s.replay_low  = 0;
    s.replay_high = 0;
    return &s;
}