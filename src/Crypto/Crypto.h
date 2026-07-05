#pragma once
#include <cstdint>
#include <cstring>
#include <sodium.h>
#include "../../include/config.h"

#ifndef MAKE_NONCE_DEFINED
#define MAKE_NONCE_DEFINED
inline void make_nonce(uint8_t nonce[12], uint32_t seq) {
    __builtin_memset(nonce, 0, 12);
    // big-endian seq
    nonce[8]  = (seq >> 24) & 0xFF;
    nonce[9]  = (seq >> 16) & 0xFF;
    nonce[10] = (seq >> 8)  & 0xFF;
    nonce[11] =  seq        & 0xFF;
}
#endif

#ifndef MAKE_AAD_DEFINED
#define MAKE_AAD_DEFINED
// AAD = CID (3B) + SEQ (4B) = 7 byte
inline void make_aad(uint8_t aad[7], uint32_t cid, uint32_t seq) {
    aad[0] = (cid >> 16) & 0xFF;
    aad[1] = (cid >> 8)  & 0xFF;
    aad[2] =  cid        & 0xFF;
    aad[3] = (seq >> 24) & 0xFF;
    aad[4] = (seq >> 16) & 0xFF;
    aad[5] = (seq >> 8)  & 0xFF;
    aad[6] =  seq        & 0xFF;
}
#endif

#ifndef CRYPTO_RESULT_DEFINED
#define CRYPTO_RESULT_DEFINED
struct CryptoResult {
    bool ok;
    int  len;
};
#endif

#define KEY_REFRESH_INTERVAL 1000 

inline void crypto_derive_key(const uint8_t old_key[32], uint8_t new_key[32]) {
    uint8_t salt[16];
    memset(salt, 0, 16);
    memcpy(salt, "fastc-key-v1", 12);

    crypto_generichash_blake2b_salt_personal(
        new_key, 32,
        old_key, 32,
        nullptr, 0,
        salt, nullptr
    );
}

// Decrypt
CryptoResult crypto_decrypt(
    const uint8_t key[32],
    uint32_t cid, uint32_t seq,
    const uint8_t* ciphertext_with_tag, int ciphertext_len,
    uint8_t* out_plaintext
);

// Encrypt
CryptoResult crypto_encrypt(
    const uint8_t key[32],
    uint32_t cid, uint32_t seq,
    const uint8_t* plaintext, int plaintext_len,
    uint8_t* out_buf
);