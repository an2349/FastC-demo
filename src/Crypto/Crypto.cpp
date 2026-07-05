#include "Crypto.h"
#include <sodium.h>

CryptoResult crypto_decrypt(
    const uint8_t key[32], uint32_t cid, uint32_t seq,
    const uint8_t* ciphertext_with_tag, int ciphertext_len,
    uint8_t* out_plaintext)
{
    if (ciphertext_len < 16 || ciphertext_len > PACKAGE_SIZE) {
        return { false, 0 };
    }

    uint8_t nonce[12]; make_nonce(nonce, seq);
    uint8_t aad[7];    make_aad(aad, cid, seq);
    unsigned long long decrypted_len = 0;

    int r = crypto_aead_chacha20poly1305_ietf_decrypt(
        out_plaintext, &decrypted_len,
        nullptr,
        ciphertext_with_tag, ciphertext_len,
        aad, sizeof(aad),
        nonce, key
    );
    return { r == 0, (int)decrypted_len };
}

CryptoResult crypto_encrypt(
    const uint8_t key[32], uint32_t cid, uint32_t seq,
    const uint8_t* plaintext, int plaintext_len,
    uint8_t* out_buf)
{
    uint8_t nonce[12]; make_nonce(nonce, seq);
    uint8_t aad[7];    make_aad(aad, cid, seq);
    unsigned long long encrypted_len = 0;

    int r = crypto_aead_chacha20poly1305_ietf_encrypt(
        out_buf, &encrypted_len,
        plaintext, plaintext_len,
        aad, sizeof(aad),
        nullptr, nonce, key
    );
    return { r == 0, (int)encrypted_len };
}