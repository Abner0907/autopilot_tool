#pragma once

#include <cstddef>
#include <cstdint>

// Minimal AES-256 in counter (CTR) mode - the decrypting half of the
// firmware's src/lib/crypto/aes/aes256_ctr.c, kept deliberately close to it
// so the two can be diffed.
//
// The AES core is the classic table-free byte oriented implementation in
// the encryption direction, which is all CTR needs: the keystream is
// produced by encrypting counter blocks, and decryption is the same XOR as
// encryption.
//
// The counter block is  nonce[8] || big-endian block index[8], and the
// keystream is addressed by absolute byte offset, so any part of a stream
// can be generated without keeping state - which is how the logger can
// encrypt in place, and how a decrypter can start anywhere in the file.

constexpr size_t kAes256KeySize = 32;
constexpr size_t kAes256BlockSize = 16;
constexpr size_t kAes256NonceSize = 8;

struct Aes256CtrContext
{
  uint8_t roundKey[240] = {};  // 16 * (rounds + 1), rounds = 14
  uint8_t nonce[kAes256NonceSize] = {};
};

void aes256CtrInit(Aes256CtrContext& ctx, const uint8_t key[kAes256KeySize],
                   const uint8_t nonce[kAes256NonceSize]);

// XORs `len` bytes of `data`, which sit at byte `offset` of the stream,
// with the keystream. Encryption and decryption are the same operation.
void aes256CtrXcrypt(const Aes256CtrContext& ctx, uint64_t offset, uint8_t* data, size_t len);

// One raw ECB block, for the key check value in an encrypted log's header.
void aes256EncryptBlock(const uint8_t key[kAes256KeySize], const uint8_t in[kAes256BlockSize],
                        uint8_t out[kAes256BlockSize]);
