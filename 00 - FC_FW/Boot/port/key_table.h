/**
 * @file  key_table.h
 * @brief The public keys MCUboot accepts, from the file chosen at build time (KEY_C). Included once by each bootloader and by the
 *        application that checks the received images.
 *
 *  - keys/dev_pubkey.c: the development key. Its private half is in the repository, it is NOT a secret. Local and CI builds;
 *  - keys/release_pubkeys.c: the release key and the reserve one (ADR 0025). An image signed with either is accepted.
 */
#include "bootutil/sign_key.h"
#include KEY_C

const struct bootutil_key bootutil_keys[] = {
    { ecdsa_pub_key, &ecdsa_pub_key_len },
#ifdef KEY_RESERVE
    { ecdsa_reserve_key, &ecdsa_reserve_key_len },
#endif
};
const int bootutil_key_cnt = sizeof bootutil_keys / sizeof bootutil_keys[0];
