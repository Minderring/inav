#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "platform.h"

#if defined(USE_MICOVIO) && defined(USE_BLACKBOX) && defined(USE_SDCARD)
#define USE_MICOVIO_LOG
#include "io/asyncfatfs/asyncfatfs.h"

typedef struct {
    uint32_t logNumber;
    uint32_t received;
    uint32_t written;
    uint32_t overflow;
    uint32_t abandoned;
    uint32_t txtDroppedBytes;
    uint32_t ioErrors;
    uint16_t peakPackets;
    bool capturing;
} micovioLogStats_t;

const micovioLogStats_t *micovioLogGetStats(void);
void micovioLogStart(void);
void micovioLogSetFile(afatfsFilePtr_t file, uint32_t logNumber);
void micovioLogSetHeaderComplete(void);
bool micovioLogInSession(void);
bool micovioLogBusy(void);
void micovioLogTxtClosed(void);
void micovioLogStop(void);
void micovioLogPoll(void);
void micovioLogFrame(uint32_t rxTimeUs, const uint8_t *wire, uint16_t length);
bool micovioLogWriteTxt(const uint8_t *bytes, uint32_t length);
uint32_t micovioLogTxtFree(void);
bool micovioLogTxtEmpty(void);
#else
static inline void micovioLogFrame(uint32_t rxTimeUs, const uint8_t *wire, uint16_t length)
{
    (void)rxTimeUs;
    (void)wire;
    (void)length;
}
static inline void micovioLogPoll(void) {}
#endif
