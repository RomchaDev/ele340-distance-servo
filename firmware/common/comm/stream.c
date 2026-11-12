#include "stream.h"
#include "crc16.h"

typedef struct {
    uint8_t type;
    StreamFrame latest;                     // newest frame of this type
    bool fresh;                             // not taken yet
} TypeSlot;

typedef struct {
    uint8_t frame[STREAM_MAX_FRAME];        // frame being assembled
    uint8_t frameLen;
    TypeSlot slots[STREAM_MAX_TYPES];
    uint8_t slotCount;
    uint8_t rxSeq;                          // SEQ of the last valid frame received
    bool rxSeqValid;                        // false until the first frame
    uint8_t txSeq;                          // SEQ of the next frame sent
    StreamStats stats;
} StreamChannel;

static StreamChannel channels[UART_KEY_COUNT];

static TypeSlot *find_slot(StreamChannel *c, uint8_t type)
{
    for (uint8_t i = 0; i < c->slotCount; i++)
        if (c->slots[i].type == type) return &c->slots[i];
    return NULL;
}

Result Stream_Accept(UartKey key, uint8_t type)
{
    StreamChannel *c = &channels[key];
    if (find_slot(c, type) != NULL) return RESULT(RES_OK);
    if (c->slotCount >= STREAM_MAX_TYPES) return RESULT(RES_ERR_FULL);
    c->slots[c->slotCount++].type = type;
    return RESULT(RES_OK);
}

Result Stream_Stats(UartKey key, StreamStats *out)
{
    *out = channels[key].stats;
    return RESULT(RES_OK);
}

// ---- Frame assembly: [START | TYPE | SEQ | LEN | PAYLOAD | CRC] --------------

static bool frame_complete(StreamChannel *c)       // false: CRC error
{
    uint8_t len = c->frame[3];
    uint16_t crcPos = STREAM_HEADER_LEN + len;
    uint16_t received = c->frame[crcPos] | (uint16_t)(c->frame[crcPos + 1] << 8);
    uint16_t crc;
    Crc16(c->frame, crcPos, &crc);
    if (crc != received) return false;

    uint8_t seq = c->frame[2];              // SEQ counts every frame on the link
    // a gap in SEQ = lost frames; uint8_t arithmetic handles the wrap at 255
    if (c->rxSeqValid) c->stats.lost += (uint8_t)(seq - c->rxSeq - 1u);
    c->rxSeq = seq;
    c->rxSeqValid = true;

    TypeSlot *slot = find_slot(c, c->frame[1]);
    if (slot == NULL) { c->stats.unknownType++; return true; }

    slot->latest = (StreamFrame){ .type = c->frame[1], .seq = seq, .len = len };
    for (uint8_t i = 0; i < len; i++)
        slot->latest.payload[i] = c->frame[STREAM_HEADER_LEN + i];
    slot->fresh = true;                     // overwrites an older frame not taken yet
    return true;
}

// ---------------------------------------------------------------- receiving

// Assembles all bytes waiting on the UART into frames; each frame goes to the slot of its type.
// Called by one operation per UART, so the link errors found here are its own result:
// RES_ERR_LINK with err = errors in this call. The statistics keep the totals.
Result Stream_Poll(UartKey key)
{
    StreamChannel *c = &channels[key];
    int32_t errors = 0;
    bool received = false;

    if (UART_TakeRxError(key).code != RES_OK) {     // receive error: current frame is broken
        c->frameLen = 0;
        errors++;
    }

    uint8_t b;
    while (UART_ReadByte(key, &b).code == RES_OK) {
        if (c->frameLen == 0 && b != STREAM_START) continue;   // searching for the start
        c->frame[c->frameLen++] = b;

        if (c->frameLen < STREAM_HEADER_LEN) continue;
        if (c->frame[3] > STREAM_MAX_PAYLOAD) {     // impossible LEN: resynchronise
            c->frameLen = 0;
            errors++;
            continue;
        }
        if (c->frameLen == STREAM_HEADER_LEN + c->frame[3] + 2u) {
            if (frame_complete(c)) received = true;
            else errors++;
            c->frameLen = 0;
        }
    }

    c->stats.errors += (uint32_t)errors;
    if (errors > 0) return (Result){ .code = RES_ERR_LINK, .err = errors };
    return received ? RESULT(RES_OK) : RESULT(RES_NO_DATA);
}

// Takes the newest frame of one type from its slot; never touches the UART.
Result Stream_Take(UartKey key, uint8_t type, StreamFrame *out)
{
    TypeSlot *slot = find_slot(&channels[key], type);
    if (slot == NULL) return RESULT(RES_ERR_KIND);  // type not accepted
    if (!slot->fresh) return RESULT(RES_NO_DATA);
    slot->fresh = false;
    *out = slot->latest;
    return RESULT(RES_OK);
}

// ---------------------------------------------------------------- sending

Result Stream_Send(UartKey key, uint8_t type, const uint8_t *payload, uint8_t len)
{
    StreamChannel *c = &channels[key];
    if (len > STREAM_MAX_PAYLOAD) return RESULT(RES_ERR_SEND);

    uint8_t frame[STREAM_MAX_FRAME];
    uint8_t n = 0;
    frame[n++] = STREAM_START;
    frame[n++] = type;
    frame[n++] = c->txSeq;
    frame[n++] = len;
    for (uint8_t i = 0; i < len; i++) frame[n++] = payload[i];
    uint16_t crc;
    Crc16(frame, n, &crc);
    frame[n++] = (uint8_t)(crc & 0xFF);     // CRC low byte first
    frame[n++] = (uint8_t)(crc >> 8);

    Result r = UART_Send(key, frame, n);
    if (r.code != RES_OK) return r;
    c->txSeq++;                             // only frames actually queued get a number
    return RESULT(RES_OK);
}
