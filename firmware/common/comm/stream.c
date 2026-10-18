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

static StreamChannel channels[UART_MODULE_COUNT];

static TypeSlot *find_slot(StreamChannel *c, uint8_t type)
{
    for (uint8_t i = 0; i < c->slotCount; i++)
        if (c->slots[i].type == type) return &c->slots[i];
    return NULL;
}

bool Stream_Accept(UartModule m, uint8_t type)
{
    StreamChannel *c = &channels[m];
    if (find_slot(c, type) != NULL) return true;
    if (c->slotCount >= STREAM_MAX_TYPES) return false;
    c->slots[c->slotCount++].type = type;
    return true;
}

const StreamStats *Stream_Stats(UartModule m)
{
    return &channels[m].stats;
}

// ---- Frame assembly: [START | TYPE | SEQ | LEN | PAYLOAD | CRC] --------------

static void frame_complete(StreamChannel *c)
{
    uint8_t len = c->frame[3];
    uint16_t crcPos = STREAM_HEADER_LEN + len;
    uint16_t received = c->frame[crcPos] | (uint16_t)(c->frame[crcPos + 1] << 8);
    if (Crc16(c->frame, crcPos) != received) { c->stats.errors++; return; }

    uint8_t seq = c->frame[2];              // SEQ counts all frames on the link, of every type
    if (c->rxSeqValid) c->stats.lost += (uint8_t)(seq - c->rxSeq - 1u);   // gap = lost frames (wraps at 255)
    c->rxSeq = seq;
    c->rxSeqValid = true;

    TypeSlot *slot = find_slot(c, c->frame[1]);
    if (slot == NULL) { c->stats.unknownType++; return; }

    slot->latest = (StreamFrame){ .type = c->frame[1], .seq = seq, .len = len };
    for (uint8_t i = 0; i < len; i++) slot->latest.payload[i] = c->frame[STREAM_HEADER_LEN + i];
    slot->fresh = true;                     // overwrites an older frame not taken yet
}

// Drains the UART's receive buffer. Later calls in the same pass find no new bytes.
static void receive(UartModule m)
{
    StreamChannel *c = &channels[m];

    if (UART_TakeOverrun(m)) {              // receive error: current frame is broken
        c->frameLen = 0;
        c->stats.errors++;
    }

    uint8_t b;
    while (UART_ReadByte(m, &b)) {
        if (c->frameLen == 0 && b != STREAM_START) continue;   // searching for the start
        c->frame[c->frameLen++] = b;

        if (c->frameLen < STREAM_HEADER_LEN) continue;
        if (c->frame[3] > STREAM_MAX_PAYLOAD) {                 // impossible length: resynchronise
            c->frameLen = 0;
            c->stats.errors++;
            continue;
        }
        if (c->frameLen == STREAM_HEADER_LEN + c->frame[3] + 2u) {
            frame_complete(c);
            c->frameLen = 0;
        }
    }
}

// ---------------------------------------------------------------- sending

bool Stream_Send(UartModule m, uint8_t type, const uint8_t *payload, uint8_t len)
{
    StreamChannel *c = &channels[m];
    if (len > STREAM_MAX_PAYLOAD) return false;

    uint8_t frame[STREAM_MAX_FRAME];
    uint8_t n = 0;
    frame[n++] = STREAM_START;
    frame[n++] = type;
    frame[n++] = c->txSeq;
    frame[n++] = len;
    for (uint8_t i = 0; i < len; i++) frame[n++] = payload[i];
    uint16_t crc = Crc16(frame, n);
    frame[n++] = (uint8_t)(crc & 0xFF);     // CRC low byte first
    frame[n++] = (uint8_t)(crc >> 8);

    if (!UART_Send(m, frame, n)) { c->stats.sendFailed++; return false; }
    c->txSeq++;                             // only frames actually queued get a number
    return true;
}

// ---------------------------------------------------------------- taking frames

// Drains the receive buffer first, so the newest frame is taken.
bool Stream_Take(UartModule m, uint8_t type, StreamFrame *out)
{
    receive(m);
    TypeSlot *slot = find_slot(&channels[m], type);
    if (slot == NULL || !slot->fresh) return false;
    slot->fresh = false;
    *out = slot->latest;
    return true;
}
