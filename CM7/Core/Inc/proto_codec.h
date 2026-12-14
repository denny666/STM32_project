#ifndef PROTO_CODEC_H
#define PROTO_CODEC_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define PROTO_SOF_0          0x55U
#define PROTO_SOF_1          0xAAU
#define PROTO_VER_1          0x01U
#define PROTO_MAX_PAYLOAD    256U
#define PROTO_HEADER_NO_SOF  4U     /* Ver(1) + MsgID(1) + Len(2) */
#define PROTO_CRC_LEN        2U

typedef struct {
    uint8_t  ver_flags;
    uint8_t  msg_id;
    uint16_t len;
    uint8_t  payload[PROTO_MAX_PAYLOAD];
} ProtoFrame_t;

typedef void (*ProtoFrameCallback_t)(const ProtoFrame_t *frame, void *user_ctx);

typedef enum {
    PROTO_STATE_WAIT_SOF0 = 0,
    PROTO_STATE_WAIT_SOF1,
    PROTO_STATE_WAIT_HEADER,
    PROTO_STATE_WAIT_PAYLOAD,
    PROTO_STATE_WAIT_CRC0,
    PROTO_STATE_WAIT_CRC1
} ProtoParseState_t;

typedef struct {
    ProtoParseState_t    state;
    uint8_t              hdr_buf[PROTO_HEADER_NO_SOF];
    uint16_t             hdr_idx;
    uint16_t             payload_idx;
    uint16_t             expected_len;
    uint8_t              crc_buf[PROTO_CRC_LEN];
    uint8_t              crc_idx;
    ProtoFrame_t         frame;
    ProtoFrameCallback_t on_frame;
    void                *user_ctx;

    /* 除錯與健康監控計數器 */
    uint32_t             rx_ok_count;
    uint32_t             crc_err_count;
    uint32_t             len_err_count;
    uint32_t             resync_count;
} ProtoParser_t;

uint16_t Proto_CRC16_Modbus(const uint8_t *data, size_t len);

/* 將邏輯訊框編碼成可送出的位元組流，回傳總位元組數；緩衝區不足回傳 0 */
size_t Proto_BuildFrame(uint8_t ver_flags,
                        uint8_t msg_id,
                        const uint8_t *payload,
                        uint16_t len,
                        uint8_t *out_buf,
                        size_t out_buf_max);

void Proto_Parser_Init(ProtoParser_t *parser, ProtoFrameCallback_t cb, void *user_ctx);

/* 餵入單一位元組（可從 Ring Buffer 取出後逐一呼叫） */
void Proto_Parser_FeedByte(ProtoParser_t *parser, uint8_t byte);

/* 批次餵入緩衝區（適合 TCP recv() 或 UART DMA/IRQ 取出的一段資料） */
void Proto_Parser_FeedBuffer(ProtoParser_t *parser, const uint8_t *buf, size_t len);

#endif