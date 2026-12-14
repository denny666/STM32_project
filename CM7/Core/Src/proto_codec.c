#include "proto_codec.h"
#include <string.h>

/* CRC-16/MODBUS 多項式 0x8005（反射型 0xA001），低位元組在前、高位元組在後 */
uint16_t Proto_CRC16_Modbus(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i];
        for (int b = 0; b < 8; b++)
        {
            if (crc & 0x0001U)
            {
                crc = (crc >> 1) ^ 0xA001U;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

size_t Proto_BuildFrame(uint8_t ver_flags,
                        uint8_t msg_id,
                        const uint8_t *payload,
                        uint16_t len,
                        uint8_t *out_buf,
                        size_t out_buf_max)
{
    if (out_buf == NULL || len > PROTO_MAX_PAYLOAD)
    {
        return 0U;
    }
    if (len > 0U && payload == NULL)
    {
        return 0U;
    }

    /* 總長度 = SOF(2) + Ver(1) + MsgID(1) + Len(2) + Payload(len) + CRC16(2) */
    size_t total_len = 2U + PROTO_HEADER_NO_SOF + (size_t)len + PROTO_CRC_LEN;
    if (out_buf_max < total_len)
    {
        return 0U;
    }

    size_t idx = 0U;
    out_buf[idx++] = PROTO_SOF_0;
    out_buf[idx++] = PROTO_SOF_1;

    /* 標頭（不含 SOF）從這裡開始，CRC 計算範圍包含 Ver/Flags、MsgID、Len 與 Payload */
    size_t crc_start_idx = idx;
    out_buf[idx++] = ver_flags;
    out_buf[idx++] = msg_id;
    out_buf[idx++] = (uint8_t)(len & 0xFFU);         /* Little-Endian 低位 */
    out_buf[idx++] = (uint8_t)((len >> 8) & 0xFFU);  /* Little-Endian 高位 */

    if (len > 0U)
    {
        memcpy(&out_buf[idx], payload, len);
        idx += len;
    }

    uint16_t crc = Proto_CRC16_Modbus(&out_buf[crc_start_idx], PROTO_HEADER_NO_SOF + (size_t)len);
    out_buf[idx++] = (uint8_t)(crc & 0xFFU);
    out_buf[idx++] = (uint8_t)((crc >> 8) & 0xFFU);

    return idx;
}

static void reset_to_sof(ProtoParser_t *parser, uint8_t current_byte)
{
    parser->hdr_idx = 0U;
    parser->payload_idx = 0U;
    parser->crc_idx = 0U;
    parser->expected_len = 0U;

    /* 若目前這個位元組剛好是 SOF_0，直接進入 WAIT_SOF1，避免漏掉緊接的合法封包 */
    if (current_byte == PROTO_SOF_0)
    {
        parser->state = PROTO_STATE_WAIT_SOF1;
    }
    else
    {
        parser->state = PROTO_STATE_WAIT_SOF0;
    }
}

void Proto_Parser_Init(ProtoParser_t *parser, ProtoFrameCallback_t cb, void *user_ctx)
{
    if (parser == NULL) return;
    memset(parser, 0, sizeof(*parser));
    parser->state = PROTO_STATE_WAIT_SOF0;
    parser->on_frame = cb;
    parser->user_ctx = user_ctx;
}

void Proto_Parser_FeedByte(ProtoParser_t *parser, uint8_t byte)
{
    if (parser == NULL) return;

    switch (parser->state)
    {
        case PROTO_STATE_WAIT_SOF0:
            if (byte == PROTO_SOF_0)
            {
                parser->state = PROTO_STATE_WAIT_SOF1;
            }
            break;

        case PROTO_STATE_WAIT_SOF1:
            if (byte == PROTO_SOF_1)
            {
                parser->hdr_idx = 0U;
                parser->state = PROTO_STATE_WAIT_HEADER;
            }
            else if (byte == PROTO_SOF_0)
            {
                /* 收到連續 0xAA，維持在 WAIT_SOF1 等待下一個 0x55 */
                parser->state = PROTO_STATE_WAIT_SOF1;
            }
            else
            {
                parser->state = PROTO_STATE_WAIT_SOF0;
            }
            break;

        case PROTO_STATE_WAIT_HEADER:
            parser->hdr_buf[parser->hdr_idx++] = byte;
            if (parser->hdr_idx >= PROTO_HEADER_NO_SOF)
            {
                uint16_t pay_len = (uint16_t)parser->hdr_buf[2] |
                                   ((uint16_t)parser->hdr_buf[3] << 8);
                if (pay_len > PROTO_MAX_PAYLOAD)
                {
                    parser->len_err_count++;
                    parser->resync_count++;
                    reset_to_sof(parser, byte);
                    break;
                }

                parser->frame.ver_flags = parser->hdr_buf[0];
                parser->frame.msg_id    = parser->hdr_buf[1];
                parser->frame.len       = pay_len;
                parser->expected_len    = pay_len;
                parser->payload_idx     = 0U;
                parser->crc_idx         = 0U;

                if (pay_len > 0U)
                {
                    parser->state = PROTO_STATE_WAIT_PAYLOAD;
                }
                else
                {
                    parser->state = PROTO_STATE_WAIT_CRC0;
                }
            }
            break;

        case PROTO_STATE_WAIT_PAYLOAD:
            parser->frame.payload[parser->payload_idx++] = byte;
            if (parser->payload_idx >= parser->expected_len)
            {
                parser->crc_idx = 0U;
                parser->state = PROTO_STATE_WAIT_CRC0;
            }
            break;

        case PROTO_STATE_WAIT_CRC0:
            parser->crc_buf[0] = byte;
            parser->crc_idx = 1U;
            parser->state = PROTO_STATE_WAIT_CRC1;
            break;

        case PROTO_STATE_WAIT_CRC1:
        {
            parser->crc_buf[1] = byte;
            uint16_t recv_crc = (uint16_t)parser->crc_buf[0] |
                                ((uint16_t)parser->crc_buf[1] << 8);

            /* 計算 Ver/Flags + MsgID + Len + Payload 的 CRC16 */
            uint16_t calc_crc = Proto_CRC16_Modbus(parser->hdr_buf, PROTO_HEADER_NO_SOF);
            if (parser->expected_len > 0U)
            {
                /* 串接計算 Payload CRC */
                uint16_t crc = 0xFFFFU;
                for (size_t i = 0; i < PROTO_HEADER_NO_SOF; i++)
                {
                    crc ^= (uint16_t)parser->hdr_buf[i];
                    for (int b = 0; b < 8; b++)
                        crc = (crc & 1U) ? ((crc >> 1) ^ 0xA001U) : (crc >> 1);
                }
                for (uint16_t i = 0; i < parser->expected_len; i++)
                {
                    crc ^= (uint16_t)parser->frame.payload[i];
                    for (int b = 0; b < 8; b++)
                        crc = (crc & 1U) ? ((crc >> 1) ^ 0xA001U) : (crc >> 1);
                }
                calc_crc = crc;
            }

            if (recv_crc == calc_crc)
            {
                parser->rx_ok_count++;
                if (parser->on_frame != NULL)
                {
                    parser->on_frame(&parser->frame, parser->user_ctx);
                }
                parser->state = PROTO_STATE_WAIT_SOF0;
            }
            else
            {
                parser->crc_err_count++;
                parser->resync_count++;
                reset_to_sof(parser, byte);
            }
            break;
        }

        default:
            parser->state = PROTO_STATE_WAIT_SOF0;
            break;
    }
}

void Proto_Parser_FeedBuffer(ProtoParser_t *parser, const uint8_t *buf, size_t len)
{
    if (parser == NULL || buf == NULL) return;
    for (size_t i = 0; i < len; i++)
    {
        Proto_Parser_FeedByte(parser, buf[i]);
    }
}