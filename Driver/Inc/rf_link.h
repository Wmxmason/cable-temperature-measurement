#ifndef RF_LINK_H
#define RF_LINK_H

#include <stdbool.h>
#include <stdint.h>

#define RF_LINK_CHANNEL_COUNT  4U                                              /* 0:433.20, 1:433.60, 2:434.00, 3:434.40 MHz */
#define RF_LINK_MAX_PAYLOAD    64U

/**
 * @brief 初始化射频驱动并配置接收数据队列
 *
 * 全部缓冲与对象采用静态分配，调用前须先完成 Board_init()，由单个任务独占持有。
 *
 * @return true 初始化成功，false 队列初始化或 RF_open() 失败
 */
bool rf_link_init(void);

/**
 * @brief 查询射频驱动是否已完成初始化
 *
 * @return true 射频驱动已就绪，false 尚未初始化或初始化失败
 */
bool rf_link_is_initialized(void);

/**
 * @brief 释放射频电源请求，允许 CC1310 进入 Standby 低功耗模式
 *
 * 通过调用 RF_yield() 通知射频驱动当前无后续命令，可在任务空闲时断电降耗；
 * 若射频驱动尚未初始化，则直接返回不做任何操作。
 */
void rf_link_yield(void);

/**
 * @brief 切换射频工作频点并锁定频率合成器
 *
 * @param ch 逻辑信道编号，范围 0 ~ (RF_LINK_CHANNEL_COUNT - 1)
 * @return true 频综锁定成功，false 未初始化、信道越界或锁定失败
 */
bool rf_link_set_channel(uint8_t ch);

/**
 * @brief 阻塞发送一帧射频有效载荷
 *
 * @param payload 待发送数据缓冲区指针，不可为 NULL
 * @param len     待发送字节数，范围 1 ~ RF_LINK_MAX_PAYLOAD
 * @return true 发送完成且状态正常，false 未初始化、参数非法或发射失败
 */
bool rf_link_send(const uint8_t *payload,
                  uint8_t len);

/**
 * @brief 在指定超时时间内阻塞接收一帧合法射频数据包
 *
 * 射频核自动丢弃 CRC 错误帧，直到收到有效帧或超时返回。
 *
 * @param buf        接收有效载荷的输出缓冲区指针，不可为 NULL
 * @param max_len    输出缓冲区最大容量（字节），须大于 0
 * @param timeout_ms 接收超时时间（毫秒），范围 1 ~ 500000
 * @param rssi_dbm   可选输出参数，用于返回本帧 RSSI（dBm），不需要时可传 NULL
 * @return >0 实际接收到的有效载荷字节数；0 接收超时；-1 参数非法、缓冲不足或接收异常
 */
int rf_link_recv(uint8_t *buf,
                 uint8_t max_len,
                 uint32_t timeout_ms,
                 int8_t *rssi_dbm);

#endif                                                                         /* RF_LINK_H */
