#pragma once

// M7：小叩总线（MQTTS）设备端客户端。
//
// 连接 ECS 上统一的 Mosquitto（TLS + 私有 CA，账号 xiaokou-device），
// 周期性把宠物大脑情绪、温湿度/光照/雷达存在状态发布到
// xiaokou/<device_id>/state（retained），供服务端 xiaokou_bus 插件读取。
// 同时订阅 xiaokou/<device_id>/cmd，把 say_hint / notify 的文字显示到屏幕通知。
//
// 连接凭据（URI / 用户名 / 口令）存 NVS 命名空间 xk_bus，由串口命令配置：
//   bus status                                    查看配置与连接状态
//   bus set <mqtts://host:port> <username> <password>   保存并（重新）连接
//   bus publish                                   立即发布一次状态
//   bus clear                                     清除 NVS 凭据并断开
// CA 证书内置（xiaokou_bus_ca.h，公开根证书）；M7 仅允许 mqtts://。

/** @brief 读取 NVS 配置并在已配置时启动 MQTT 客户端、注册 `bus` 串口命令。 */
void StartXiaokouDeviceBus();

/** @brief 当前是否已连接小叩总线。 */
bool XiaokouDeviceBusConnected();
