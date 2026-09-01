# 项目长期笔记 — 04_MotionControl_Board_New

## 构建工具链（本机）
- ARM GCC：`D:/stm32cube/gnu-tools-for-stm32/14.3.1+st.2/bin`
- CMake：`D:/stm32cube/cmake/4.3.1+st.1/bin`
- Ninja：`D:/stm32cube/ninja/1.13.2+st.1/bin`
- 构建：`export PATH=<上述三个> && cmake --preset Debug && cmake --build build/Debug`
- 注意：编译需在沙箱外（沙箱会限制内存导致 cc1 OOM）

## 架构决策（2026-08-31 去屏改造后）
- 屏幕（ILI9488+LVGL+FSMC）已完全移除，改用网页上位机
- 网页走 **USART1（PA9/PA10，115200，板载 CH340）**；USART2(PD5/PD6) 已弃用
- 通信协议：JSON Lines（下行 hello/telemetry/params/params_all/log 发 USART1，上行文本命令 = Shell 命令）
- 网页命令复用命令表 `Cmd_ParseLine`+`Cmd_Execute`，权限校验与 Shell 一致
- USART1 双协议共存：printf 文本(调试) + web_serial JSON(网页)，TX 统一走 web_serial 的 2048 环(IT 发送)
- 网页专用命令 get_params/list_params/save_params 已注册进命令表（cmd_table.c）
- 日志镜像：log_system 弱钩子 `Log_WebMirror` → 发 JSON log 帧到 USART1（与 printf 文本双重输出）
- 按键 KEY0~KEY4 冻结为后备（`Key_FallbackHandler`，仅 KEY1 清故障，其余功能待确认后补）

## 关键约定
- 网页命令必须 `\r\n` 结尾（USART1 Shell 按 0x0d 0x0a 判帧，非 \n）
- ProcessSystemCommand 的 argv 已扩到 16（支持 save_params 11 参数）

## 项目约定
- git 身份（仓库级）：mesong00 / 1400386425@qq.com
- 源码按模块分目录：Core/Src/{comm,fsm,motor,sensor,storage,system}，新增模块放 comm/
- 网页前端交付形态：单个自包含 HTML（web/index.html）
