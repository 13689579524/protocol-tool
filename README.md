# protocol-tool — SoC↔MCU 通信协议代码生成工具

从通信协议文档（ProcessOn 图表 / PNG-JPG 截图）提取协议结构，在网页上编辑，一键生成
UART TX/RX 通信层代码（SoC 侧 C++ 与 MCU 侧 C，双端一致）。

## 设计

```
[导入] ProcessOn URL / PNG-JPG ──(AI 视觉提取)──▶ 协议模型 JSON
                                                     │
[编辑] 页面表格编辑命令与字段 ◀─────────────────────┘
                                                     │
[生成] Jinja2 模板 ──▶ SoC 侧 C++ / MCU 侧 C（完整通信层）
```

- **协议模型（JSON）** 是单一事实来源，与传输层/项目/语言无关。
- **代码模板插件化**：换项目只加模板，不改模型与编辑器。
- **对现有代码零改动**：只在独立目录生成新文件，是否合并由你手动决定。

## 目录结构

```
backend/
  model.py        # 协议模型 Schema（Pydantic）
  prompts.py      # AI 提取提示词
  llm.py          # OpenAI 兼容多模态 LLM 客户端
  importers/      # processon.py / image.py / json_io.py
  generators/     # 代码生成器 + templates/<project>/*.jinja2
  main.py         # FastAPI 入口
frontend/         # Web 编辑器（CDN 方式，无需 Node 构建）
examples/         # OMS 协议 V1.4 样例模型
```

## 安装与运行

```bash
python3 -m pip install -r requirements.txt

# 配置 AI 提取（可选；不配置则只能手写/粘贴 JSON）
export LLM_BASE_URL=https://api.openai.com/v1   # 或国内 OpenAI 兼容网关
export LLM_API_KEY=sk-xxxx
export LLM_MODEL=gpt-4o                         # 或其它多模态模型

# 启动（默认 127.0.0.1:8000）
python3 -m backend.main
# 浏览器打开 http://127.0.0.1:8000
```

## 使用流程

1. **导入**：上传协议 PNG/JPG，或粘贴 ProcessOn 链接（URL 抓取为尽力而为，ProcessOn 图表建议导出 PNG）。
2. **校对**：在页面表格里核对/修改字段（字节偏移、bit 位置、宽度、类型、枚举、缩放）。
3. **生成**：点「生成代码」，下载 SoC 侧 C++ / MCU 侧 C 文件。
4. **同步**：点「同步到 OMS-MW 工程」，把生成的 `oms_uart.h` / `oms_uart.cpp` 写回
   `addons/app/user_make/OMS-MW/` 的 `include/` 与 `src/`（写回前自动备份为
   `<name>.bak`，并同步更新复刻固化副本，保证下次生成不重复补丁）。

## 协议模型字段说明

- `bit_start = 0` 是 bit0（LSB）；`bit_width <= 8` 为单字节位域，`> 8` 为跨字节值（`bit_start` 必须为 0）。
- `scale` / `offset`：实际值 = 原始值 × scale + offset（如温度 offset=-60）。
- `variant`：字段布局变体，`front`/`back`/空（通用）。带 `front`/`back` 的字段会生成到
  `#ifdef OMS_CAMERA_POSITION_FRONT / #else / #endif` 双布局分支，用于复刻 OMS-MW 前排/后排
  同一帧不同字段布局的场景。
- `composites`：帧级「组合字段」，由多个物理字段按位组合出高层值，生成组合 RX 宏。
  用于非连续位域的字段，例如 `dsm_data_value = (dsm_data_hi_nib << 8) | dsm_data_lo_byte`
  （12 位值，高位半字节与低位字节之间隔着 `dsm_data_type` 占用的 4 位，无法用连续位域表达）。

## 生成代码风格

- **oms 模板集 = 字面量复刻 + 补丁**：以现有 OMS-MW 的 `include/oms_uart.h` 与
  `src/oms_uart.cpp` 完整内容为基底（`generated/oms/oms_uart.h` / `oms_uart.cpp`），
  与现有代码逐字节一致（含 `SendWorkInfo`、`mcu_push_status`、`BVSUartMakeChkSum`、
  `workinfo_pack_data` 等全部实现）；在此基础上，对协议模型里「新增」的字节
  （如 WORK_INFO 追加 Data[6]）由 `backend/generators/patch.py` 自动插入对应代码
  片段（结构体位域、`workinfo_pack_data` 打包、`SendWorkInfo` 填充，取值默认 0 并
  留 `TODO`）。无新增字节时输出与复刻逐字节一致（幂等）。
  固化副本位于 `backend/generators/templates/oms/replica/`，由
  `backend/generators/replica.py` 维护（`build_resources()` 固化、`render_replica()` 输出）。
- **spi 模板集 = Jinja2 通用生成**：输出 `protocol.h` + `protocol.c` 纯协议层
  （自定义整数类型、`__attribute__((packed))` 帧结构体、`union` + `RX_XXX(b)` 宏、
  `XxxFrame_pack_data` 打包、`SendXxx` 组帧发送，发送走 `uart_tx` 钩子）。
