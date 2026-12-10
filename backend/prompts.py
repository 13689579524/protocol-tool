"""Prompt used to ask the LLM to turn a protocol document into the model JSON."""

EXTRACT_PROMPT = """你是一名嵌入式 SoC<->MCU 串口通信协议解析专家。请从给定的协议文档中提取协议结构，并**只输出一个合法的 JSON 对象**（不要 Markdown 代码块围栏，不要任何解释文字）。

## 输出 JSON 结构（严格遵循）

{
  "meta": {
    "name": "协议名，如 DMS/OMS 一体机通信协议",
    "version": "版本，如 1.4",
    "transport": "UART | SPI | CAN",
    "baud": 波特率整数,
    "frame_head": "帧头字节十六进制，如 0x02；无则用空字符串",
    "frame_tail": "帧尾字节十六进制，如 0x03；无则用空字符串",
    "checksum": "sum8 | crc8 | crc16 | none",
    "endian": "big | little",
    "desc": "物理层/帧结构描述"
  },
  "enums": [
    {
      "name": "枚举名（英文，唯一）",
      "desc": "枚举说明",
      "values": [
        {"value": "枚举值，十六进制如 0x0A 或十进制如 3", "label": "含义", "desc": "补充说明"}
      ]
    }
  ],
  "frames": [
    {
      "name": "帧名，如 车身信息",
      "code": "命令码十六进制，如 0x10",
      "direction": "MCU_TO_SOC | SOC_TO_MCU（MCU 发往 SOC 用 MCU_TO_SOC）",
      "period_ms": 发送周期毫秒数（无周期则为 null）,
      "desc": "帧说明",
      "fields": [
        {
          "name": "字段名",
          "byte_offset": 该字段起始的 Data 字节下标（0 起）,
          "bit_start": 字节内起始 bit（0 = 最低位 bit0）,
          "bit_width": bit 宽度（1~64；跨字节的多字节字段 bit_start 必须为 0，如 16 位字段占 byte_offset 起的 2 字节）,
          "type": "uint8 | int8 | uint16 | int16 | uint32 | int32（按字段总位宽选择，16 位用 uint16/int16）",
          "scale": 数值倍率（实际值 = 原始值 × scale + offset，默认 1.0）,
          "offset": 数值偏移（默认 0.0）,
          "unit": "单位，如 km/h、℃，无则空字符串",
          "enum_ref": "若该字段是枚举，填 enums 里对应的 name；否则 null",
          "default": "默认值字符串，无则空字符串",
          "desc": "字段含义，保留原文对每个 bit 的解释"
        }
      ]
    }
  ]
}

## 硬性规则

1. 每个字节的每个 bit 位都要映射成字段，**bit 不能重叠、不能遗漏**。协议里注明「保留/reserved」的位也要生成字段（desc 写「保留」）。
2. 多字节字段（如车速 2 字节）合成一个字段：byte_offset 指向首字节，bit_start=0，bit_width=16，type 用 uint16/int16，按 meta.endian 解释。
3. 枚举字段必须抽出枚举到 enums，并在字段上用 enum_ref 关联；枚举值用协议原文给的十六进制/十进制。
4. 文档里的版本修订表、校验公式、波特率等要落到 meta.desc 或对应字段。
5. 如果文档有多个命令的明细，全部列进 frames，一条命令一个 frame。
6. 只输出 JSON，不要 ```json 围栏。
"""
