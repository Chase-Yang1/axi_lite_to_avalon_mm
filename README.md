# AXI-Lite to Avalon-MM Bus Bridge

双时钟域 AXI-Lite Slave → Avalon-MM Master 总线桥接模块，使用 DMUX-toggle 握手机制实现跨时钟域（CDC）传输。

## 特性

- **32-bit** 数据总线，**32-bit** 地址总线
- 双异步时钟域：`clk_axi`（AXI-Lite 侧）与 `clk_mm`（Avalon-MM 侧）
- DMUX-toggle 脉冲同步器实现可靠的跨时钟域请求/应答握手
- 单笔 outstanding 事务（无流水线）
- 写优先级仲裁（同时读写请求时写优先）
- 同步复位（高电平有效）
- Avalon-MM 地址输出寄存器化

## 架构

```
                  clk_axi 域                    clk_mm 域
            ┌─────────────────────┐       ┌─────────────────────┐
            │                     │toggle │                     │
 AXI-Lite   │  ┌───────────────┐  │ ────→ │  ┌───────────────┐  │  Avalon-MM
 ────────── │  │ AXI-Lite FSM  │  │       │  │ Write-MM FSM  │  │  ──────────
  Slave     │  │  (7 states)   │  │       │  │  (2 states)   │  │   Master
            │  └───────────────┘  │       │  └───────────────┘  │
            │                     │       │                     │
            │  ┌───────────────┐  │       │  ┌───────────────┐  │
            │  │  Data Capture │  │       │  │ Read-MM FSM   │  │
            │  │  + Registers  │  │       │  │  (2 states)   │  │
            │  └───────────────┘  │       │  └───────────────┘  │
            │                     │toggle │                     │
            │  ┌───────────────┐  │ ←──── │  ┌───────────────┐  │
            │  │  Ack Sync     │  │       │  │  Ack Toggle   │  │
            │  └───────────────┘  │       │  └───────────────┘  │
            └─────────────────────┘       └─────────────────────┘
```

### 状态机

| FSM | 时钟域 | 分段 | 状态数 | 描述 |
|-----|--------|------|--------|------|
| AXI-Lite FSM | `clk_axi` | 3-segment | 7 | AXI 握手管理、地址/数据捕获、请求翻转 |
| Write-MM FSM | `clk_mm` | 2-segment | 2 | Avalon-MM 写传输控制 |
| Read-MM FSM | `clk_mm` | 2-segment | 2 | Avalon-MM 读传输控制 |

### 跨时钟域同步

采用 **DMUX-toggle**（翻转脉冲同步）方案：
- 跨域请求：`wr_req_toggle` / `rd_req_toggle` → 2级同步器 + 边沿检测 → `wr_req_edge` / `rd_req_edge`
- 跨域应答：`wr_ack_toggle` / `rd_ack_toggle` → 2级同步器 + 边沿检测 → `wr_ack_edge` / `rd_ack_edge`

相比脉冲同步器，翻转同步器消除了脉冲宽度要求，在异步时钟域间更加可靠。

## 目录结构

```
.
├── rtl/
│   └── axi_lite_to_avalon_mm.v    # RTL 设计
├── tb/
│   └── tb_axi_lite_to_avalon_mm.sv # SystemVerilog Testbench
├── sim/
│   └── Makefile                    # VCS + Verdi 仿真脚本
├── .gitignore
└── README.md
```

## 仿真

### 环境要求

- Synopsys VCS 2018+
- Synopsys Verdi 2018+（波形查看，可选）

### 运行

```bash
cd sim

# 编译 + 运行全部测试
make all

# 分步执行
make compile    # 仅编译
make run        # 仅运行
make verdi      # 打开 Verdi 波形
make clean      # 清理
```

### 测试用例

| # | 测试 | 说明 |
|---|------|------|
| 1 | Single Write + Read | 基本读写功能 |
| 2 | Back-to-back Writes | 连续写吞吐量 |
| 3 | Back-to-back Reads | 连续读吞吐量 |
| 4 | Interleaved R/W | 读写混合仲裁 |
| 5 | Waitrequest Stall | Avalon-MM 反压 |
| 6 | Random Transaction Stream | 随机事务压力测试 |
| 7 | Reset During Transaction | 事务中复位鲁棒性 |
| 8 | AW/W Separation | AW/W 通道分离到达 |
| 9 | AXI Master Backpressure | AXI 侧反压 |
| 10 | All Byte-Enable Combinations | 字节使能全覆盖 |
| 11 | Arbitration Stress | 写优先级仲裁压力测试 |

## AXI-Lite FSM 状态转移

```
                    ┌─────────────────────────────────┐
                    │            AXI_IDLE              │
                    │  awready=1, wready=1, arready=1 │
                    └────┬───────┬───────┬────────────┘
                   AW+W  │   AW  │   W   │  AR
                    ┌────┘  ┌────┘ ┌─────┘ ┌──────────┐
                    ▼       ▼      ▼                ▼
              WR_PENDING  WR_WAIT_W  WR_WAIT_AW  RD_PENDING
                    │       │      │                │
                    │  +W   │ +AW  │                │
                    │  ┌────┘ ┌────┘                │
                    │  ▼     ▼                      │
                    │ WR_PENDING                    │
                    │      │                        │
              wr_ack│      │                  rd_ack│
                    ▼      ▼                        ▼
                WR_RESP    (skip)              RD_RESP
                    │                              │
              bready│                        rready│
                    ▼                              ▼
                  IDLE                            IDLE
```

## 许可

Copyright ChaseYang Technology. Co. Ltd. All rights reserved.
