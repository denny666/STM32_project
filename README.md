### STM32H745 Bootloader & Real-Time Control System

* **Memory Partitioning & Bootloader Architecture:** Customized Linker Scripts (`.ld`) to partition internal Flash into dedicated Bootloader and Application regions; implemented MSP initialization, vector table relocation (`SCB->VTOR`), and safe jump routines for reliable firmware startup.
* **Real-Time Multi-Tasking (FreeRTOS):** Architected decoupled FreeRTOS tasks (command parser, periodic telemetry monitor, asynchronous UART logger) synchronized via Message Queues and ISRs to guarantee deterministic state machine execution.
* **UART Command Interface & Diagnostics:** Developed a lightweight UART CLI and non-blocking logging pipeline to support real-time telemetry reporting and remote control commands (start, stop, counter reset, and state persistence).
* **Non-Volatile Parameter Storage:** Implemented internal Flash erase/program routines to persist runtime operational counters across power cycles, enabling automatic state restoration upon system reboot.
> **Repository Note:** The actual source code for this project is organized into the `bootloader` and `app` branches.
#### RTOS Task & Queue Data Flow

The diagram below shows the FreeRTOS runtime flow of the application. The UART RX ISR pushes each received byte into `cmdQueue`; `CmdTask` parses the command (`'0'` stop blink, `'1'` start blink, `'2'` reset counter, `'3'` save to Flash) and dispatches it to `LedTask` or `FlashTask` through dedicated queues. All tasks report through `logQueue`, so `LogTask` is the only owner of the UART TX path (non-blocking logging).

![RTOS task and queue data flow](task_queue_dataflow_v2.png)
