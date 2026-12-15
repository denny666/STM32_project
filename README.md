### STM32H745 Bootloader & Real-Time Control System

* **Memory Partitioning & Bootloader Architecture:** Customized Linker Scripts (`.ld`) to partition internal Flash into dedicated Bootloader and Application regions; implemented MSP initialization, vector table relocation (`SCB->VTOR`), and safe jump routines for reliable firmware startup.
* **Real-Time Multi-Tasking (FreeRTOS):** Architected decoupled FreeRTOS tasks (command parser, periodic telemetry monitor, asynchronous UART logger) synchronized via Message Queues and ISRs to guarantee deterministic state machine execution.
* **UART Command Interface & Diagnostics:** Developed a lightweight UART CLI and non-blocking logging pipeline to support real-time telemetry reporting and remote control commands (start, stop, counter reset, and state persistence).
* **Non-Volatile Parameter Storage:** Implemented internal Flash erase/program routines to persist runtime operational counters across power cycles, enabling automatic state restoration upon system reboot.
> **Repository Note:** The actual source code for this project is organized into the `bootloader` and `app` branches.
![image](https://github.com/denny666/STM32_project/blob/main/task_queue_dataflow.png)
