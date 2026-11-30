STUB headers, only so `make check-ports` can test-compile the embedded ports on a PC
(syntax and type checking). Do not use them in a real project: there, use the
real STM32Cube HAL and FreeRTOS headers.
