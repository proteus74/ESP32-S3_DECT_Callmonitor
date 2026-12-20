# sdr_os: the OS layer of the radio library (cycles, time, sleep, locks, semaphores, tasks, atomics,
# random, heap, interrupt mask, log), and the console writer (sdr_console: the USB-Serial-JTAG FIFO,
# written directly).
idf_component_register(SRCS "sdr_os.c" "sdr_console.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_timer esp_hw_support esp_rom esp_system freertos heap log xtensa
                       PRIV_REQUIRES esp_hal_usb esp_hal_uart soc)
