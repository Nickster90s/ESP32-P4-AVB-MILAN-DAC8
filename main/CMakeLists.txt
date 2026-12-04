idf_component_register(
    SRCS
        "main.c"
        "rate.c"
        "eth_ts.c"
        "ptp_servo.c"
        "gptp.c"
        "srp.c"
        "avdecc.c"
        "avtp_rx.c"
        "avb.c"
        "media_clock.c"
        "mclk_hw.c"
        "jitterbuf.c"
        "audio_out.c"
        "pcm1690.c"
        "telem.c"
        "console.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_eth esp_netif esp_timer esp_driver_i2s esp_driver_spi esp_driver_i2c esp_driver_gpio
        lwip nvs_flash esp_hw_support driver vfs
)
