idf_component_register(
        SRCS "main.cpp"
        PRIV_REQUIRES esp_driver_i2s esp_driver_gpio
        INCLUDE_DIRS "."
        EMBED_FILES "canon.pcm"
)