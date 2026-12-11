# ESP-IDF >= 5.3 separó los drivers en componentes esp_driver_*.
# En ESP-IDF 6.x el componente "driver" ya NO incluye RMT ni reexporta GPIO.
if("${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}" VERSION_GREATER_EQUAL "5.3")
    set(stepper_reqs esp_driver_gpio esp_driver_rmt freertos)
else()
    set(stepper_reqs driver freertos)
endif()

idf_component_register(
    SRCS "stepper.c"
    INCLUDE_DIRS "include"
    REQUIRES ${stepper_reqs}
)
