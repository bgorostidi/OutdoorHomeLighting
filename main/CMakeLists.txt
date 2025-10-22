set(srcs "main.c")

idf_component_register(SRCS "power.c" "leds.c" "${srcs}"
                       INCLUDE_DIRS ".")


target_compile_definitions(${COMPONENT_TARGET} PRIVATE "-DPROJECT_VER=\"${PROJECT_VER}\"")