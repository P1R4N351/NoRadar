idf_component_register(SRCS "app_main.c" "noradar/noradar_lte.c" "noradar/noradar_pbr.c"
                       INCLUDE_DIRS "." "noradar"
                       REQUIRES esp_sdr softsim_gate sdr_os esp_timer heap freertos)

set_source_files_properties(noradar/noradar_lte.c noradar/noradar_pbr.c
                            PROPERTIES COMPILE_OPTIONS "-O2;-Wall;-Wextra;-Werror")
set_source_files_properties(noradar/noradar_lte.c noradar/noradar_pbr.c
                            PROPERTIES COMPILE_DEFINITIONS "NORADAR_RX_ONLY=1")
