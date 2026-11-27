cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Logolith)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
# Automatically include all user sources
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_SOURCE_DIR}/App/Src/*.c
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_SOURCES}
)

# Boucle rapide compilée en -O2 même en Debug (décision du 22/11/2026).
# Mesuré au banc en -O0 : chaîne IRQ 23 µs au repos, 41 µs en enregistrement
# blackbox (10 µs avant filtres + blackbox). En -O0 chaque appel de filtre,
# chaque accès de struct passe par la pile, et le cache ART de la flash
# (1 Ko) est froid à chaque IRQ : moins de code = moins de défauts de cache.
# Ces options viennent APRÈS CMAKE_C_FLAGS_DEBUG sur la ligne de commande :
# le -O2 l'emporte sur le -O0. Le reste du firmware reste en -O0 (pas-à-pas).
# /!\ À -O2, tout échange ISR ↔ boucle doit être correct (volatile + barrière
# __DMB autour des boîtes aux lettres) : -O0 masquait ces fautes.
set(FAST_PATH_SOURCES
    ${CMAKE_SOURCE_DIR}/App/Src/fast_loop.c
    ${CMAKE_SOURCE_DIR}/App/Src/filter.c
    ${CMAKE_SOURCE_DIR}/App/Src/gyro_filter.c
    ${CMAKE_SOURCE_DIR}/App/Src/blackbox.c
    ${CMAKE_SOURCE_DIR}/App/Src/icm42688_driver.c
    ${CMAKE_SOURCE_DIR}/App/Src/accel_calib.c
    ${CMAKE_SOURCE_DIR}/App/Src/esc_driver.c
    ${CMAKE_SOURCE_DIR}/App/Src/battery.c       # Battery_GetMillivolts / GetState lus par Blackbox_Log
)
set_source_files_properties(${FAST_PATH_SOURCES} PROPERTIES COMPILE_OPTIONS "-O2")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/App/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Protège le secteur flash 11 (stockage calibration) : link en erreur si le firmware y déborde
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    "${CMAKE_SOURCE_DIR}/calib_guard.ld"
)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${CMAKE_SOURCE_DIR}/calib_guard.ld")

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
