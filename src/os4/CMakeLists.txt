# SPDX-License-Identifier: MPL-2.0
add_executable(sata.device.kmod resident.c)
target_link_libraries(sata.device.kmod PRIVATE sata_media gcc)
target_include_directories(sata.device.kmod PRIVATE ${PROJECT_SOURCE_DIR}/include/private)
target_compile_definitions(sata.device.kmod PRIVATE
    VERSION_STRING="${VERSTRING}"
    LIBRARY_VERSION=${PROJECT_VERSION_MAJOR} LIBRARY_REVISION=${PROJECT_VERSION_MINOR}
    LIBRARY_NAME="${PROJECT_NAME}")
target_compile_options(sata.device.kmod PRIVATE -O2 -ffreestanding -fno-common -fno-pic -msdata=none
    -fno-unwind-tables -fno-asynchronous-unwind-tables -Wall -Wextra -Werror)
target_link_options(sata.device.kmod PRIVATE -nostdlib -nostartfiles -Wl,--emit-relocs,-e,0
    -Wl,-T${CMAKE_CURRENT_SOURCE_DIR}/module.lds)
set_target_properties(sata.device.kmod PROPERTIES LINK_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/module.lds)

install(TARGETS sata.device.kmod RUNTIME DESTINATION Kickstart)
