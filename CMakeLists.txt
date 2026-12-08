#
# Copyright (c) 2026 Telink Semiconductor
#
# SPDX-License-Identifier: Apache-2.0
#

if (CONFIG_PN532)

zephyr_library()

zephyr_include_directories(
	${CMAKE_CURRENT_SOURCE_DIR}/src
)

zephyr_library_sources(
	${CMAKE_CURRENT_SOURCE_DIR}/src/pn532.c
)

endif() # CONFIG_PN532
