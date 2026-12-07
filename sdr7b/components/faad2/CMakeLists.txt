# FAAD2 2.11.4 (GPL-2.0-or-later) - AAC / HE-AAC v2 decoder with 960-sample
# frame support (needed for DAB+). Built in floating point (P4 has an FPU).
# Modified for sdr7b (2026-11-30): faad_malloc() in src/libfaad/common.c allocates from PSRAM.
file(GLOB FAAD_SRCS "${CMAKE_CURRENT_LIST_DIR}/src/libfaad/*.c")
idf_component_register(
    SRCS ${FAAD_SRCS}
    INCLUDE_DIRS "src/include"
    PRIV_INCLUDE_DIRS "src/libfaad"
    PRIV_REQUIRES heap
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    HAVE_INTTYPES_H=1 HAVE_MEMCPY=1 HAVE_STRING_H=1 HAVE_STRINGS_H=1
    HAVE_SYS_TYPES_H=1 HAVE_LRINTF=1 PACKAGE_VERSION="2.11.4")
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -w)
