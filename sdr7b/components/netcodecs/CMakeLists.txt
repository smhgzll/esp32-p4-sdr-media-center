# minimp3 (CC0) and dr_flac (public domain / MIT-0) for the DLNA renderer - see README.md.
idf_component_register(SRCS "netcodecs.c" INCLUDE_DIRS ".")
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -w)
