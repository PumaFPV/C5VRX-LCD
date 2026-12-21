# C5VRX-LCD port: portable composite decoder (no ESP-IDF dependencies in the sources).
# C5VRX_DEC_IRAM=0 keeps the decoder in flash (run through the cache), for
# A/B timing against the internal-RAM placement of linker.lf.
if(DEFINED C5VRX_DEC_IRAM AND NOT C5VRX_DEC_IRAM)
    idf_component_register(SRCS "cvbs_decoder.c" "cvbs_synth.c" INCLUDE_DIRS "include")
else()
    idf_component_register(SRCS "cvbs_decoder.c" "cvbs_synth.c" INCLUDE_DIRS "include" LDFRAGMENTS "linker.lf")
endif()
# The decoder is the hot path: optimise it even in a debug-oriented app build.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
