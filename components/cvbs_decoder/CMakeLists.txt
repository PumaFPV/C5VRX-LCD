# C5VRX-LCD port: portable composite decoder (no ESP-IDF dependencies in the sources).
idf_component_register(SRCS "cvbs_decoder.c" "cvbs_synth.c" INCLUDE_DIRS "include" LDFRAGMENTS "linker.lf")
# The decoder is the hot path: optimise it even in a debug-oriented app build.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
