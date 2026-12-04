# Pure-C model of the Alutech LG-800 drive, shared by the ESP32 emulator, the demo build and the host tests.
idf_component_register(
    SRCS "lg_sim.c"
    INCLUDE_DIRS "include")
