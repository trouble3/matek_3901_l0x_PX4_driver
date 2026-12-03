px4_add_module(
    MODULE drivers__optical_flow__matek_3901_l0x
    MAIN matek_3901_l0x
    SRCS
        matek_3901_l0x.cpp
        msp_parser.cpp
    MODULE_CONFIG
        module.yaml
    DEPENDS
)
