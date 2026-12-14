# ----------------------------------------------------------------------------------------
#  LCS - LcsNodes cmake file at the LcsDrvOccDetectLib directory level
#
#  Copyright (C) 2020 - 2026  Helmut Fieres
# ----------------------------------------------------------------------------------------
project( LcsBlockTrackLib C CXX ASM )

add_library( ${PROJECT_NAME} STATIC 
    
    LcsBlockTrackLib.h 
    LcsBlockTrackLib.cpp
    LcsBlockSignals.pio
) 

pico_generate_pio_header( 
        
        ${PROJECT_NAME}  
        ${CMAKE_CURRENT_SOURCE_DIR}/LcsBlockSignals.pio
)

target_include_directories( ${PROJECT_NAME} INTERFACE 

    ${CMAKE_CURRENT_SOURCE_DIR} 
)

target_sources ( ${PROJECT_NAME} INTERFACE 

    ${CMAKE_CURRENT_SOURCE_DIR} 
)

target_link_libraries( ${PROJECT_NAME} 

    LcsUtilLib
    LcsCdcLib 
    LcsRuntimeLib 
    pico_stdlib 
)

