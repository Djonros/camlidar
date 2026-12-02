add_library(camlidar_warnings INTERFACE)

if(MSVC)
    target_compile_options(camlidar_warnings INTERFACE
        /W4 /permissive- /EHsc /utf-8
        /w44263 /w44265 /w44800)
else()
    target_compile_options(camlidar_warnings INTERFACE
        -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wold-style-cast
        -Wcast-align -Wunused -Woverloaded-virtual -Wconversion -Wsign-conversion
        -Wdouble-promotion -Wformat=2)
endif()
