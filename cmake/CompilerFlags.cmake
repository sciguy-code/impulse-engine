# CompilerFlags.cmake — Per-compiler warning flags for Impulse
# Target: /W4 on MSVC, -Wall -Wextra -Wpedantic on GCC/Clang

function(impulse_set_compiler_flags target)
    if(MSVC)
        target_compile_options(${target} PRIVATE
            /W4
            /WX
            /permissive-
            /Zc:__cplusplus
            /utf-8
            $<$<BOOL:${IMPULSE_DETERMINISTIC}>:/fp:strict>
        )
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Werror
            -Wconversion
            -Wsign-conversion
            -Wdouble-promotion
            -Wformat=2
            -Wnon-virtual-dtor
            -Woverloaded-virtual
            -Wnull-dereference
            -Wimplicit-fallthrough
            -Wno-unused-parameter
            $<$<BOOL:${IMPULSE_DETERMINISTIC}>:-ffp-model=strict>
        )
        if(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
            target_compile_options(${target} PRIVATE
                -Wduplicated-cond
                -Wduplicated-branches
                -Wlogical-op
                -Wuseless-cast
            )
        endif()
    endif()
endfunction()

# Apply to impulse target after it's created
if(TARGET impulse)
    impulse_set_compiler_flags(impulse)
endif()
