# Sanitizers.cmake — ASAN, UBSAN, TSAN build flags

function(impulse_enable_sanitizers target)
    if(IMPULSE_ENABLE_SANITIZERS)
        if(MSVC)
            target_compile_options(${target} PUBLIC /fsanitize=address)
            target_link_options(${target} PUBLIC /fsanitize=address)
        else()
            target_compile_options(${target} PUBLIC
                -fsanitize=address,undefined
                -fno-omit-frame-pointer
                -fno-sanitize-recover=all
            )
            target_link_options(${target} PUBLIC
                -fsanitize=address,undefined
            )
        endif()
    endif()

    if(IMPULSE_ENABLE_TSAN)
        if(NOT MSVC)
            target_compile_options(${target} PUBLIC
                -fsanitize=thread
                -fno-omit-frame-pointer
            )
            target_link_options(${target} PUBLIC
                -fsanitize=thread
            )
        else()
            message(WARNING "ThreadSanitizer is not supported on MSVC")
        endif()
    endif()
endfunction()

# Apply to impulse target if it exists
if(TARGET impulse)
    impulse_enable_sanitizers(impulse)
endif()
