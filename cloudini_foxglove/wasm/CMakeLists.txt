cmake_minimum_required(VERSION 3.16)
project(cloudini_foxglove)
if(NOT EMSCRIPTEN)
  message(FATAL_ERROR "Configure with emcmake")
endif()
add_compile_options(-fexceptions)
add_subdirectory(../../cloudini_lib cloudini)
set(bundle ../../cloudini_bundle)
target_sources(cloudini_wasm_single PRIVATE bundle.cpp
  ${bundle}/src/codec.cpp ${bundle}/src/output.cpp ${bundle}/src/prediction.cpp)
target_include_directories(cloudini_wasm_single PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR} ${bundle}/include ${EIGEN_INCLUDE_DIR})
target_compile_definitions(cloudini_wasm_single PRIVATE CLOUDINI_FOXGLOVE)
# Foxglove converters are synchronous, including on the first paused frame.
target_link_options(cloudini_wasm_single PRIVATE -lembind -fexceptions
  -sWASM_ASYNC_COMPILATION=0 -sMAXIMUM_MEMORY=536870912 -sDYNAMIC_EXECUTION=0)
target_link_libraries(cloudini_wasm_single PRIVATE libzstd_static)
