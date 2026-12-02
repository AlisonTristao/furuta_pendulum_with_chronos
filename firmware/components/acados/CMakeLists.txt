# acados (NMPC com o modelo não linear completo, mpc.solver = acados): núcleo do acados, BLASFEO e HPIPM do
# submódulo extern/acados, compilados pelo CMake deles com o alvo GENERIC (C puro, o mesmo do PC), e o código
# gerado por comum/acados/gera.py (o N tem que ser o mpc.Np do furuta.ini). Tudo em double: o acados não tem
# float, e no S3 o double é emulado (o CHRONOS roda em float).
set(ACADOS_DIR ${CMAKE_CURRENT_LIST_DIR}/../../extern/acados)
set(GERADO ${CMAKE_CURRENT_LIST_DIR}/../../../comum/acados/gerado)
if(NOT EXISTS ${ACADOS_DIR}/external/blasfeo/CMakeLists.txt)
    message(FATAL_ERROR "extern/acados sem o BLASFEO: rode  git submodule update --init --recursive firmware/extern/acados")
endif()
file(GLOB GER_SRC ${GERADO}/*.c ${GERADO}/furuta_model/*.c ${GERADO}/furuta_constraints/*.c)

idf_component_register(SRCS ${GER_SRC}
                       INCLUDE_DIRS ${GERADO} ${GERADO}/furuta_model ${GERADO}/furuta_constraints ${ACADOS_DIR} ${ACADOS_DIR}/interfaces
                                    ${ACADOS_DIR}/external/blasfeo/include ${ACADOS_DIR}/external/hpipm/include)
target_compile_options(${COMPONENT_LIB} PRIVATE -std=gnu11 -O3 -Wno-unused-variable -Wno-unused-parameter
                       -Wno-unused-but-set-variable -Wno-unused-function -Wno-error)

# bibliotecas pelo CMake do acados (escopo próprio: as flags dele não vazam para o resto do firmware)
set(BLASFEO_TARGET "GENERIC" CACHE STRING "" FORCE)
set(HPIPM_TARGET "GENERIC" CACHE STRING "" FORCE)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(ACADOS_WITH_OPENMP OFF CACHE BOOL "" FORCE)
set(ACADOS_SILENT ON CACHE BOOL "" FORCE)
set(ACADOS_EXAMPLES OFF CACHE BOOL "" FORCE)
set(ACADOS_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(CMAKE_SKIP_INSTALL_RULES ON)   # o install(EXPORT) deles não aceita as dependências que o IDF injeta
add_subdirectory(${ACADOS_DIR} ${CMAKE_BINARY_DIR}/acados_ext EXCLUDE_FROM_ALL)
foreach(_lib acados hpipm blasfeo)
    target_compile_options(${_lib} PRIVATE -std=gnu11 -O3 -Wno-error -w)   # C23 (padrão do GCC 15): f() = sem argumentos
endforeach()
# O PlatformIO descarta os -D que esses CMake põem no CMAKE_C_FLAGS: os mesmos valores, declarados nos alvos
# (BLASFEO: padrões do CMake dele, com BLAS_API desligado pelo acados; PUBLIC porque os headers dependem do alvo)
target_compile_definitions(blasfeo PUBLIC TARGET_GENERIC LA_HIGH_PERFORMANCE MF_PANELMAJ
                           PRIVATE BLASFEO_REF_API DP_ROUTINES SP_ROUTINES K_MAX_STACK=300 USE_C99_MATH EXT_DEP
                                   EXT_DEP_MALLOC)
target_compile_definitions(hpipm PRIVATE TARGET_GENERIC USE_C99_MATH)
target_compile_definitions(acados PRIVATE ACADOS_SILENT)
target_link_libraries(${COMPONENT_LIB} PUBLIC acados hpipm blasfeo)
