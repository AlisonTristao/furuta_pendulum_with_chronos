cmake_minimum_required(VERSION 3.16.0)
# TraceKit: submódulo git em components/TraceKit (o IDF registra sozinho os componentes dessa pasta). Ela traz o BTP e
# o TinyShell pelo IDF Component Manager (tags fixas no idf_component.yml dela, baixadas no primeiro build).
#   git clone --recursive ...   (ou, num clone já feito: git submodule update --init)
if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/components/TraceKit/CMakeLists.txt)
    message(FATAL_ERROR "components/TraceKit vazio: rode  git submodule update --init  na raiz do repositório")
endif()
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(furuta_esp32s3 VERSION 0.2.0)
