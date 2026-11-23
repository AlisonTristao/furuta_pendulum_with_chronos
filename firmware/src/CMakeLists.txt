# Só C++: o dispositivo TraceKit (comandos, tópicos) e o app_main. O núcleo em C está em components/furuta.
idf_component_register(SRCS main.cpp
                       PRIV_REQUIRES furuta TraceKit esp_system)
