cmake_minimum_required(VERSION 3.20)
project(Prolab1_1 LANGUAGES CXX)

# Derleyici standardı
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# vcpkg ile debug sırasında gerekli dll'leri exe yanına kopyala
set(VCPKG_APPLOCAL_DEPS ON)

# SFML 2.6.x (bileşen adları küçük harf)
find_package(SFML 2.6 REQUIRED COMPONENTS graphics window system)

# Uygulama kaynakları
add_executable(app
    src/main.cpp
    src/analiz.cpp
)

# Bağımlılıklar
target_link_libraries(app PRIVATE
    sfml-graphics
    sfml-window
    sfml-system
)

# VS çalıştırma dizini (göreli dosya yolları için)
set_property(TARGET app PROPERTY VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

# Uyarı seviyeleri
if (MSVC)
    target_compile_options(app PRIVATE /W4 /permissive-)
else()
    target_compile_options(app PRIVATE -Wall -Wextra -pedantic)
endif()
