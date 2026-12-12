cmake_minimum_required(VERSION 3.22.1)
project("kinect_otg")

# Menggunakan kernel Linux usbfs (<linux/usbdevice_fs.h>) bawaan Android NDK
# Tidak membutuhkan library eksternal tambahan saat kompilasi APK di Android Studio
add_library(kinect_otg SHARED
    kinect_otg.cpp
)

find_library(log-lib log)

target_link_libraries(kinect_otg
    ${log-lib}
)
