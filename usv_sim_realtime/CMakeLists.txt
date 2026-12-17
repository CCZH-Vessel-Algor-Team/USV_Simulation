cmake_minimum_required(VERSION 3.16)
project(usv_sim_realtime LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(UsvRealtimePacer SHARED src/RealtimePacer.cc)
target_compile_features(UsvRealtimePacer PRIVATE cxx_std_17)
target_link_libraries(UsvRealtimePacer PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
install(TARGETS UsvRealtimePacer LIBRARY DESTINATION lib)

ament_package()
