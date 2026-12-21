# Stand-alone check of the UE vehicle sound sources (sound/vehicle_check/main.cpp).
#   cmake -S sound/vehicle_check -B sound/out/vehicle_check && cmake --build sound/out/vehicle_check --config Release
cmake_minimum_required(VERSION 3.16)
project(vehicle_check CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(UE ${REPO}/UE/TankSim/Source/TankSim)
add_subdirectory(${REPO}/ThirdParty/tanksnd tanksnd EXCLUDE_FROM_ALL)
add_executable(vehicle_check main.cpp ${UE}/VehicleSound/TankVehicleSound.cpp ${UE}/VehicleSound/VehicleScene.cpp
  ${UE}/EngineSound/HL230ExhaustModel.cpp ${UE}/EngineSound/HL230IntakeModel.cpp ${UE}/EngineSound/HL230SoundParams.cpp)
if(MSVC)
  target_compile_options(vehicle_check PRIVATE /W4 /utf-8)
endif()
target_include_directories(vehicle_check PRIVATE ${UE}/VehicleSound)
target_link_libraries(vehicle_check tanksnd)
