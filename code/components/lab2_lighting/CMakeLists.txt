add_library(Lab2Lighting SHARED src/Adapter.cpp src/Renderer.cpp)
target_include_directories(Lab2Lighting PRIVATE include)
target_link_libraries(Lab2Lighting NRServer)
