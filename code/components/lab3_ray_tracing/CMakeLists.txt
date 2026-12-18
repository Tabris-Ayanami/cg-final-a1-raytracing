add_library(Lab3RayTracing SHARED src/Adapter.cpp src/Renderer.cpp)
target_include_directories(Lab3RayTracing PRIVATE include)
target_link_libraries(Lab3RayTracing NRServer)
