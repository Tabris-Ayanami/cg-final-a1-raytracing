set(MY_COMPONENT_NAME "MyTest")
add_library(${MY_COMPONENT_NAME} SHARED
    src/Adapter.cpp
    ../simple_path_tracing/src/VertexTransformer.cpp
    ../simple_path_tracing/src/intersections/intersections.cpp)
target_include_directories(${MY_COMPONENT_NAME} PRIVATE ../simple_path_tracing/include)
target_link_libraries(${MY_COMPONENT_NAME} NRServer)
